// Port of KiCad 10.0.8 common/git/git_status_handler.cpp and the status functions of common/git/libgit_backend.cpp.

use std::collections::{BTreeMap, BTreeSet};

use super::{Repo, VcsError};

pub mod flags {
    pub const INDEX_NEW: u32 = 1 << 0;
    pub const INDEX_MODIFIED: u32 = 1 << 1;
    pub const INDEX_DELETED: u32 = 1 << 2;
    pub const INDEX_TYPECHANGE: u32 = 1 << 4;
    pub const WT_NEW: u32 = 1 << 7;
    pub const WT_MODIFIED: u32 = 1 << 8;
    pub const WT_DELETED: u32 = 1 << 9;
    pub const WT_TYPECHANGE: u32 = 1 << 10;
    pub const IGNORED: u32 = 1 << 14;
    pub const CONFLICTED: u32 = 1 << 15;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GitStatus {
    Untracked,
    Current,
    Modified,
    Added,
    Deleted,
    Behind,
    Ahead,
    Conflicted,
    Ignored,
}

impl GitStatus {
    pub fn name(self) -> &'static str {
        match self {
            GitStatus::Untracked => "untracked",
            GitStatus::Current => "current",
            GitStatus::Modified => "modified",
            GitStatus::Added => "added",
            GitStatus::Deleted => "deleted",
            GitStatus::Behind => "behind",
            GitStatus::Ahead => "ahead",
            GitStatus::Conflicted => "conflicted",
            GitStatus::Ignored => "ignored",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FileStatus {
    pub path: String,
    pub status: GitStatus,
    pub flags: u32,
}

pub fn convert_status(git_status: u32) -> GitStatus {
    use flags::*;
    if git_status & IGNORED != 0 {
        GitStatus::Ignored
    } else if git_status & (INDEX_MODIFIED | WT_MODIFIED) != 0 {
        GitStatus::Modified
    } else if git_status & (INDEX_NEW | WT_NEW) != 0 {
        GitStatus::Added
    } else if git_status & (INDEX_DELETED | WT_DELETED) != 0 {
        GitStatus::Deleted
    } else if git_status & CONFLICTED != 0 {
        GitStatus::Conflicted
    } else {
        GitStatus::Current
    }
}

fn index_flag(code: u8) -> u32 {
    match code {
        b'A' => flags::INDEX_NEW,
        b'M' => flags::INDEX_MODIFIED,
        b'D' => flags::INDEX_DELETED,
        b'T' => flags::INDEX_TYPECHANGE,
        _ => 0,
    }
}

fn worktree_flag(code: u8) -> u32 {
    match code {
        b'M' => flags::WT_MODIFIED,
        b'D' => flags::WT_DELETED,
        b'T' => flags::WT_TYPECHANGE,
        _ => 0,
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct BranchHeader {
    pub head_oid: Option<String>,
    pub head_name: Option<String>,
    pub upstream: Option<String>,
    pub ahead_behind: Option<(u64, u64)>,
}

impl BranchHeader {
    pub(crate) fn is_unborn(&self) -> bool {
        self.head_oid.is_none()
    }

    pub(crate) fn current_branch_name(&self) -> String {
        if self.is_unborn() {
            return String::new();
        }
        self.head_name.clone().unwrap_or_else(|| "HEAD".to_string())
    }

    pub(crate) fn head_hash(&self, short: bool) -> String {
        let Some(hash) = self.head_oid.as_deref() else {
            return "no hash".to_string();
        };
        if short { hash[..8.min(hash.len())].to_string() } else { hash.to_string() }
    }

    pub(crate) fn has_local_commits(&self) -> bool {
        if self.is_unborn() {
            return false;
        }
        match self.ahead_behind {
            Some((ahead, _)) => ahead > 0,
            None => true,
        }
    }

    pub(crate) fn has_upstream(&self) -> bool {
        self.ahead_behind.is_some()
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct StatusSnapshot {
    pub header: BranchHeader,
    pub entries: Vec<(String, u32)>,
}

fn parse_porcelain_v2(output: &[u8]) -> StatusSnapshot {
    let text = String::from_utf8_lossy(output);
    let mut header = BranchHeader::default();
    let mut entries = Vec::new();
    for record in text.split('\0').filter(|record| !record.is_empty()) {
        if let Some(meta) = record.strip_prefix("# ") {
            if let Some(oid) = meta.strip_prefix("branch.oid ") {
                if oid != "(initial)" {
                    header.head_oid = Some(oid.to_string());
                }
            } else if let Some(name) = meta.strip_prefix("branch.head ") {
                if name != "(detached)" {
                    header.head_name = Some(name.to_string());
                }
            } else if let Some(upstream) = meta.strip_prefix("branch.upstream ") {
                header.upstream = Some(upstream.to_string());
            } else if let Some(ab) = meta.strip_prefix("branch.ab ") {
                let mut parts = ab.split_whitespace();
                if let (Some(ahead), Some(behind)) = (parts.next(), parts.next())
                    && let (Some(ahead), Some(behind)) = (ahead.strip_prefix('+').and_then(|v| v.parse().ok()), behind.strip_prefix('-').and_then(|v| v.parse().ok()))
                {
                    header.ahead_behind = Some((ahead, behind));
                }
            }
            continue;
        }
        let (kind, rest) = record.split_at(1);
        match kind {
            "1" => {
                let fields: Vec<&str> = rest.trim_start().splitn(8, ' ').collect();
                let xy = fields[0].as_bytes();
                entries.push((fields[7].to_string(), index_flag(xy[0]) | worktree_flag(xy[1])));
            }
            "u" => {
                let fields: Vec<&str> = rest.trim_start().splitn(10, ' ').collect();
                entries.push((fields[9].to_string(), flags::CONFLICTED));
            }
            "?" => entries.push((rest.trim_start().to_string(), flags::WT_NEW)),
            "!" => entries.push((rest.trim_start().to_string(), flags::IGNORED)),
            _ => {}
        }
    }
    StatusSnapshot { header, entries }
}

impl Repo {
    pub fn has_changed_files(&self) -> bool {
        self.git().try_run(&["status", "--porcelain=v2", "-z", "--no-renames"]).is_some_and(|output| !output.is_empty())
    }

    pub(crate) fn status_snapshot(&self, pathspec: &str, all_untracked: bool) -> Result<Option<StatusSnapshot>, VcsError> {
        let mut status_args = vec!["status", "--porcelain=v2", "-z", "--branch", "--no-renames"];
        if all_untracked {
            status_args.push("--untracked-files=all");
        }
        if !pathspec.is_empty() {
            status_args.extend(["--", pathspec]);
        }
        let status = self.git().output(&status_args)?;
        if !status.status.success() {
            return Ok(None);
        }
        Ok(Some(parse_porcelain_v2(&status.stdout)))
    }

    pub(crate) fn cached_files(&self, pathspec: &str) -> Result<Vec<String>, VcsError> {
        let mut list_args = vec!["ls-files", "-z", "--cached"];
        if !pathspec.is_empty() {
            list_args.extend(["--", pathspec]);
        }
        Ok(self.git().run(&list_args)?.split('\0').filter(|path| !path.is_empty()).map(str::to_string).collect())
    }

    pub(crate) fn merge_file_status(snapshot: &StatusSnapshot, cached: Vec<String>) -> BTreeMap<String, FileStatus> {
        let mut bits: BTreeMap<String, u32> = BTreeMap::new();
        for (path, flag) in &snapshot.entries {
            *bits.entry(path.clone()).or_default() |= *flag;
        }
        for path in cached {
            bits.entry(path).or_default();
        }
        bits.into_iter()
            .map(|(path, flags)| (path.clone(), FileStatus { path, status: convert_status(flags), flags }))
            .collect()
    }

    pub(crate) fn file_status_from(&self, pathspec: &str, snapshot: Option<&StatusSnapshot>) -> Result<BTreeMap<String, FileStatus>, VcsError> {
        let Some(snapshot) = snapshot else {
            return Ok(BTreeMap::new());
        };
        Ok(Self::merge_file_status(snapshot, self.cached_files(pathspec)?))
    }

    pub fn file_status(&self, pathspec: &str) -> Result<BTreeMap<String, FileStatus>, VcsError> {
        let snapshot = self.status_snapshot(pathspec, true)?;
        self.file_status_from(pathspec, snapshot.as_ref())
    }

    pub fn current_branch_name(&self) -> String {
        if self.git().head_is_unborn() {
            return String::new();
        }
        match self.git().try_run(&["symbolic-ref", "-q", "HEAD"]) {
            Some(name) => name.trim().strip_prefix("refs/heads/").unwrap_or(name.trim()).to_string(),
            None => "HEAD".to_string(),
        }
    }
}

pub fn update_remote_status(local_changes: &BTreeSet<String>, remote_changes: &BTreeSet<String>, files: &mut BTreeMap<String, FileStatus>) {
    for (path, file) in files.iter_mut().filter(|(_, file)| file.status == GitStatus::Current) {
        if local_changes.contains(path) {
            file.status = GitStatus::Ahead;
        } else if remote_changes.contains(path) {
            file.status = GitStatus::Behind;
        }
    }
}
