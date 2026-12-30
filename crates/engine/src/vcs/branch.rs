// Port of the branch functions of KiCad 10.0.8 common/git/libgit_backend.cpp (`SwitchToBranch`, `BranchExists`,
// `CreateBranch`) and of common/dialogs/git/dialog_git_switch.cpp (`GetBranches`).

use std::collections::BTreeMap;
use std::fmt;

use super::{Repo, VcsError};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SwitchError {
    BranchNotFound(String),
    CheckoutFailed(String),
    Error(String),
}

impl fmt::Display for SwitchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (SwitchError::BranchNotFound(message) | SwitchError::CheckoutFailed(message) | SwitchError::Error(message)) = self;
        f.write_str(message)
    }
}

impl std::error::Error for SwitchError {}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BranchData {
    pub commit_string: String,
    pub last_updated: i64,
    pub is_remote: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct BranchListing {
    pub all: BTreeMap<String, BranchData>,
    pub names: Vec<String>,
    pub current: Option<String>,
    pub current_remote: Option<String>,
    pub head_message: Option<String>,
}

fn detail(error: &VcsError) -> String {
    match error {
        VcsError::Git { message, .. } => message.clone(),
        other => other.to_string(),
    }
}

impl Repo {
    fn lookup_branch_reference(&self, name: &str) -> Option<String> {
        if name.is_empty() || name.starts_with('-') {
            return None;
        }
        let full = self.git().try_run(&["rev-parse", "--verify", "-q", "--symbolic-full-name", name])?;
        Some(full.trim().to_string()).filter(|full| !full.is_empty())
    }

    pub(crate) fn list_branches(&self) -> BranchListing {
        let format = "--format=%(refname)%00%(symref)%00%(objecttype)%00%(committerdate:unix)%00%(HEAD)%00%(upstream:remotename)%00%(contents)%00";
        let Some(list) = self.git().try_run(&["for-each-ref", format, "refs/heads", "refs/remotes"]) else {
            return BranchListing::default();
        };
        let fields: Vec<&str> = list.split('\0').collect();
        let mut all = BTreeMap::new();
        let mut current = None;
        let mut current_remote = None;
        let mut head_message = None;
        let mut by_time: BTreeMap<i64, String> = BTreeMap::new();
        for record in fields.chunks_exact(7) {
            let reference = record[0].trim_start_matches(['\r', '\n']);
            if let Some(name) = reference.strip_prefix("refs/heads/") {
                if let Ok(time) = record[3].parse::<i64>() {
                    if record[4] == "*" {
                        current = Some(name.to_string());
                    } else {
                        by_time.entry(time).or_insert_with(|| name.to_string());
                    }
                }
                if record[4] == "*" {
                    current_remote = (!record[5].is_empty()).then(|| record[5].to_string());
                    head_message = Some(record[6].trim_end_matches('\n').to_string());
                }
            }
            if record[1].is_empty() && record[2] == "commit" {
                let (name, is_remote) = match (reference.strip_prefix("refs/heads/"), reference.strip_prefix("refs/remotes/")) {
                    (Some(name), _) => (name, false),
                    (None, Some(name)) => (name, true),
                    (None, None) => continue,
                };
                let data = BranchData { commit_string: record[6].to_string(), last_updated: record[3].parse().unwrap_or(0), is_remote };
                all.insert(name.to_string(), data);
            }
        }
        let names = current.iter().cloned().chain(by_time.into_values().rev()).collect();
        BranchListing { all, names, current, current_remote, head_message }
    }

    pub fn branch_exists(&self, name: &str) -> bool {
        self.lookup_branch_reference(name).is_some()
    }

    pub fn create_branch(&self, name: &str) -> Result<(), VcsError> {
        self.git().run(&["branch", "--no-track", "--", name, "HEAD"]).map(drop)
    }

    pub fn switch_to_branch(&self, name: &str) -> Result<(), SwitchError> {
        let Some(reference) = self.lookup_branch_reference(name) else {
            return Err(SwitchError::BranchNotFound(format!("Failed to lookup branch '{name}': the reference does not exist")));
        };
        let object = |suffix: &str| self.git().run(&["rev-parse", "--verify", &format!("{reference}^{{{suffix}}}")]).map(|oid| oid.trim().to_string());
        let (commit, tree) = match (object("commit"), object("tree")) {
            (Ok(commit), Ok(tree)) => (commit, tree),
            (Err(error), _) | (_, Err(error)) => {
                return Err(SwitchError::Error(format!("Failed to find branch head for '{name}': {}", detail(&error))));
            }
        };
        let base = if self.git().head_is_unborn() {
            self.git()
                .run_with(&["hash-object", "-t", "tree", "--stdin"], &[], b"", None)
                .map(|oid| oid.trim().to_string())
                .map_err(|error| SwitchError::Error(format!("Failed to switch to branch '{name}': {}", detail(&error))))?
        } else {
            "HEAD".to_string()
        };
        self.git()
            .run(&["read-tree", "-m", "-u", &base, &tree])
            .map_err(|error| SwitchError::CheckoutFailed(format!("Failed to switch to branch '{name}': {}", detail(&error))))?;
        let head_error = |error: VcsError| SwitchError::Error(format!("Failed to update HEAD reference for branch '{name}': {}", detail(&error)));
        if let Some(shorthand) = reference.strip_prefix("refs/remotes/") {
            let local = shorthand.split_once('/').map_or(shorthand, |(_, rest)| rest);
            let local_reference = format!("refs/heads/{local}");
            if !self.git().succeeds(&["rev-parse", "--verify", "-q", &local_reference]) {
                self.git()
                    .run(&["branch", "--no-track", "--", local, &commit])
                    .map_err(|error| SwitchError::Error(format!("Failed to create local branch '{local}': {}", detail(&error))))?;
                let _ = self.git().run(&["branch", &format!("--set-upstream-to={shorthand}"), local]);
            }
            self.git().run(&["symbolic-ref", "HEAD", &local_reference]).map(drop).map_err(head_error)
        } else if reference.starts_with("refs/heads/") {
            self.git().run(&["symbolic-ref", "HEAD", &reference]).map(drop).map_err(head_error)
        } else {
            self.git().run(&["update-ref", "--no-deref", "HEAD", &commit]).map(drop).map_err(head_error)
        }
    }
}
