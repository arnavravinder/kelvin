use std::collections::BTreeMap;
use std::path::Path;

use super::branch::BranchData;
use super::index::UserConfig;
use super::local_history::{LocalHistory, Snapshot};
use super::preferences::{default_ssh_key, repository_ssh_key};
use super::secrets::{remote_user, stored_password};
use super::ssh::has_key_password;
use super::status::{FileStatus, update_remote_status};
use super::{Repo, VcsError, address_conn_type};

pub struct PanelSnapshot {
    pub prefix: String,
    pub branch: String,
    pub upstream: String,
    pub remote_url: String,
    pub has_remote: bool,
    pub has_local_commits: bool,
    pub has_head: bool,
    pub author: UserConfig,
    pub changes: Vec<(String, u32)>,
    pub branches: Vec<String>,
    pub all_branches: BTreeMap<String, BranchData>,
    pub last_message: String,
    pub snapshots: Vec<Snapshot>,
    pub files: BTreeMap<String, FileStatus>,
    pub connection: &'static str,
    pub remote_user: String,
    pub has_password: bool,
    pub ssh_key: String,
    pub ssh_key_has_password: bool,
    pub default_ssh_key: String,
}

pub fn panel_snapshot(dir: &Path, project_name: &str, amend: bool, need_author: bool, need_secrets: bool) -> Result<Option<PanelSnapshot>, VcsError> {
    let Ok(repo) = Repo::discover(dir) else {
        return Ok(None);
    };
    let prefix = repo.prefix();
    let (status, cached, branches, remotes, author, snapshots) = std::thread::scope(|scope| {
        let status = scope.spawn(|| repo.status_snapshot(prefix, true));
        let cached = scope.spawn(|| repo.cached_files(prefix));
        let branches = scope.spawn(|| repo.list_branches());
        let remotes = scope.spawn(|| repo.remotes());
        let author = need_author.then(|| scope.spawn(|| repo.user_config()));
        let snapshots = LocalHistory::new(dir).snapshots();
        let status = status.join().expect("vcs status thread finished");
        let cached = cached.join().expect("vcs cached files thread finished");
        let branches = branches.join().expect("vcs branches thread finished");
        let remotes = remotes.join().expect("vcs remotes thread finished");
        let author = author.map_or_else(UserConfig::default, |handle| handle.join().expect("vcs config thread finished"));
        (status, cached, branches, remotes, author, snapshots)
    });
    let status = status?;
    let mut files = match status.as_ref() {
        Some(snapshot) => Repo::merge_file_status(snapshot, cached?),
        None => BTreeMap::new(),
    };
    let header = status.as_ref().map(|snapshot| &snapshot.header);
    let changes = repo.commit_candidates_from(project_name, amend, status.as_ref())?;
    let (branch, upstream, remote_url, has_local_commits, has_head, last_message) = match header {
        Some(header) => {
            let different = repo.different_files_with(header);
            update_remote_status(&different.ahead, &different.behind, &mut files);
            let branch_remote = branches.current_remote.as_deref();
            let remote_name = remotes.remote_name_or_default(header, branch_remote);
            let has_head = !header.is_unborn();
            let last_message = if !has_head {
                String::new()
            } else if let Some(message) = branches.head_message {
                message
            } else {
                repo.log("HEAD", 1).ok().and_then(|mut commits| commits.pop()).map(|commit| commit.message).unwrap_or_default()
            };
            (
                header.current_branch_name(),
                remotes.upstream_shorthand(header, branch_remote),
                remotes.url_of(&remote_name),
                header.has_local_commits(),
                has_head,
                last_message,
            )
        }
        None => (String::new(), String::new(), String::new(), false, false, String::new()),
    };
    let ssh_key = if remote_url.is_empty() { String::new() } else { repository_ssh_key(&remote_url).unwrap_or_default() };
    let (has_password, ssh_key_has_password) = if need_secrets && !remote_url.is_empty() {
        (stored_password(&remote_url), !ssh_key.is_empty() && has_key_password(&ssh_key))
    } else {
        (false, false)
    };
    Ok(Some(PanelSnapshot {
        prefix: repo.prefix().to_string(),
        branch,
        upstream,
        has_remote: remotes.has_remote(),
        has_local_commits,
        has_head,
        author,
        changes,
        branches: branches.names,
        all_branches: branches.all,
        last_message,
        snapshots,
        files,
        connection: address_conn_type(&remote_url).name(),
        remote_user: remote_user(&remote_url),
        remote_url,
        has_password,
        ssh_key,
        ssh_key_has_password,
        default_ssh_key: default_ssh_key().unwrap_or_default(),
    }))
}
