// Port of the Git integration switches of KiCad 10.0.8 kicad/project_tree_pane.cpp (`PROJECT_TREE_PANE::onRight` and
// `onGitRemoveVCS`): `m_Git.enableGit` of the common settings and `m_GitIntegrationDisabled` of the project's local
// settings (`git.integration_disabled` in the `.kicad_prl`).

use std::fs;
use std::path::PathBuf;

use serde_json::Value;

use crate::project::local_settings::LocalSettings;

fn local_settings_file(dir: &std::path::Path, name: &str) -> PathBuf {
    dir.join(format!("{name}.kicad_prl"))
}

fn read_local_settings(dir: &std::path::Path, name: &str) -> LocalSettings {
    let file = local_settings_file(dir, name);
    fs::read_to_string(&file)
        .ok()
        .and_then(|text| LocalSettings::parse(&text).ok())
        .unwrap_or_else(|| LocalSettings::new_default(&format!("{name}.kicad_prl")))
}

pub fn integration_disabled(dir: &std::path::Path, name: &str) -> bool {
    read_local_settings(dir, name).get("git.integration_disabled").and_then(Value::as_bool).unwrap_or(false)
}

pub fn set_integration_disabled(dir: &std::path::Path, name: &str, disabled: bool) -> Result<(), String> {
    let mut local = read_local_settings(dir, name);
    local.set("git.integration_disabled", Value::Bool(disabled));
    let file = local_settings_file(dir, name);
    fs::write(&file, local.write()).map_err(|error| format!("{}: {error}", file.display()))
}
