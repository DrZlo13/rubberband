// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! The code version for `route.json`: the git commit, `+` when the tree has changes. A tree copied without
//! `.git` (tools/remote.sh) gets it from `RB_VERSION`, else `unknown`.

fn main() {
    let git = |args: &[&str]| std::process::Command::new("git").args(args).output().ok().filter(|o| o.status.success()).map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string());
    let v = match std::env::var("RB_VERSION").ok().or_else(|| git(&["rev-parse", "--short", "HEAD"]).map(|h| {
        let dirty = git(&["status", "--porcelain", "--untracked-files=no"]).is_some_and(|s| !s.is_empty());
        format!("{h}{}", if dirty { "+" } else { "" })
    })) {
        Some(v) => v,
        None => "unknown".into(),
    };
    println!("cargo:rustc-env=RB_VERSION={v}");
    println!("cargo:rerun-if-env-changed=RB_VERSION");
    println!("cargo:rerun-if-changed=.git/HEAD");
    println!("cargo:rerun-if-changed=.git/index");
    println!("cargo:rerun-if-changed=src");
}
