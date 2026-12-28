use super::*;
use sha2::{Digest, Sha256};
use std::io::Write;

#[test]
fn parse_version_handles_nestcraft_and_v_prefixes() {
    assert_eq!(
        parse_version("nestcraft-v0.2.1"),
        Some(semver::Version::new(0, 2, 1))
    );
    assert_eq!(parse_version("v1.0.0"), Some(semver::Version::new(1, 0, 0)));
    assert_eq!(parse_version("0.3.4"), Some(semver::Version::new(0, 3, 4)));
    assert_eq!(parse_version("not-a-version"), None);
}

#[test]
fn is_newer_ignores_prereleases_and_compares_semver() {
    assert!(is_newer("nestcraft-v0.2.0", "0.1.9"));
    assert!(!is_newer("nestcraft-v0.2.0-rc.1", "0.1.9"));
    assert!(!is_newer("nestcraft-v0.1.0", "0.1.0"));
    assert!(is_newer("nestcraft-v0.1.1", "0.1.0-nightly.20261213"));
}

#[test]
fn github_list_filters_drafts_prereleases_and_solidcraft_tags() {
    let json = serde_json::json!([
        {
            "tag_name": "v9.9.9",
            "draft": false,
            "prerelease": false,
            "html_url": "https://github.com/yuvalabou/solidcraft/releases/tag/v9.9.9",
            "body": "SolidCraft release, should be ignored",
            "assets": []
        },
        {
            "tag_name": "nestcraft-v0.5.0",
            "draft": true,
            "prerelease": false,
            "html_url": "https://github.com/yuvalabou/solidcraft/releases/tag/nestcraft-v0.5.0",
            "body": "Draft",
            "assets": []
        },
        {
            "tag_name": "nestcraft-v0.4.0-rc.1",
            "draft": false,
            "prerelease": true,
            "html_url": "https://github.com/yuvalabou/solidcraft/releases/tag/nestcraft-v0.4.0-rc.1",
            "body": "RC",
            "assets": []
        },
        {
            "tag_name": "nestcraft-v0.3.0",
            "draft": false,
            "prerelease": false,
            "html_url": "https://github.com/yuvalabou/solidcraft/releases/tag/nestcraft-v0.3.0",
            "body": "Newest stable",
            "assets": [
                {
                    "name": "nestcraft-0.3.0-windows-x64-portable.zip",
                    "browser_download_url": "https://github.com/yuvalabou/solidcraft/releases/download/nestcraft-v0.3.0/nestcraft-0.3.0-windows-x64-portable.zip",
                    "size": 12345
                },
                {
                    "name": "SHA256SUMS.txt",
                    "browser_download_url": "https://github.com/yuvalabou/solidcraft/releases/download/nestcraft-v0.3.0/SHA256SUMS.txt",
                    "size": 128
                }
            ]
        },
        {
            "tag_name": "nestcraft-v0.2.0",
            "draft": false,
            "prerelease": false,
            "html_url": "https://github.com/yuvalabou/solidcraft/releases/tag/nestcraft-v0.2.0",
            "body": "Older",
            "assets": []
        }
    ]);
    let rel = Release::parse_github_list(json.to_string().as_bytes())
        .expect("parse")
        .expect("some release");
    assert_eq!(rel.tag, "nestcraft-v0.3.0");
    assert_eq!(rel.version, "0.3.0");
    assert_eq!(rel.assets.len(), 2);
    assert!(rel.asset_for(&InstallKind::WindowsPortable, "x86_64").is_some());
}

#[test]
fn memo_persistence_and_offer_rules() {
    let dir = std::env::temp_dir().join(format!("nestcraft_update_memo_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let memo = Memo {
        skipped_version: Some("0.2.0".into()),
        remind_after: 1000.0,
        custom_feed_url: Some("https://shop.local/nestcraft.json".into()),
        ..Default::default()
    };
    memo.save_to_dir(&dir).expect("save");

    let loaded = Memo::load_from_dir(&dir);
    assert_eq!(loaded, memo);

    let rel = Release {
        tag: "nestcraft-v0.2.0".into(),
        version: "0.2.0".into(),
        notes: String::new(),
        html_url: RELEASES_PAGE.into(),
        assets: Vec::new(),
    };
    assert!(!loaded.offers(&rel, "0.1.0", 2000.0));

    let rel2 = Release {
        tag: "nestcraft-v0.3.0".into(),
        version: "0.3.0".into(),
        ..rel
    };
    assert!(!loaded.offers(&rel2, "0.1.0", 500.0));
    assert!(loaded.offers(&rel2, "0.1.0", 1500.0));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn expected_sha256_and_zip_swap_work() {
    let sums = "deadbeefdeadbeefdeadbeefdeadbeefdeadbeefdeadbeefdeadbeefdeadbeef  other.zip\n\
                0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef *nestcraft-0.2.0-windows-x64-portable.zip\n";
    assert_eq!(
        install::expected_sha256(sums, "nestcraft-0.2.0-windows-x64-portable.zip").as_deref(),
        Some("0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef")
    );
    assert_eq!(install::expected_sha256(sums, "missing.zip"), None);

    let dir = std::env::temp_dir().join(format!("nestcraft_update_swap_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("mkdir");

    let exe_path = dir.join("nestcraft.exe");
    std::fs::write(&exe_path, b"old-binary").expect("write old");

    let zip_path = dir.join("pkg.zip");
    {
        let f = std::fs::File::create(&zip_path).expect("create zip");
        let mut zw = zip::ZipWriter::new(f);
        let opts = zip::write::SimpleFileOptions::default();
        zw.start_file("nestcraft.exe", opts).expect("start file");
        zw.write_all(b"new-binary").expect("write new");
        zw.finish().expect("finish zip");
    }

    let expected_hash: String = Sha256::digest(std::fs::read(&zip_path).expect("read zip"))
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    assert_eq!(
        install::sha256_file(&zip_path).expect("sha256"),
        expected_hash
    );

    let outcome = install::apply(&install::Method::PortableZip(exe_path.clone()), &zip_path)
        .expect("apply portable zip");
    assert_eq!(outcome, install::Outcome::Restart(exe_path.clone()));
    assert_eq!(std::fs::read(&exe_path).expect("read swapped"), b"new-binary");

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn custom_feed_rejects_remote_http_but_allows_https_and_loopback() {
    assert!(!is_allowed_url(
        "http://evil.example/nestcraft.exe",
        Some("http://evil.example/feed.json")
    ));
    assert!(!is_allowed_url(
        "http://localhost.evil.example/nestcraft.exe",
        Some("http://localhost.evil.example/feed.json")
    ));
    assert!(is_allowed_url(
        "http://127.0.0.1:8080/nestcraft.exe",
        Some("http://127.0.0.1:8080/feed.json")
    ));
    assert!(is_allowed_url(
        "https://shop.local/nestcraft.exe",
        Some("https://shop.local/feed.json")
    ));
    assert!(matches!(
        fetch_latest(None, Some("http://updates.example.com/feed.json")),
        Err(FetchError::Failed(msg)) if msg.contains("https://")
    ));
}

#[test]
fn check_on_startup_and_daily_auto_check_are_independent() {
    let mut memo = Memo::default();
    assert!(memo.check_on_startup);
    assert!(memo.auto_check);
    assert!(memo.due(100.0, true));

    // Disabling startup check suppresses launch check but preserves daily check.
    memo.check_on_startup = false;
    assert!(!memo.due(100.0, true));
    assert!(memo.due(CHECK_INTERVAL_S + 10.0, false));

    // Disabling daily auto_check still allows startup check when enabled.
    memo.check_on_startup = true;
    memo.auto_check = false;
    assert!(memo.due(100.0, true));
    assert!(!memo.due(CHECK_INTERVAL_S + 10.0, false));

    // Rate limit suppresses both.
    memo.rate_limited_until = 500.0;
    assert!(!memo.due(100.0, true));
}
