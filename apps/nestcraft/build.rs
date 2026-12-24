//! Embeds `assets/icons/app/nestcraft.ico` and Windows version metadata into `nestcraft.exe`
//! as a compiled `.res` file with no external build dependencies or resource compiler.

#![forbid(unsafe_code)]

const RT_ICON: u16 = 3;
const RT_GROUP_ICON: u16 = 14;
const RT_VERSION: u16 = 16;
const LANGUAGE: u16 = 0x0409;
const ICON_FLAGS: u16 = 0x1010;
const GROUP_ICON_FLAGS: u16 = 0x1030;
const VERSION_FLAGS: u16 = 0x0030;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let icon = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/icons/app/nestcraft.ico");
    println!("cargo:rerun-if-changed={}", icon.display());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CARGO_PKG_VERSION");

    if std::env::var("CARGO_CFG_TARGET_OS")? != "windows"
        || std::env::var("CARGO_CFG_TARGET_ENV")? != "msvc"
    {
        return Ok(());
    }

    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").ok_or("missing OUT_DIR")?);
    let res = out.join("nestcraft.res");
    let ico = std::fs::read(&icon)?;
    let version = std::env::var("CARGO_PKG_VERSION")?;
    std::fs::write(&res, resource_file(&ico, &version)?)?;
    println!("cargo:rustc-link-arg-bin=nestcraft={}", res.display());
    Ok(())
}

fn resource_file(ico: &[u8], version: &str) -> Result<Vec<u8>, String> {
    let word = |at: usize| ico.get(at..at + 2).map(|b| u16::from_le_bytes([b[0], b[1]]));
    if word(0) != Some(0) || word(2) != Some(1) {
        return Err("nestcraft.ico is not a valid .ico file".into());
    }
    let count = usize::from(word(4).ok_or("nestcraft.ico header truncated")?);
    let mut out = Vec::new();
    entry(&mut out, 0, 0, 0, 0, &[]);

    let mut group = Vec::with_capacity(6 + 14 * count);
    put16(&mut group, 0);
    put16(&mut group, 1);
    put16(&mut group, u16::try_from(count).map_err(|_| "too many icon images")?);

    for n in 0..count {
        let dir = ico
            .get(6 + 16 * n..6 + 16 * (n + 1))
            .ok_or("nestcraft.ico directory truncated")?;
        let size = u32::from_le_bytes([dir[8], dir[9], dir[10], dir[11]]) as usize;
        let offset = u32::from_le_bytes([dir[12], dir[13], dir[14], dir[15]]) as usize;
        let data = offset
            .checked_add(size)
            .and_then(|end| ico.get(offset..end))
            .ok_or("nestcraft.ico image outside file bounds")?;
        let id = u16::try_from(n + 1).map_err(|_| "too many icon images")?;
        entry(&mut out, RT_ICON, id, ICON_FLAGS, LANGUAGE, data);
        group.extend_from_slice(&dir[..12]);
        put16(&mut group, id);
    }

    entry(&mut out, RT_GROUP_ICON, 1, GROUP_ICON_FLAGS, LANGUAGE, &group);
    entry(&mut out, RT_VERSION, 1, VERSION_FLAGS, LANGUAGE, &version_info(version));
    Ok(out)
}

fn entry(out: &mut Vec<u8>, kind: u16, name: u16, flags: u16, language: u16, data: &[u8]) {
    put32(out, data.len() as u32);
    put32(out, 32);
    put16(out, 0xFFFF);
    put16(out, kind);
    put16(out, 0xFFFF);
    put16(out, name);
    put32(out, 0);
    put16(out, flags);
    put16(out, language);
    put32(out, 0);
    put32(out, 0);
    out.extend_from_slice(data);
    pad4(out);
}

fn version_info(version: &str) -> Vec<u8> {
    let mut nums = version
        .split(['-', '+'])
        .next()
        .unwrap_or("")
        .split('.')
        .map(|p| p.parse::<u16>().unwrap_or(0));
    let mut next = || u32::from(nums.next().unwrap_or(0));
    let (major, minor, patch) = (next(), next(), next());
    let mut fixed = Vec::new();
    for v in [
        0xFEEF_04BD,
        0x0001_0000,
        major << 16 | minor,
        patch << 16,
        major << 16 | minor,
        patch << 16,
        0,
        0,
        0x0004_0004,
        1,
        0,
        0,
        0,
    ] {
        put32(&mut fixed, v);
    }
    let strings: Vec<Vec<u8>> = [
        ("CompanyName", "NestCraft contributors"),
        ("FileDescription", "NestCraft, 3D SLS nesting"),
        ("FileVersion", version),
        ("InternalName", "nestcraft"),
        ("OriginalFilename", "nestcraft.exe"),
        ("ProductName", "NestCraft"),
        ("ProductVersion", version),
    ]
    .iter()
    .map(|(k, v)| node(k, Value::Text(v), &[]))
    .collect();
    let table = node("040904B0", Value::None, &strings);
    let sfi = node("StringFileInfo", Value::None, &[table]);
    let mut translation = Vec::new();
    put16(&mut translation, LANGUAGE);
    put16(&mut translation, 1200);
    let var = node("Translation", Value::Binary(&translation), &[]);
    let vfi = node("VarFileInfo", Value::None, &[var]);
    node("VS_VERSION_INFO", Value::Binary(&fixed), &[sfi, vfi])
}

enum Value<'a> {
    None,
    Text(&'a str),
    Binary(&'a [u8]),
}

fn node(key: &str, value: Value<'_>, children: &[Vec<u8>]) -> Vec<u8> {
    let mut out = vec![0; 6];
    for unit in key.encode_utf16().chain([0]) {
        put16(&mut out, unit);
    }
    pad4(&mut out);
    let (value_len, kind) = match value {
        Value::None => (0, 1),
        Value::Text(text) => {
            let start = out.len();
            for unit in text.encode_utf16().chain([0]) {
                put16(&mut out, unit);
            }
            ((out.len() - start) / 2, 1)
        }
        Value::Binary(bytes) => {
            out.extend_from_slice(bytes);
            (bytes.len(), 0)
        }
    };
    for child in children {
        pad4(&mut out);
        out.extend_from_slice(child);
    }
    let len = out.len() as u16;
    out[0..2].copy_from_slice(&len.to_le_bytes());
    out[2..4].copy_from_slice(&(value_len as u16).to_le_bytes());
    out[4..6].copy_from_slice(&(kind as u16).to_le_bytes());
    out
}

fn pad4(out: &mut Vec<u8>) {
    while !out.len().is_multiple_of(4) {
        out.push(0);
    }
}

fn put16(out: &mut Vec<u8>, value: u16) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn put32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_le_bytes());
}
