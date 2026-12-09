//! Opaque .epkg file delivery. Format and project validation happen before import
//! into the project repository; this layer never extracts archive paths.
use serde::{Deserialize, Serialize};
use std::{
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
    time::{SystemTime, UNIX_EPOCH},
};

static TEMP_ID: AtomicU64 = AtomicU64::new(0);

#[derive(Debug, Serialize)]
pub struct ProjectPackageFile {
    pub name: String,
    pub bytes: Vec<u8>,
}

#[derive(Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SaveProjectPackageRequest {
    pub file_name: String,
    pub bytes: Vec<u8>,
}

pub fn validate_name(name: &str) -> Result<(), String> {
    if name.contains(['/', '\\', '\0'])
        || !Path::new(name)
            .extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("epkg"))
    {
        return Err("项目包必须使用 .epkg 扩展名".into());
    }
    Ok(())
}

pub fn read_package(path: &Path) -> Result<ProjectPackageFile, String> {
    let name = path
        .file_name()
        .and_then(|value| value.to_str())
        .ok_or("项目包文件名不是有效Unicode")?;
    validate_name(name)?;
    // Check before opening as well, so selecting a directory/device does not
    // start a blocking read. No application-level file capacity limit.
    if !fs::metadata(path)
        .map_err(|_| "无法读取项目包信息")?
        .is_file()
    {
        return Err("请选择普通 .epkg 项目包文件".into());
    }
    let mut file = File::open(path).map_err(|_| "无法读取选中的项目包")?;
    if !file.metadata().map_err(|_| "无法读取项目包信息")?.is_file() {
        return Err("请选择普通 .epkg 项目包文件".into());
    }
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes).map_err(|_| "项目包读取失败")?;
    Ok(ProjectPackageFile {
        name: name.to_owned(),
        bytes,
    })
}

/// The selected destination is replaced only after all bytes have been written
/// and synced beside it. Never append a suffix to a user-confirmed path.
pub fn write_package(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let name = path
        .file_name()
        .and_then(|value| value.to_str())
        .ok_or("项目包文件名不是有效Unicode")?;
    validate_name(name)?;
    let parent = path.parent().ok_or("项目包保存路径无效")?;
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|_| "无法创建临时项目包")?
        .as_nanos();
    let temporary = parent.join(format!(
        ".emulation-project-{}-{}-{}.tmp",
        std::process::id(),
        stamp,
        TEMP_ID.fetch_add(1, Ordering::Relaxed)
    ));
    let result = (|| {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
            .map_err(|_| "无法创建项目包，请检查目录权限")?;
        file.write_all(bytes)
            .and_then(|_| file.sync_all())
            .map_err(|_| "项目包写入失败，原文件未替换")?;
        drop(file);
        fs::rename(&temporary, path).map_err(|_| "无法替换项目包，原文件保留")?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn directory() -> std::path::PathBuf {
        let root = std::env::temp_dir().join(format!(
            "emulation-package-test-{}-{}",
            std::process::id(),
            TEMP_ID.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir_all(&root).unwrap();
        root
    }

    #[test]
    fn preserves_binary_bytes_with_no_source_file_capacity_limit() {
        let root = directory();
        let path = root.join("打磨工位.EPKG");
        let bytes: Vec<u8> = (0..2 * 1024 * 1024)
            .map(|index| (index % 256) as u8)
            .collect();
        write_package(&path, &bytes).unwrap();
        let loaded = read_package(&path).unwrap();
        assert_eq!(loaded.name, "打磨工位.EPKG");
        assert_eq!(loaded.bytes, bytes);
        write_package(&path, b"replacement").unwrap();
        assert_eq!(fs::read(&path).unwrap(), b"replacement");
        assert_eq!(fs::read_dir(&root).unwrap().count(), 1);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn rejects_wrong_extensions_and_never_changes_the_confirmed_path() {
        let root = directory();
        let selected = root.join("project");
        let similar = root.join("project.epkg");
        fs::write(&selected, b"selected").unwrap();
        fs::write(&similar, b"similar").unwrap();
        assert!(read_package(&selected).is_err());
        assert!(write_package(&selected, b"replacement").is_err());
        for name in [
            "x.zip",
            "x.epkg.exe",
            "../x.epkg",
            "a\\x.epkg",
            "x\0.epkg",
            ".epkg",
        ] {
            assert!(validate_name(name).is_err(), "{name}");
        }
        assert_eq!(fs::read(&selected).unwrap(), b"selected");
        assert_eq!(fs::read(&similar).unwrap(), b"similar");
        assert_eq!(fs::read_dir(&root).unwrap().count(), 2);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn failed_replace_preserves_destination_and_removes_temporary_file() {
        let root = directory();
        let destination = root.join("existing.epkg");
        fs::create_dir(&destination).unwrap();
        fs::write(destination.join("sentinel"), b"keep me").unwrap();
        assert!(read_package(&destination).is_err());
        assert!(write_package(&destination, b"replacement").is_err());
        assert_eq!(fs::read(destination.join("sentinel")).unwrap(), b"keep me");
        assert_eq!(fs::read_dir(&root).unwrap().count(), 1);
        assert!(write_package(&root.join("missing").join("x.epkg"), b"data").is_err());
        fs::remove_dir_all(root).unwrap();
    }
}
