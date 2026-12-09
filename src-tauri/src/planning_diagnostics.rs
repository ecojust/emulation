//! Native delivery for a planning diagnostic report. Validation establishes its
//! transport format only; exporting never certifies or changes a robot path.
use emulation_core::grinding::{GrindingDiagnostics, MAX_TARGETS};
use serde::Deserialize;
use std::{
    fs::{self, OpenOptions},
    io::Write,
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
    time::{SystemTime, UNIX_EPOCH},
};

// A full 20,000-event report includes two full-precision candidates and two
// formatted robtargets per connection. Readable JSON can exceed 32 MiB.
pub const MAX_REPORT_BYTES: usize = 128 * 1024 * 1024;
static TEMP_ID: AtomicU64 = AtomicU64::new(0);

#[derive(Deserialize)]
struct Report {
    diagnostics: GrindingDiagnostics,
}

pub fn validate_text(text: &str) -> Result<(), String> {
    if text.len() > MAX_REPORT_BYTES {
        return Err("规划记录超过 128 MiB 导出限制".into());
    }
    // Serde structs may accept positional sequences; the exported envelope must
    // remain a JSON object rather than an array carrying equivalent fields.
    if !text.trim_start().starts_with('{') {
        return Err("规划记录必须是 JSON 对象".into());
    }
    let report: Report = serde_json::from_str(text).map_err(|_| "规划记录不是有效的诊断 JSON 对象")?;
    let trace = report.diagnostics;
    if trace.version != 1
        || !matches!(trace.mode.as_str(), "auto" | "fixed")
        || !(0. ..=1000.).contains(&trace.clearance_mm)
        || !(1..=MAX_TARGETS).contains(&trace.targets.len())
        || trace.events.len() > 20_000
        || trace.targets.iter().enumerate().any(|(index, target)| {
            target.target_index != index || target.position.iter().any(|value| value.abs() > 1e6)
        })
        || trace.events.iter().any(|event| {
            !matches!(event.stage.as_str(), "start" | "ik" | "candidate" | "connection" | "search" | "result")
                || !matches!(event.outcome.as_str(), "passed" | "rejected" | "info")
                || event.target_index.is_some_and(|index| index >= trace.targets.len())
                || event.from_target_index.is_some_and(|index| index >= trace.targets.len())
                || event.sample_t.is_some_and(|value| !(0. ..=1.).contains(&value))
        })
    {
        return Err("规划记录版本、点列表或检查事件无效".into());
    }
    Ok(())
}

fn validate_path(path: &Path) -> Result<(), String> {
    if !path.is_absolute()
        || path.file_stem().is_none_or(|name| name.is_empty())
        || !path.extension().is_some_and(|extension| extension.eq_ignore_ascii_case("json"))
    {
        return Err("请在保存对话框中选择本机完整路径并保留 .json 扩展名；不会更改已确认的路径".into());
    }
    Ok(())
}

/// Write beside the chosen destination, then replace it only after the complete
/// UTF-8 report has been synced. Never append a suffix to the confirmed path.
pub fn write_report(path: &Path, text: &str) -> Result<(), String> {
    validate_path(path)?;
    validate_text(text)?;
    let parent = path.parent().ok_or("规划记录保存路径无效")?;
    let stamp = SystemTime::now().duration_since(UNIX_EPOCH)
        .map_err(|_| "无法创建临时规划记录")?.as_nanos();
    let temporary = parent.join(format!(".emulation-planning-{}-{}-{}.tmp",
        std::process::id(), stamp, TEMP_ID.fetch_add(1, Ordering::Relaxed)));
    let result = (|| {
        let mut file = OpenOptions::new().write(true).create_new(true).open(&temporary)
            .map_err(|_| "无法创建规划记录，请检查目录权限")?;
        file.write_all(text.as_bytes()).and_then(|_| file.sync_all())
            .map_err(|_| "规划记录写入失败，原文件未替换")?;
        drop(file);
        fs::rename(&temporary, path).map_err(|_| "无法替换规划记录，原文件保留")?;
        Ok(())
    })();
    if result.is_err() { let _ = fs::remove_file(&temporary); }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn report() -> String {
        serde_json::to_string_pretty(&json!({
            "outcome": {"status":"failure","message":"第 1 点：模型内部无法确定"},
            "objectNames": {"surface-1":"加工工件"},
            "diagnostics": {"version":1,"mode":"auto","clearanceMm":5,
                "checkedIntervals":1,"ikCalls":1,"droppedEvents":0,
                "targets":[{"targetIndex":0,"position":[1,2,3],"attempts":1,"ikSolutions":0,"accepted":0,"rejected":0}],
                "events":[{"stage":"result","outcome":"rejected","code":"unreachable","message":"没有可用逆解","targetIndex":0}]}
        })).unwrap()
    }
    fn directory() -> std::path::PathBuf {
        let path = std::env::temp_dir().join(format!("emulation-report-test-{}-{}",
            std::process::id(), TEMP_ID.fetch_add(1, Ordering::Relaxed)));
        fs::create_dir_all(&path).unwrap(); path
    }

    #[test]
    fn validates_version_shape_event_references_and_bounded_bytes() {
        validate_text(&report()).unwrap();
        for input in ["null", "[]", "{}", "{broken", "{\"diagnostics\":{\"version\":1}}"] {
            assert!(validate_text(input).is_err());
        }
        for (field, value) in [("version", json!(2)), ("mode", json!("invented")), ("clearanceMm", json!(-1))] {
            let mut value_report: serde_json::Value = serde_json::from_str(&report()).unwrap();
            value_report["diagnostics"][field] = value;
            assert!(validate_text(&value_report.to_string()).is_err());
        }
        let envelope: serde_json::Value = serde_json::from_str(&report()).unwrap();
        assert!(validate_text(&json!([envelope["diagnostics"]]).to_string()).is_err());
        let mut bad: serde_json::Value = serde_json::from_str(&report()).unwrap();
        bad["diagnostics"]["events"][0]["targetIndex"] = json!(1);
        assert!(validate_text(&bad.to_string()).is_err());
        assert!(validate_text(&" ".repeat(MAX_REPORT_BYTES + 1)).unwrap_err().contains("128 MiB"));
    }

    #[test]
    fn full_paired_robtarget_report_above_32_mib_keeps_every_utf8_byte() {
        let candidate = |target_index, x| json!({
            "targetIndex":target_index,"candidateIndex":47,"rollDeg":-15,
            "pose":{"position":[x,12.345678901234567,456.7890123456789],
                "orientation":[0.10259783520851541,0.20519567041703082,0.3077935056255462,0.9233805168766387]},
            "joints":[12.345678901234567,-23.456789012345678,34.56789012345678,
                -45.67890123456789,56.7890123456789,-67.89012345678901],
            "configuration":[0,-1,-1,0]
        });
        let from = candidate(0, 345.6789012345679);
        let to = candidate(1, 346.7890123456789);
        let from_robtarget = "[[345.678901,12.345679,456.789012],[0.102597835,0.205195670,0.307793506,0.923380517],[0,-1,-1,0],[9E9,9E9,9E9,9E9,9E9,9E9]]";
        let to_robtarget = "[[346.789012,12.345679,456.789012],[0.102597835,0.205195670,0.307793506,0.923380517],[0,-1,-1,0],[9E9,9E9,9E9,9E9,9E9,9E9]]";
        let attempt = json!({
            "stage":"connection","outcome":"info","code":"connection_attempt",
            "message":"开始验证这两个候选之间的连续运动。",
            "targetIndex":1,"fromTargetIndex":0,"candidateIndex":47,"rollDeg":-15,
            "fromCandidate":from,"toCandidate":to,
            "fromRobtarget":from_robtarget,"toRobtarget":to_robtarget
        });
        let mut rejected = attempt.clone();
        rejected["outcome"] = json!("rejected");
        rejected["code"] = json!("connection_failed");
        rejected["message"] = json!("机器人或工具的保守包络与禁入区或所选模型相交（或模型内部无法确定）。");
        rejected["sampleT"] = json!(0.12345678901234567);
        rejected["collision"] = json!({"kind":"model","objectId":"m".repeat(128),
            "bodyIndex":6,"bodyKind":"tool","reason":"uncertain","paddingMm":5});
        let first = json!({"stage":"search","outcome":"info","code":"select_first",
            "message":"选择首点候选。","targetIndex":0,"toCandidate":from,"toRobtarget":from_robtarget});
        let terminal = json!({"stage":"result","outcome":"rejected","code":"collision",
            "message":"没有找到通过连续碰撞认证的完整路径。","targetIndex":1});

        // Match the actual cap: 19,999 ordinary records and one terminal slot.
        // Serialize one pair once, then repeat its readable bytes to avoid a
        // second huge in-memory JSON tree solely for this regression fixture.
        let readable_event = |value: &serde_json::Value| serde_json::to_string_pretty(value)
            .unwrap().lines().map(|line| format!("      {line}")).collect::<Vec<_>>().join("\n");
        let pair = format!(",\n{},\n{}", readable_event(&attempt), readable_event(&rejected));
        let mut events = readable_event(&first);
        for _ in 0..9_999 { events.push_str(&pair); }
        events.push_str(&format!(",\n{}", readable_event(&terminal)));
        let mut envelope: serde_json::Value = serde_json::from_str(&report()).unwrap();
        envelope["diagnostics"]["autoStrategy"] = json!("backtracking");
        envelope["diagnostics"]["basePose"] = json!({"position":[0,0,0],"orientation":[1,0,0,0]});
        envelope["diagnostics"]["targets"] = json!([
            {"targetIndex":0,"position":from["pose"]["position"],"attempts":1,"ikSolutions":48,"accepted":48,"rejected":0},
            {"targetIndex":1,"position":to["pose"]["position"],"attempts":1,"ikSolutions":48,"accepted":48,"rejected":0}
        ]);
        envelope["diagnostics"]["events"] = json!([]);
        let text = serde_json::to_string_pretty(&envelope).unwrap()
            .replace("\"events\": []", &format!("\"events\": [\n{events}\n    ]"));
        assert!(text.len() > 32 * 1024 * 1024, "fixture must reproduce the old limit failure");
        assert!(text.len() < MAX_REPORT_BYTES);
        validate_text(&text).unwrap();
        let parsed: Report = serde_json::from_str(&text).unwrap();
        assert_eq!(parsed.diagnostics.events.len(), 20_000);
        drop(parsed);
        let root = directory(); let path = root.join("完整规划过程.json");
        write_report(&path, &text).unwrap();
        assert_eq!(fs::read(&path).unwrap(), text.as_bytes());
        assert_eq!(fs::read_dir(&root).unwrap().count(), 1);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn preserves_exact_unicode_report_and_replaces_only_confirmed_destination() {
        let root = directory(); let path = root.join("路径诊断.JSON"); let text = report();
        fs::write(&path, "old").unwrap();
        write_report(&path, &text).unwrap();
        assert_eq!(fs::read_to_string(&path).unwrap(), text);
        assert_eq!(fs::read_dir(&root).unwrap().count(), 1);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn invalid_report_or_extension_never_overwrites_or_appends_a_suffix() {
        let root = directory(); let selected = root.join("report"); let similar = root.join("report.json");
        fs::write(&selected, "selected").unwrap(); fs::write(&similar, "keep").unwrap();
        assert!(write_report(&selected, &report()).is_err());
        assert!(write_report(&root.join("report.txt"), &report()).is_err());
        assert!(write_report(&similar, "{}").is_err());
        assert!(write_report(Path::new("relative.json"), &report()).is_err());
        assert_eq!(fs::read_to_string(&selected).unwrap(), "selected");
        assert_eq!(fs::read_to_string(&similar).unwrap(), "keep");
        assert_eq!(fs::read_dir(&root).unwrap().count(), 2);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn failed_destination_preserves_existing_contents_and_cleans_temporary_file() {
        let root = directory(); let destination = root.join("occupied.json");
        fs::create_dir(&destination).unwrap(); fs::write(destination.join("keep"), "unchanged").unwrap();
        assert!(write_report(&destination, &report()).is_err());
        assert_eq!(fs::read_to_string(destination.join("keep")).unwrap(), "unchanged");
        assert_eq!(fs::read_dir(&root).unwrap().count(), 1);
        fs::remove_dir_all(root).unwrap();
    }
}
