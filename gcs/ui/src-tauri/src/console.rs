//! MAVLink console: runs one console line on rs_core (`ConsoleService.Run`) and forwards each output line to
//! the webview over a Tauri `Channel`. A run lasts until the core ends it or the UI stops it (`watch`).
//!
//! The grammar is parsed and enforced by rs_core; here we only bound the input the webview may send.

use std::collections::HashMap;
use std::sync::Mutex;

use serde::Serialize;
use tokio::task::AbortHandle;

use crate::pb;

/// Longest line rs_core accepts (`rs::app::console::kMaxLine`).
pub const MAX_LINE: usize = 512;
/// Callsigns are short; anything longer is not one of ours.
pub const MAX_VEHICLE: usize = 32;

/// Rejects input before it reaches the network: oversized, multi-line or control characters.
pub fn check_input(vehicle: &str, line: &str) -> Result<(), String> {
    if vehicle.len() > MAX_VEHICLE
        || !vehicle
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return Err("invalid vehicle name".into());
    }
    if line.trim().is_empty() {
        return Err("empty command".into());
    }
    if line.len() > MAX_LINE {
        return Err(format!("command longer than {MAX_LINE} characters"));
    }
    if line.chars().any(char::is_control) {
        return Err("command contains control characters".into());
    }
    Ok(())
}

/// One output line as the webview sees it. `kind` is INFO, RESULT, ERROR, MESSAGE, or END (the run is over;
/// `text` then says why if it ended abnormally).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ConsoleLine {
    pub kind: &'static str,
    pub text: String,
    pub ts_unix_ms: i64,
}

impl ConsoleLine {
    pub fn end(text: impl Into<String>) -> Self {
        Self {
            kind: "END",
            text: text.into(),
            ts_unix_ms: 0,
        }
    }
}

impl From<pb::ConsoleOutput> for ConsoleLine {
    fn from(o: pb::ConsoleOutput) -> Self {
        let kind = match pb::ConsoleKind::try_from(o.kind) {
            Ok(pb::ConsoleKind::ConsoleInfo) => "INFO",
            Ok(pb::ConsoleKind::ConsoleResult) => "RESULT",
            Ok(pb::ConsoleKind::ConsoleError) => "ERROR",
            Ok(pb::ConsoleKind::ConsoleMessage) => "MESSAGE",
            _ => "INFO",
        };
        Self {
            kind,
            text: o.text,
            ts_unix_ms: o.ts_unix_ms,
        }
    }
}

/// Running console calls, so the UI can stop one by id.
#[derive(Default)]
pub struct ConsoleRuns {
    inner: Mutex<(u64, HashMap<u64, AbortHandle>)>,
}

impl ConsoleRuns {
    /// Reserves an id for a run that is about to start.
    pub fn next_id(&self) -> u64 {
        let mut g = self.inner.lock().expect("console runs lock poisoned");
        g.0 += 1;
        g.0
    }

    pub fn insert(&self, id: u64, h: AbortHandle) {
        self.inner
            .lock()
            .expect("console runs lock poisoned")
            .1
            .insert(id, h);
    }

    /// Forgets a finished run.
    pub fn remove(&self, id: u64) {
        self.inner
            .lock()
            .expect("console runs lock poisoned")
            .1
            .remove(&id);
    }

    /// Aborts a run (dropping the gRPC stream cancels it on rs_core). Returns false if it already ended.
    pub fn stop(&self, id: u64) -> bool {
        match self
            .inner
            .lock()
            .expect("console runs lock poisoned")
            .1
            .remove(&id)
        {
            Some(h) => {
                h.abort();
                true
            }
            None => false,
        }
    }

    #[cfg(test)]
    fn len(&self) -> usize {
        self.inner
            .lock()
            .expect("console runs lock poisoned")
            .1
            .len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn input_is_bounded_and_single_line() {
        assert!(check_input("S1", "mode GUIDED").is_ok());
        assert!(check_input("", "help").is_ok());
        assert!(check_input("S1", "   ").is_err());
        assert!(check_input("S1", &"x".repeat(MAX_LINE + 1)).is_err());
        assert!(check_input("S1", "arm\nrtl").is_err());
        assert!(check_input("S1 D1", "arm").is_err());
        assert!(check_input(&"S".repeat(MAX_VEHICLE + 1), "arm").is_err());
    }

    #[test]
    fn outputs_map_to_kind_names() {
        let o = pb::ConsoleOutput {
            kind: pb::ConsoleKind::ConsoleMessage as i32,
            text: "HEARTBEAT {}".into(),
            ts_unix_ms: 7,
            error: None,
        };
        assert_eq!(
            ConsoleLine::from(o),
            ConsoleLine {
                kind: "MESSAGE",
                text: "HEARTBEAT {}".into(),
                ts_unix_ms: 7
            }
        );
        let unknown = pb::ConsoleOutput {
            kind: 99,
            text: String::new(),
            ts_unix_ms: 0,
            error: None,
        };
        assert_eq!(ConsoleLine::from(unknown).kind, "INFO");
    }

    #[tokio::test]
    async fn stop_aborts_a_run_once() {
        let runs = ConsoleRuns::default();
        let id = runs.next_id();
        let task =
            tokio::spawn(async { tokio::time::sleep(std::time::Duration::from_secs(60)).await });
        runs.insert(id, task.abort_handle());

        assert!(runs.stop(id));
        assert!(!runs.stop(id));
        assert!(task.await.unwrap_err().is_cancelled());
        assert_eq!(runs.len(), 0);
    }
}
