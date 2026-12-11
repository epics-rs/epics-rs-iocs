//! andor3Config exits the IOC when it fails during boot, and only then: after
//! iocInit, at the prompt or in a script, a failure leaves the IOC and its
//! ports up.
//! Runs on the SDK's camera simulators (SFT-1000, SFT-1001).

#![cfg(unix)]

use std::io::{Read, Write};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

/// The IOC on `script`, its CA and PVA servers on ports of this process's
/// own, so runs in parallel do not meet.
fn ioc(name: &str, script: &str) -> (Child, std::path::PathBuf) {
    let st = std::env::temp_dir().join(format!("andor3-{name}-{}.cmd", std::process::id()));
    std::fs::write(&st, script).unwrap();
    let base = 20000 + (std::process::id() % 2000) as u16 * 4;
    let child = Command::new(env!("CARGO_BIN_EXE_andor3-ioc"))
        .arg(&st)
        .env("EPICS_CA_SERVER_PORT", base.to_string())
        .env("EPICS_CA_REPEATER_PORT", (base + 1).to_string())
        .env("EPICS_PVAS_SERVER_PORT", (base + 2).to_string())
        .env("EPICS_PVA_SERVER_PORT", (base + 2).to_string())
        .env("EPICS_PVAS_BROADCAST_PORT", (base + 3).to_string())
        .env("EPICS_PVA_BROADCAST_PORT", (base + 3).to_string())
        .env("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("andor3-ioc");
    (child, st)
}

/// The IOC's exit status and what it wrote to stdout and stderr; killed
/// past 60 s.
fn finish(mut child: Child, st: std::path::PathBuf) -> (ExitStatus, String, String) {
    drop(child.stdin.take());
    let read = |mut from: Box<dyn Read + Send>| {
        std::thread::spawn(move || {
            let mut s = String::new();
            let _ = from.read_to_string(&mut s);
            s
        })
    };
    let stdout = read(Box::new(child.stdout.take().unwrap()));
    let reader = read(Box::new(child.stderr.take().unwrap()));
    let deadline = Instant::now() + Duration::from_secs(60);
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            panic!("the IOC still runs after 60 s: {}", reader.join().unwrap());
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let _ = std::fs::remove_file(st);
    (status, stdout.join().unwrap(), reader.join().unwrap())
}

#[test]
fn a_failed_andor3config_during_boot_exits_the_ioc() {
    let (child, st) = ioc(
        "boot",
        "andor3Config(\"A1\", \"SFT-9999\", 0, 0, 0, 0, 4)\niocInit()\n",
    );
    let (status, _, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(1), "{stderr}");
    assert!(
        stderr.contains("andor3Config: ")
            && stderr.contains("not found")
            && stderr.contains("; exiting"),
        "{stderr}"
    );
}

#[test]
fn an_empty_camera_serial_during_boot_is_refused_as_missing() {
    let (child, st) = ioc(
        "boot-empty",
        "andor3Config(\"A1\", \"\", 0, 0, 0, 0, 4)\niocInit()\n",
    );
    let (status, _, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(1), "{stderr}");
    assert!(
        stderr.contains("andor3Config: cameraSerial required; exiting"),
        "{stderr}"
    );
}

#[test]
fn an_empty_port_name_during_boot_is_refused_as_missing() {
    let (child, st) = ioc(
        "boot-empty-port",
        "andor3Config(\"\", \"SFT-1000\", 0, 0, 0, 0, 4)\niocInit()\n",
    );
    let (status, _, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(1), "{stderr}");
    assert!(
        stderr.contains("andor3Config: portName required; exiting"),
        "{stderr}"
    );
}

#[test]
fn empty_andor3config_arguments_after_iocinit_leave_the_ioc_running() {
    let (mut child, st) = ioc(
        "prompt-empty",
        "andor3Config(\"A1\", \"SFT-1000\", 0, 0, 0, 0, 4)\niocInit()\n",
    );
    let stdin = child.stdin.as_mut().unwrap();
    // The A2 that follows shows the empty portName left SFT-1001 free.
    for line in [
        "andor3Config(\"\", \"SFT-1001\", 0, 0, 0, 0, 4)",
        "andor3Config(\"A2\", \"\", 0, 0, 0, 0, 4)",
        "andor3Config(\"A2\", \"SFT-1001\", 0, 0, 0, 0, 4)",
        "asynReport 1 A2",
        "exit",
    ] {
        writeln!(stdin, "{line}").unwrap();
    }
    let (status, stdout, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(0), "{stderr}");
    let failed: Vec<&str> = stderr
        .lines()
        .filter(|l| l.contains("andor3Config: "))
        .collect();
    assert_eq!(failed.len(), 2, "{stderr}");
    assert!(failed[0].contains("portName required"), "{stderr}");
    assert!(failed[1].contains("cameraSerial required"), "{stderr}");
    assert!(!stderr.contains("exiting"), "{stderr}");
    assert!(
        stdout.contains("SerialNumber: type=String, value=SFT-1001"),
        "{stdout}"
    );
}

/// asyn's own line, the one print of a port name taken.
fn taken(name: &str, stdout: &str, stderr: &str) -> usize {
    let line = format!("Can't register port: {name}");
    stdout.matches(&line).count() + stderr.matches(&line).count()
}

#[test]
fn a_port_name_taken_during_boot_is_said_once_and_exits_the_ioc() {
    let (child, st) = ioc(
        "boot-taken",
        "andor3Config(\"A1\", \"SFT-1000\", 0, 0, 0, 0, 4)\n\
         andor3Config(\"A1\", \"SFT-1001\", 0, 0, 0, 0, 4)\n\
         iocInit()\n",
    );
    let (status, stdout, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(1), "{stderr}");
    assert_eq!(taken("A1", &stdout, &stderr), 1, "{stdout}{stderr}");
    assert!(stderr.contains("andor3Config: exiting"), "{stderr}");
}

#[test]
fn a_failed_andor3config_at_the_prompt_leaves_the_ioc_running() {
    let (mut child, st) = ioc(
        "prompt",
        "andor3Config(\"A1\", \"SFT-1000\", 0, 0, 0, 0, 4)\niocInit()\n",
    );
    let stdin = child.stdin.as_mut().unwrap();
    // A camera not found, then a port name taken: neither ends the IOC, and
    // neither leaves the name or a device held, as the A2 that follows shows.
    for line in [
        "andor3Config(\"A2\", \"SFT-9999\", 0, 0, 0, 0, 4)",
        "andor3Config(\"A1\", \"SFT-1001\", 0, 0, 0, 0, 4)",
        "andor3Config(\"A2\", \"SFT-1001\", 0, 0, 0, 0, 4)",
        "asynReport 1 A2",
        "exit",
    ] {
        writeln!(stdin, "{line}").unwrap();
    }
    let (status, stdout, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(0), "{stderr}");
    assert!(
        stdout.contains("SerialNumber: type=String, value=SFT-1001"),
        "{stdout}"
    );
    let failed: Vec<&str> = stderr
        .lines()
        .filter(|l| l.contains("andor3Config: "))
        .collect();
    assert_eq!(failed.len(), 1, "{stderr}");
    assert!(failed[0].contains("camera SFT-9999 not found"), "{stderr}");
    assert_eq!(taken("A1", &stdout, &stderr), 1, "{stdout}{stderr}");
    assert!(!stderr.contains("exiting"), "{stderr}");
}

#[test]
fn a_failed_andor3config_in_a_script_after_iocinit_leaves_the_ports_up() {
    let (mut child, st) = ioc(
        "script",
        "andor3Config(\"A1\", \"SFT-1000\", 0, 0, 0, 0, 4)\n\
         iocInit()\n\
         andor3Config(\"A1\", \"SFT-1001\", 0, 0, 0, 0, 4)\n\
         andor3Config(\"A2\", \"SFT-1001\", 0, 0, 0, 0, 4)\n",
    );
    let stdin = child.stdin.as_mut().unwrap();
    for line in ["asynReport 1 A1", "asynReport 1 A2", "exit"] {
        writeln!(stdin, "{line}").unwrap();
    }
    let (status, stdout, stderr) = finish(child, st);
    assert_eq!(status.code(), Some(0), "{stderr}");
    assert_eq!(taken("A1", &stdout, &stderr), 1, "{stdout}{stderr}");
    let serial = |s| format!("SerialNumber: type=String, value={s}");
    let a1 = stdout.find(&serial("SFT-1000"));
    let a2 = stdout.find(&serial("SFT-1001"));
    assert!(a1.is_some() && a2.is_some() && a1 < a2, "{stdout}");
}
