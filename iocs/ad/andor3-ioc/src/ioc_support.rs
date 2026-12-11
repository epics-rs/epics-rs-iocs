use std::sync::Arc;

use epics_rs::base::server::iocsh::registry::*;

use ad_core_rs::ioc::GenericDriverContext;
use ad_core_rs::plugin::channel::NDArrayOutput;

use ad_andor3::{Andor3Runtime, create_andor3, exit_ioc};

pub fn register(ioc: &mut epics_rs::ad_plugins::ioc::AdIoc) {
    epics_rs::base::runtime::env::set_default_path("ADANDOR3", env!("CARGO_MANIFEST_DIR"));

    let runtimes: Arc<std::sync::Mutex<Vec<Andor3Runtime>>> =
        Arc::new(std::sync::Mutex::new(Vec::new()));

    let mgr = ioc.mgr().clone();
    let rt = runtimes.clone();
    let int = |name| ArgDesc {
        name,
        arg_type: ArgType::Int,
    };
    ioc.register_startup_command(CommandDef::new(
        "andor3Config",
        vec![
            ArgDesc {
                name: "portName",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "cameraSerial",
                arg_type: ArgType::String,
            },
            int("maxBuffers"),
            int("maxMemory"),
            int("priority"),
            int("stackSize"),
            int("maxFrames"),
        ],
        "andor3Config portName cameraSerial [maxBuffers] [maxMemory] [priority] [stackSize] [maxFrames]",
        move |args: &[ArgValue], ctx: &CommandContext| {
            // The IOC boots only with its camera; after iocInit, at the
            // prompt or in a script, a failure leaves it and its other ports
            // alone.
            let booting = !ctx.db().ioc_is_running();
            let (port_name, runtime) = match configure(args, ctx) {
                Ok(configured) => configured,
                Err(e) if booting => {
                    match e {
                        Failure::Unsaid(e) => ctx.eprintln(&format!("andor3Config: {e}; exiting")),
                        Failure::Said => ctx.eprintln("andor3Config: exiting"),
                    }
                    exit_ioc(1);
                }
                Err(Failure::Unsaid(e)) => return Err(format!("andor3Config: {e}")),
                Err(Failure::Said) => return Ok(CommandOutcome::Failed),
            };
            mgr.set_driver(Arc::new(GenericDriverContext::new(
                runtime.pool().clone(),
                runtime.array_output().clone(),
                &port_name,
                mgr.wiring(),
            )));
            rt.lock().unwrap().push(runtime);
            Ok(CommandOutcome::Continue)
        },
    ));

    ioc.keep_alive(runtimes);
}

enum Failure {
    /// Printed where it happened, as asyn prints a port name taken.
    Said,
    Unsaid(String),
}

impl From<String> for Failure {
    fn from(e: String) -> Self {
        Failure::Unsaid(e)
    }
}

/// The port andor3Config names, created with its camera and published.
fn configure(args: &[ArgValue], ctx: &CommandContext) -> Result<(String, Andor3Runtime), Failure> {
    // An empty argument, which iocsh passes as "", is reported as missing.
    let string = |i: usize, name: &str| match args.get(i) {
        Some(ArgValue::String(s)) if !s.is_empty() => {
            s.to_str().map(str::to_owned).map_err(|e| e.to_string())
        }
        _ => Err(format!("{name} required")),
    };
    let int = |i: usize| match args.get(i) {
        Some(ArgValue::Int(n)) => (*n).max(0) as usize,
        _ => 0,
    };
    let port_name = string(0, "portName")?;
    let camera_serial = string(1, "cameraSerial")?;
    // maxBuffers, priority and stackSize are accepted and unused: the
    // array pool is bounded by maxMemory alone, and the port is an
    // actor with no thread to size.
    let (max_memory, max_frames) = (int(3), int(6));

    let claim =
        epics_rs::asyn::manager::claim_port_driver(&port_name).map_err(|_| Failure::Said)?;
    let runtime = create_andor3(
        &claim,
        &camera_serial,
        max_memory,
        max_frames,
        NDArrayOutput::new(),
    )
    .map_err(|e| Failure::Unsaid(e.to_string()))?;
    claim
        .publish(
            runtime.port_handle().clone(),
            ctx.db().scan_control().interrupt_gate(),
        )
        .map_err(|e| Failure::Unsaid(e.to_string()))?;
    Ok((port_name, runtime))
}
