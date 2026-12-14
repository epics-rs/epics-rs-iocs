//! The two background threads: the acquisition task (C `BISTask`) and the
//! status task (C `statusTask`).
//!
//! Neither of them touches a parameter or a socket itself: both reach the
//! detector port through its actor. Each runs on a current-thread runtime of
//! its own; the status read blocks that thread on the BIS port as C's
//! `pasynOctetSyncIO->read` does.

use epics_libcom_rs::runtime::time::duration_from_secs;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::{Receiver, SyncSender, TryRecvError};
use std::time::{Duration, Instant, SystemTime};

use epics_rs::asyn::error::AsynResult;
use epics_rs::asyn::param::ParamValue;
use epics_rs::asyn::port_handle::PortHandle;
use epics_rs::asyn::request::ParamSetValue;
use epics_rs::asyn::sync_io::SyncIOHandle;
use epics_rs::asyn::trace::TraceMask;

use epics_rs::ad_core::driver::{ADStatus, ImageMode, ShutterMode};
use epics_rs::ad_core::ndarray::{NDDataType, NDDimension};
use epics_rs::ad_core::ndarray_pool::DriverPool;
use epics_rs::ad_core::params::ADBaseParams;
use epics_rs::ad_core::plugin::channel::ArrayPublisher;
use epics_rs::ad_core::runtime as rt;
use epics_rs::ad_core::timestamp::EpicsTimestamp;

use crate::driver::{BrukerDetector, SharedState, TaskCommand};
use crate::params::BrukerParams;
use crate::protocol;
use crate::sfrm;
use crate::types::*;

pub(crate) struct AcquisitionContext {
    pub handle: PortHandle,
    pub output: ArrayPublisher,
    pub pool: DriverPool,
    pub ad_params: ADBaseParams,
    pub params: BrukerParams,
    pub shared: Arc<SharedState>,
    pub commands: rt::CommandReceiver<TaskCommand>,
    /// BIS has finished processing a frame (C's `readoutEventId`).
    pub readout: Receiver<()>,
}

pub(crate) struct StatusContext {
    /// The `drvAsynIPPort` BIS broadcasts its status on.
    pub status: SyncIOHandle,
    pub handle: PortHandle,
    pub ad_params: ADBaseParams,
    pub params: BrukerParams,
    pub readout: SyncSender<()>,
}

pub(crate) fn start_acquisition_task(ctx: AcquisitionContext) -> std::thread::JoinHandle<()> {
    // As C creates it (BISDetector.cpp:781-785).
    rt::run_thread_named(
        "BISDetTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || acquisition_loop(ctx),
    )
}

pub(crate) fn start_status_task(ctx: StatusContext) -> std::thread::JoinHandle<()> {
    // As C creates it (BISDetector.cpp:793-797).
    rt::run_thread_named(
        "BISStatusTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || status_loop(ctx),
    )
}

/// Why an acquisition ended before it had taken every frame.
enum Abort {
    /// Acquire was set to 0.
    Stopped,
    /// BIS never finished, or the frame file cannot be read.
    Error(String),
}

/// What this exposure is, read once it has been started (C's `getIntegerParam`
/// block at the top of `BISTask`).
struct Exposure {
    frame_type: FrameType,
    acquire_time: f64,
    shutter_mode: Option<ShutterMode>,
    sfrm_timeout: f64,
    file_name: String,
    /// C's `startTime`: the frame's `timeStamp`.
    start_time: EpicsTimestamp,
}

async fn acquisition_loop(mut ctx: AcquisitionContext) {
    loop {
        set_params(
            &ctx,
            vec![
                ParamSetValue::new(
                    ctx.ad_params.status,
                    0,
                    ParamValue::Int32(ADStatus::Idle as i32),
                ),
                ParamSetValue::new(
                    ctx.ad_params.status_message,
                    0,
                    ParamValue::Octet("Waiting for acquire command".as_bytes().into()),
                ),
            ],
        )
        .await;

        let Some(TaskCommand::Start) = ctx.commands.recv().await else {
            return;
        };
        // The task is the sole clearer of the stop flag, the actor its sole
        // setter: a stop that arrived while idle cannot abort the next run.
        ctx.shared.stop_requested.store(false, Ordering::Release);

        acquire(&ctx).await;
    }
}

async fn acquire(ctx: &AcquisitionContext) {
    set_params(
        ctx,
        vec![ParamSetValue::new(
            ctx.ad_params.num_images_counter,
            0,
            ParamValue::Int32(0),
        )],
    )
    .await;

    let mut images_taken = 0;

    loop {
        let exposure = match expose(ctx).await {
            Ok(exposure) => exposure,
            Err(abort) => return finish(ctx, Some(abort)).await,
        };

        let array_counter = read_i32(ctx, ctx.ad_params.base.array_counter).await + 1;
        images_taken += 1;
        set_params(
            ctx,
            vec![
                ParamSetValue::new(
                    ctx.ad_params.base.array_counter,
                    0,
                    ParamValue::Int32(array_counter),
                ),
                ParamSetValue::new(
                    ctx.ad_params.num_images_counter,
                    0,
                    ParamValue::Int32(images_taken),
                ),
            ],
        )
        .await;

        let array_callbacks = ctx
            .handle
            .read_int32(ctx.ad_params.base.array_callbacks, 0)
            .await
            .unwrap_or(1)
            != 0;
        // A dark is BIS's business: it writes no frame file for the driver.
        if array_callbacks
            && exposure.frame_type != FrameType::Dark
            && let Err(abort) = publish_frame(ctx, &exposure, array_counter).await
        {
            return finish(ctx, Some(abort)).await;
        }

        // C read these once per frame, so a change during a Continuous
        // acquisition takes effect on the next frame.
        let image_mode = ImageMode::from_i32(read_i32(ctx, ctx.ad_params.image_mode).await);
        let num_images = read_i32(ctx, ctx.ad_params.num_images).await.max(1);
        let done = match image_mode {
            ImageMode::Single => true,
            ImageMode::Multiple => images_taken >= num_images,
            ImageMode::Continuous => false,
        };
        if done {
            return finish(ctx, None).await;
        }
        if ctx.shared.stop_requested.load(Ordering::Acquire) {
            return finish(ctx, Some(Abort::Stopped)).await;
        }
    }
}

/// Start the scan, count the exposure down, and wait for BIS to say it has
/// processed the frame.
async fn expose(ctx: &AcquisitionContext) -> Result<Exposure, Abort> {
    // A frame BIS finished before this exposure started is not this exposure's.
    while ctx.readout.try_recv() != Err(TryRecvError::Empty) {}

    // The actor names the file and sends the scan command: it owns both the
    // parameters the command is built from and the socket it goes out on.
    ctx.handle
        .write_int32(ctx.params.start_scan, 0, 1)
        .await
        .map_err(|e| Abort::Error(format!("BISDetector:BISTask: cannot start the scan: {e}")))?;

    set_params(
        ctx,
        vec![ParamSetValue::new(
            ctx.ad_params.status_message,
            0,
            ParamValue::Octet("Waiting for Acquisition".as_bytes().into()),
        )],
    )
    .await;

    let exposure = Exposure {
        frame_type: FrameType::from_i32(read_i32(ctx, ctx.ad_params.frame_type).await)
            .unwrap_or(FrameType::Normal),
        acquire_time: read_f64(ctx, ctx.ad_params.acquire_time).await,
        shutter_mode: ShutterMode::from_i32(read_i32(ctx, ctx.ad_params.shutter_mode).await),
        sfrm_timeout: read_f64(ctx, ctx.params.sfrm_timeout).await,
        file_name: read_string(ctx, ctx.ad_params.base.full_file_name).await,
        start_time: EpicsTimestamp::now(),
    };

    // BIS drives the shutter itself when it is wired to the detector; an EPICS
    // shutter is ours to open.
    let epics_shutter = exposure.shutter_mode == Some(ShutterMode::EpicsOnly);
    if epics_shutter {
        let _ = ctx.handle.write_int32(ctx.params.epics_shutter, 0, 1).await;
    }

    let start = Instant::now();
    let exposure_time = duration_from_secs(exposure.acquire_time.max(0.0));
    let mut stopped = false;
    while start.elapsed() < exposure_time {
        if ctx.shared.stop_requested.load(Ordering::Acquire) {
            stopped = true;
            break;
        }
        let remaining = (exposure_time - start.elapsed()).as_secs_f64();
        set_params(
            ctx,
            vec![ParamSetValue::new(
                ctx.ad_params.time_remaining,
                0,
                ParamValue::Float64(remaining),
            )],
        )
        .await;
        rt::sleep(BIS_POLL_DELAY).await;
    }

    if epics_shutter {
        let _ = ctx.handle.write_int32(ctx.params.epics_shutter, 0, 0).await;
    }
    set_params(
        ctx,
        vec![ParamSetValue::new(
            ctx.ad_params.time_remaining,
            0,
            ParamValue::Float64(0.0),
        )],
    )
    .await;

    // C could not tell a Stop from the exposure timer's expiry — both signalled
    // the same event — so a Stop went on to wait for the readout and read the
    // frame file as if the exposure had run its course. A Stop ends the
    // acquisition here. BIS is not told to abort: no abort command appears
    // anywhere in the driver it came from.
    if stopped {
        return Err(Abort::Stopped);
    }

    // Blocking this thread is safe: the acquisition task is the only thing on
    // its runtime, and it has nothing else to do until BIS answers.
    match ctx.readout.recv_timeout(READOUT_TIMEOUT) {
        Ok(()) => Ok(exposure),
        Err(_) => Err(Abort::Error(
            "BISDetector:BISTask: error waiting for readout to complete".into(),
        )),
    }
}

/// Wait for the frame file, read it and hand it to the plugins (C `readSFRM`
/// plus the `doCallbacksGenericPointer` that followed it).
async fn publish_frame(
    ctx: &AcquisitionContext,
    exposure: &Exposure,
    unique_id: i32,
) -> Result<(), Abort> {
    set_params(
        ctx,
        vec![ParamSetValue::new(
            ctx.ad_params.status_message,
            0,
            ParamValue::Octet(
                format!("Reading from File {}", exposure.file_name)
                    .into_bytes()
                    .into(),
            ),
        )],
    )
    .await;

    let deadline = duration_from_secs(exposure.acquire_time.max(0.0))
        + duration_from_secs(exposure.sfrm_timeout.max(0.0));
    let path = Path::new(&exposure.file_name);
    let written_after = SystemTime::now() - CLOCK_SKEW_ALLOWANCE;
    wait_for_file(ctx, path, written_after, deadline).await?;

    let bytes = std::fs::read(path).map_err(|e| {
        Abort::Error(format!(
            "BISDetector:readSFRM: error reading file {}: {e}",
            path.display()
        ))
    })?;
    let image =
        sfrm::decode(&bytes).map_err(|e| Abort::Error(format!("BISDetector:readSFRM: {e}")))?;

    // C sized the array from ADSizeX/ADSizeY — the geometry BIS reported on the
    // status socket — and then let readSFRM write NROWS*NCOLS pixels into it: a
    // frame file bigger than the reported geometry ran off the end of the
    // buffer. The array is the size of the frame that was actually read.
    // C dereferences a refused alloc unchecked (BISDetector.cpp:588); here the frame
    // is dropped after the pool's limit line. C allocates NDInt32 there, though
    // DataType says UInt32, and readSFRM stores the unsigned pixels in it.
    let Ok(mut array) = ctx.pool.alloc(
        vec![NDDimension::new(image.cols), NDDimension::new(image.rows)],
        NDDataType::Int32,
    ) else {
        return Ok(());
    };
    let mut frame = array.fill();
    let pixels = frame
        .data_mut()
        .as_mut_slice::<i32>()
        .expect("allocated as NDInt32");
    for (p, v) in pixels.iter_mut().zip(image.data) {
        *p = v as i32;
    }
    frame.set_unique_id(unique_id);
    frame.set_time_stamp(exposure.start_time.as_f64());
    frame.set_timestamp(
        ctx.handle
            .update_time_stamp()
            .await
            .unwrap_or_else(|_| SystemTime::now())
            .into(),
    );
    // C getAttributes (BISDetector.cpp:606) ignores its status.
    let _ = ctx
        .pool
        .owner()
        .get_attributes(frame.attributes_mut())
        .await;

    ctx.output.publish(array).await;
    Ok(())
}

/// Wait until the frame file is there and is this exposure's, not the last
/// one's (C's `stat` loop, which allowed the file server's clock to be up to
/// ten seconds behind ours).
async fn wait_for_file(
    ctx: &AcquisitionContext,
    path: &Path,
    written_after: SystemTime,
    deadline: Duration,
) -> Result<(), Abort> {
    let start = Instant::now();
    let mut stale = false;

    loop {
        match std::fs::metadata(path).and_then(|m| m.modified()) {
            Ok(modified) if modified >= written_after => return Ok(()),
            Ok(_) => stale = true,
            Err(_) => {}
        }
        if ctx.shared.stop_requested.load(Ordering::Acquire) {
            return Err(Abort::Stopped);
        }
        if start.elapsed() > deadline {
            let mut message = format!(
                "BISDetector::readSFRM timeout waiting for file to be created {}",
                path.display()
            );
            if stale {
                message.push_str(
                    "\n  file exists but is more than 10 seconds old, possible clock synchronization problem",
                );
            }
            return Err(Abort::Error(message));
        }
        rt::sleep(FILE_READ_DELAY).await;
    }
}

/// The one exit path of an acquisition: Acquire cleared, whatever went wrong
/// reported.
async fn finish(ctx: &AcquisitionContext, abort: Option<Abort>) {
    let mut updates = vec![
        ParamSetValue::new(ctx.ad_params.acquire, 0, ParamValue::Int32(0)),
        ParamSetValue::new(
            ctx.ad_params.status,
            0,
            ParamValue::Int32(match abort {
                Some(Abort::Error(_)) => ADStatus::Error as i32,
                _ => ADStatus::Idle as i32,
            }),
        ),
    ];
    match &abort {
        None => {}
        Some(Abort::Stopped) => updates.push(ParamSetValue::new(
            ctx.ad_params.status_message,
            0,
            ParamValue::Octet("Acquisition aborted".as_bytes().into()),
        )),
        Some(Abort::Error(message)) => {
            // C's line ends in a newline; ADStatusMessage below does not.
            ctx.handle.trace().output_device(
                ctx.handle.port_name(),
                Some(0),
                0,
                TraceMask::ERROR,
                &format!("{message}\n"),
            );
            updates.push(ParamSetValue::new(
                ctx.ad_params.status_message,
                0,
                ParamValue::Octet(message.clone().into_bytes().into()),
            ));
        }
    }
    set_params(ctx, updates).await;
}

/// Read what BIS broadcasts and publish it (C `statusTask`).
async fn status_loop(ctx: StatusContext) {
    loop {
        let message = match read_status_message(&ctx).await {
            Ok(message) => message,
            // A quiet detector is not an error: BIS speaks when it has
            // something to say.
            Err(_) => continue,
        };
        let Ok(mut held) = ctx.handle.hold_driver_blocking::<BrukerDetector>() else {
            continue;
        };
        let (ad, params) = (ctx.ad_params, ctx.params);
        let read_out = held
            .run(move |d| {
                let report = protocol::parse_status(&message);
                let base = &mut d.ad.port_base;
                let _ = base.set_string_param(params.status, 0, message);
                let acquiring = base.get_int32_param(ad.acquire, 0).unwrap_or(0) != 0;
                if let Some(temperature) = report.temperature {
                    let _ = base.set_float64_param(ad.temperature, 0, temperature);
                }
                if let Some(frame_size) = report.frame_size {
                    // The detector is square.
                    let _ = base.set_int32_param(ad.size_x, 0, frame_size);
                    let _ = base.set_int32_param(ad.size_y, 0, frame_size);
                }
                if let Some(open) = report.shutter_open {
                    let _ = base.set_int32_param(ad.shutter_status, 0, open);
                }
                let _ = base.call_param_callbacks(0);
                report.processing_done && acquiring
            })
            .unwrap_or(false);
        if read_out {
            // The acquisition task takes this when it is done exposing; if it
            // is not waiting yet, the slot holds it until it is.
            let _ = ctx.readout.try_send(());
        }
        // C sleeps with the lock held, so its records process before the
        // driver takes another request.
        std::thread::sleep(STATUS_POST_DELAY);
        drop(held);
    }
}

async fn read_status_message(ctx: &StatusContext) -> AsynResult<String> {
    // C `pasynOctetSyncIO->read` (BISDetector.cpp:404): this thread waits on
    // the port as statusTask does.
    let (bytes, status) = ctx
        .status
        .with_timeout(STATUS_READ_TIMEOUT)
        .read_octet(0, MAX_MESSAGE_SIZE)
        .into_parts();
    status?;
    Ok(crate::connection::reply_text(&bytes))
}

async fn read_i32(ctx: &AcquisitionContext, reason: usize) -> i32 {
    ctx.handle.read_int32(reason, 0).await.unwrap_or(0)
}

async fn read_f64(ctx: &AcquisitionContext, reason: usize) -> f64 {
    ctx.handle.read_float64(reason, 0).await.unwrap_or(0.0)
}

async fn read_string(ctx: &AcquisitionContext, reason: usize) -> String {
    ctx.handle
        .get_string_param(reason, 0, MAX_FILENAME_LEN)
        .await
        .map(|bytes| String::from_utf8_lossy(&bytes).into_owned())
        .unwrap_or_default()
}

async fn set_params(ctx: &AcquisitionContext, values: Vec<ParamSetValue>) {
    let _ = ctx.handle.set_params_and_notify(0, values).await;
}
