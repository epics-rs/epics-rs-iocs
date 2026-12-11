//! The image task (C `imageTask`), the service task (C `tempTask` and the
//! SDK feature callbacks) and the port's lifetime around them.
//!
//! Neither task touches a parameter: each hands what the SDK gave it to the
//! port actor, which owns the camera and the acquisition state.

use std::sync::Arc;
use std::time::{Duration, Instant};

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::PortClaim;
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::{PortRuntimeHandle, create_port_runtime};
use parking_lot::Mutex;

use ad_core_rs::ndarray_pool::DriverPool;
use ad_core_rs::params::ADBaseParams;
use ad_core_rs::plugin::channel::{ArrayPublisher, NDArrayOutput};
use ad_core_rs::runtime as rt;

use crate::driver::{Andor3, Andor3Params, Next};
use crate::sdk::Seam;

/// The longest AT_WaitBuffer: how late the image task sees a stop or the
/// IOC's exit. AT_Flush does not wake a waiting AT_WaitBuffer.
const WAIT_SLICE_MS: u32 = 100;

/// No thread is inside AT_WaitBuffer: the image task is waiting on the step
/// this is lent to, or it has been joined. AT_Flush, AT_QueueBuffer, buffer
/// allocation, acquisition start and stop, camera close and library release
/// take one, so none of them runs beside a waiting AT_WaitBuffer.
pub(crate) struct NotWaiting(());

#[cfg(test)]
impl NotWaiting {
    /// For a test that runs no image task.
    pub(crate) fn alone() -> NotWaiting {
        NotWaiting(())
    }
}

/// C tempTask's period.
const TEMPERATURE_PERIOD: Duration = Duration::from_secs(1);

struct ImageTask {
    port: PortHandle,
    wake: rt::CommandReceiver<()>,
    publisher: ArrayPublisher,
}

impl ImageTask {
    async fn step<F>(&self, f: F) -> Next
    where
        F: FnOnce(&mut Andor3, &NotWaiting) -> Next + Send + 'static,
    {
        // The port is gone: nothing more to do.
        self.port
            .with_driver(move |d| f(d, &NotWaiting(())))
            .await
            .unwrap_or(Next::Exit)
    }

    async fn run(mut self) {
        let mut next = self.step(Andor3::step).await;
        loop {
            next = match next {
                Next::Exit => return,
                Next::Idle => {
                    if self.wake.recv().await.is_none() {
                        return;
                    }
                    self.step(Andor3::step).await
                }
                Next::Wait { handle, run } => {
                    // Blocks this task's own thread, as C's imageTask does.
                    let waited = handle.wait_buffer(WAIT_SLICE_MS);
                    self.step(move |d, q| d.take_buffer(run, waited, q)).await
                }
                Next::Publish {
                    array,
                    handle,
                    run,
                    last,
                } => {
                    if let Some(array) = array {
                        self.publisher.publish(*array).await;
                    }
                    if last {
                        self.step(move |d, q| d.finish(run, q)).await
                    } else {
                        Next::Wait { handle, run }
                    }
                }
            };
        }
    }
}

struct ServiceTask {
    port: PortHandle,
    wake: rt::CommandReceiver<()>,
}

impl ServiceTask {
    async fn run(mut self) {
        let mut next_tick = Instant::now() + TEMPERATURE_PERIOD;
        loop {
            let left = next_tick.saturating_duration_since(Instant::now());
            let tick = match rt::timeout(left, self.wake.recv()).await {
                Ok(Some(())) => false,
                Ok(None) => return,
                Err(rt::Elapsed) => {
                    next_tick = Instant::now() + TEMPERATURE_PERIOD;
                    true
                }
            };
            let alive = self
                .port
                .with_driver(move |d: &mut Andor3| d.service(tick))
                .await
                .unwrap_or(false);
            if !alive {
                return;
            }
        }
    }
}

#[derive(Default)]
struct Tasks {
    image: Option<std::thread::JoinHandle<()>>,
    service: Option<std::thread::JoinHandle<()>>,
}

/// C `shutdown`: stop the acquisition, join both tasks, and only then close
/// the camera. C closes the handle while imageTask may sit in AT_WaitBuffer
/// on it, and never joins either thread.
fn shutdown(port: &PortHandle, tasks: &Mutex<Tasks>) {
    let mut tasks = tasks.lock();
    if tasks.image.is_none() && tasks.service.is_none() {
        return;
    }
    let _ = port.with_driver_blocking(Andor3::begin_shutdown);
    for task in [tasks.image.take(), tasks.service.take()]
        .into_iter()
        .flatten()
    {
        let _ = task.join();
    }
    let _ = port.with_driver_blocking(|d: &mut Andor3| d.close(&NotWaiting(())));
}

/// A running andor3 port with its tasks.
pub struct Andor3Runtime {
    pub runtime_handle: PortRuntimeHandle,
    pub ad_params: ADBaseParams,
    pub andor3_params: Andor3Params,
    pool: DriverPool,
    array_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    tasks: Arc<Mutex<Tasks>>,
}

impl Andor3Runtime {
    pub fn port_handle(&self) -> &PortHandle {
        self.runtime_handle.port_handle()
    }

    pub fn pool(&self) -> &DriverPool {
        &self.pool
    }

    pub fn array_output(&self) -> &Arc<parking_lot::Mutex<NDArrayOutput>> {
        &self.array_output
    }

    /// What the IOC's exit does; later calls do nothing.
    pub fn shutdown(&self) {
        shutdown(self.port_handle(), &self.tasks);
    }
}

impl Drop for Andor3Runtime {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// C `andor3Config`. `camera_serial` is a serial number, the index of a
/// camera that reports one, or `auto` (not in C) for the only camera that is
/// not a simulator, when every device is identified. `max_memory` of 0 is
/// unlimited; `max_frames` is the number of SDK frame buffers, 0 for C's
/// default of 10. Fails when the camera does not open; once open, its loss
/// ends the IOC.
pub fn create_andor3(
    claim: &PortClaim,
    camera_serial: &str,
    max_memory: usize,
    max_frames: usize,
    array_output: NDArrayOutput,
) -> AsynResult<Andor3Runtime> {
    create(
        claim,
        camera_serial,
        max_memory,
        max_frames,
        array_output,
        Seam::default(),
    )
}

fn create(
    claim: &PortClaim,
    camera_serial: &str,
    max_memory: usize,
    max_frames: usize,
    array_output: NDArrayOutput,
    seam: Seam,
) -> AsynResult<Andor3Runtime> {
    let port_name = claim.name().to_string();
    let (image_tx, image_rx) = rt::command_channel(1);
    let (feature_tx, feature_rx) = rt::command_channel(1);
    let driver = Andor3::new(
        &port_name,
        camera_serial,
        max_memory,
        max_frames,
        image_tx,
        feature_tx,
        seam,
    )?;
    let ad_params = driver.ad.params;
    let andor3_params = driver.params;
    let pool = driver.ad.pool.clone();

    // The camera opens on the port, unpublished, so no failure can leave it
    // open with no port to close it.
    let (runtime_handle, _actor) = create_port_runtime(claim, driver, RuntimeConfig::default())?;
    let port = runtime_handle.port_handle().clone();
    // No image task yet.
    let opened = port
        .with_driver_blocking(|d: &mut Andor3| d.open_camera(&NotWaiting(())))
        .map_err(|e| e.to_string())
        .and_then(|opened| opened);
    if let Err(message) = opened {
        runtime_handle.shutdown_and_wait();
        return Err(AsynError::Status {
            status: AsynStatus::Error,
            message,
        });
    }
    let array_output = Arc::new(parking_lot::Mutex::new(array_output));

    let image = ImageTask {
        port: port.clone(),
        wake: image_rx,
        publisher: ArrayPublisher::new(array_output.clone()),
    };
    let service = ServiceTask {
        port: port.clone(),
        wake: feature_rx,
    };
    let tasks = Arc::new(Mutex::new(Tasks {
        image: None,
        service: None,
    }));
    let mut starting = tasks.lock();

    // Armed after the port's own exit callback, so it runs first, while the
    // actor still serves; and before the tasks start, since they report the
    // camera's loss and the exit that follows must find this callback, which
    // waits for them to have started.
    let weak = port.downgrade();
    let exit_tasks = tasks.clone();
    epics_libcom_rs::runtime::exit::at_exit(format!("andor3 {port_name}"), move || {
        // Whatever started the process's exit, a loss met in this shutdown
        // must not start a second one.
        let _ = crate::exit::claim();
        if let Some(port) = weak.upgrade() {
            shutdown(&port, &exit_tasks);
        }
    });

    // As C creates them (andor3.cpp:1513-1522).
    starting.image = Some(rt::run_thread_named(
        "Andor3ImageTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || image.run(),
    ));
    starting.service = Some(rt::run_thread_named(
        "Andor3TempTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || service.run(),
    ));
    drop(starting);

    Ok(Andor3Runtime {
        runtime_handle,
        ad_params,
        andor3_params,
        pool,
        array_output,
        tasks,
    })
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use ad_core_rs::plugin::channel::{NDArrayReceiver, ndarray_channel};
    use asyn_rs::interfaces::InterfaceType;
    use asyn_rs::interrupt::InterruptFilter;
    use asyn_rs::param::ParamValue;
    use asyn_rs::port::PortDriver;
    use asyn_rs::registry::claim_port;
    use asyn_rs::user::AsynUser;
    use epics_rs::base::runtime::interrupt_accept::InterruptGate;

    use super::*;
    use crate::sdk::{AtError, AtResult, Faults};
    use crate::support::{SIMCAM, wait_for, wait_within};
    use ad_core_rs::driver::ADStatus;
    use std::sync::atomic::Ordering;

    const ERROR: i32 = ADStatus::Error as i32;
    const ACQUIRE: i32 = ADStatus::Acquire as i32;

    /// A simulated camera behind `faults`, and the arrays it publishes.
    fn behind(port: &str, faults: &Arc<Faults>) -> (Andor3Runtime, NDArrayReceiver) {
        let (sender, arrays) = ndarray_channel(port, 64);
        let mut output = NDArrayOutput::new();
        output.add(sender);
        let claim = claim_port(port).unwrap();
        let rt = create(
            &claim,
            SIMCAM,
            0,
            4,
            output,
            Seam {
                faults: faults.clone(),
            },
        )
        .unwrap();
        claim
            .publish(rt.port_handle().clone(), &InterruptGate::opened())
            .unwrap();
        (rt, arrays)
    }

    fn camera_closed(rt: &Andor3Runtime) -> bool {
        rt.port_handle()
            .with_driver_blocking(|d: &mut Andor3| d.camera_closed())
            .unwrap()
    }

    fn status_message(rt: &Andor3Runtime) -> String {
        let reason = rt.ad_params.status_message;
        rt.port_handle()
            .with_driver_blocking(move |d: &mut Andor3| {
                String::from_utf8_lossy(d.ad.port_base.get_string_param(reason, 0).unwrap())
                    .into_owned()
            })
            .unwrap()
    }

    #[test]
    fn a_camera_missing_at_start_creates_no_port() {
        let claim = claim_port("SIM_MISSING").unwrap();
        crate::sdk::SDK_CALLS.lock().clear();
        let Err(AsynError::Status { message, .. }) = create(
            &claim,
            "SFT-9999",
            0,
            4,
            NDArrayOutput::new(),
            Seam::default(),
        ) else {
            panic!("a port without its camera");
        };
        assert_eq!(
            message,
            "camera connection failed (camera SFT-9999 not found)"
        );
        assert_eq!(crate::sdk::devices_left_open(), 0);
        assert!(crate::sdk::library_finalised());
    }

    #[test]
    fn a_failed_registration_names_the_camera_auto_opened() {
        let faults = Arc::new(Faults::default());
        *crate::sdk::REGISTER_REFUSED.lock() = Some(("ExposureTime", AtError(2)));
        crate::sdk::TAKEN_AS_REAL.lock().push("SFT-1001");
        let claim = claim_port("SIM_AUTO_REGISTER").unwrap();
        let seam = Seam {
            faults: faults.clone(),
        };
        let rt = create(&claim, "auto", 0, 4, NDArrayOutput::new(), seam).unwrap();
        let traced = faults.traced.lock().clone();
        assert!(
            traced.contains(
                &"andor3:andor3: failed to register all features for camera SFT-1001\n".to_string()
            ),
            "{traced:?}"
        );
        drop(rt);
    }

    #[test]
    fn a_camera_gone_at_its_registration_creates_no_port_and_starts_no_exit() {
        let faults = Arc::new(Faults::default());
        faults.present_registered.store(true, Ordering::Release);
        *faults.present.lock() = Some(Ok(false));
        let claim = claim_port("SIM_GONE_AT_OPEN").unwrap();
        crate::sdk::SDK_CALLS.lock().clear();
        let seam = Seam {
            faults: faults.clone(),
        };
        let Err(AsynError::Status { message, .. }) =
            create(&claim, SIMCAM, 0, 4, NDArrayOutput::new(), seam)
        else {
            panic!("a port without its camera");
        };
        assert_eq!(
            *faults.exit.lock(),
            None,
            "andor3Config's exit, not the driver's"
        );
        assert_eq!(Arc::strong_count(&faults), 1, "the port shut down");
        assert_eq!(message, "camera disconnected");
        assert_eq!(crate::sdk::devices_left_open(), 0);
        assert!(crate::sdk::library_finalised());
    }

    #[test]
    fn a_camera_present_callback_of_a_present_camera_changes_nothing() {
        let faults = Arc::new(Faults::default());
        faults.present_registered.store(true, Ordering::Release);
        *faults.present.lock() = Some(Ok(true));
        let (rt, _arrays) = behind("SIM_PRESENT", &faults);
        rt.port_handle()
            .with_driver_blocking(|d: &mut Andor3| {
                d.call_back("CameraPresent");
                d.drain_changes();
            })
            .unwrap();
        assert_eq!(*faults.exit.lock(), None);
        let open = rt
            .port_handle()
            .with_driver_blocking(|d: &mut Andor3| d.camera().is_some());
        assert!(open.unwrap(), "the camera stays open");
    }

    /// The simulator cannot be unplugged: CameraPresent is faked, and its
    /// callback made here.
    fn unplug(rt: &Andor3Runtime, faults: &Faults) {
        *faults.present.lock() = Some(Ok(false));
        rt.port_handle()
            .with_driver_blocking(|d: &mut Andor3| {
                d.call_back("CameraPresent");
                d.drain_changes();
            })
            .unwrap();
    }

    /// Checked once the camera is closed, after which nothing the image
    /// task does may change them.
    fn assert_lost(rt: &Andor3Runtime, faults: &Faults, message: &str) {
        wait_for("the camera to close", || camera_closed(rt));
        let (h, p) = (rt.port_handle(), rt.ad_params);
        assert_eq!(h.read_int32_blocking(p.acquire, 0).unwrap(), 0);
        assert_eq!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
        assert_eq!(status_message(rt), message);
        assert_exited(rt, faults);
    }

    /// The exit the loss started, released, ran the exit callbacks: both
    /// tasks joined, the library finalised.
    fn assert_exited(rt: &Andor3Runtime, faults: &Faults) {
        assert_eq!(*faults.exit.lock(), Some(1), "the IOC's exit status");
        faults.exit_released.store(true, Ordering::Release);
        wait_for("the exit callbacks", || {
            faults.exited.load(Ordering::Acquire)
        });
        let tasks = rt.tasks.lock();
        assert!(
            tasks.image.is_none() && tasks.service.is_none(),
            "both tasks joined"
        );
        assert!(crate::sdk::library_finalised());
    }

    #[test]
    fn a_camera_lost_during_a_run_stops_it_and_ends_the_ioc() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_LOST_RUN", &faults);
        // Devices opened and closed while searching, on a host with cameras.
        crate::sdk::SDK_CALLS.lock().clear();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_float64_blocking(p.acquire_time, 0, 0.02).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        unplug(&rt, &faults);
        assert_lost(&rt, &faults, "camera disconnected");
        let calls: Vec<&str> = crate::sdk::SDK_CALLS.lock().iter().map(|c| c.0).collect();
        let close = calls.iter().position(|&c| c == "AT_Close").unwrap();
        let start = calls[..close]
            .iter()
            .rposition(|&c| c == "AcquisitionStart");
        assert!(
            calls[start.unwrap()..close].contains(&"AcquisitionStop"),
            "the lost camera stopped before it closed: {calls:?}"
        );
    }

    /// The image task's last step ended a one-image run before the loss, so
    /// only the loss's wake brings it to close the camera.
    #[test]
    fn a_camera_lost_while_idle_is_closed_and_ends_the_ioc() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_LOST_IDLE", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_float64_blocking(p.acquire_time, 0, 0.01).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 0).unwrap();
        h.write_int32_blocking(p.num_images, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("the run to end", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        unplug(&rt, &faults);
        assert_lost(&rt, &faults, "camera disconnected");
    }

    #[test]
    fn camera_writes_after_a_loss_are_refused() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_LOST_WRITES", &faults);
        let h = rt.port_handle();
        let (p, a3) = (rt.ad_params, rt.andor3_params);
        unplug(&rt, &faults);
        let refused = |r: AsynResult<()>| match r {
            Err(AsynError::Status { message, .. }) => message,
            other => panic!("{other:?}"),
        };
        assert_eq!(
            refused(h.write_float64_blocking(p.acquire_time, 0, 0.5)),
            "camera lost"
        );
        assert_eq!(
            refused(h.write_int32_blocking(p.size_x, 0, 64)),
            "camera lost"
        );
        assert_eq!(
            refused(h.write_int32_blocking(a3.pixel_encoding, 0, 1)),
            "camera lost"
        );
        assert_eq!(
            refused(h.write_int32_blocking(a3.software_trigger, 0, 1)),
            "camera lost"
        );
        assert_eq!(
            refused(h.write_int32_blocking(p.read_status, 0, 1)),
            "camera lost"
        );
        wait_for("the camera to close", || camera_closed(&rt));
        assert_eq!(
            refused(h.write_int32_blocking(p.acquire, 0, 1)),
            "camera lost"
        );
        assert_eq!(h.read_int32_blocking(p.acquire, 0).unwrap(), 0);
    }

    #[test]
    fn a_run_with_no_buffer_queued_fails_its_start() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NO_QUEUE", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        *crate::sdk::QUEUE_REFUSED.lock() = Some(AtError(15));
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        crate::sdk::SDK_CALLS.lock().clear();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
        assert_eq!(
            status_message(&rt),
            "no frame buffer left queued (AT_QueueBuffer: AT_ERR_INVALIDSIZE (15))"
        );
        let calls = crate::sdk::SDK_CALLS.lock();
        assert!(
            !calls.iter().any(|&(c, _)| c == "AcquisitionStart"),
            "{calls:?}"
        );
    }

    #[test]
    fn a_run_whose_buffers_are_all_refused_again_fails() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NO_REQUEUE", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        // Continuous.
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        *crate::sdk::QUEUE_REFUSED.lock() = Some(AtError(15));
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
        assert_eq!(
            status_message(&rt),
            "no frame buffer left queued (AT_QueueBuffer: AT_ERR_INVALIDSIZE (15))"
        );
        assert_eq!(*faults.exit.lock(), None, "the IOC goes on");
    }

    /// The first run's flush leaves no buffer counted for the second.
    #[test]
    fn a_second_run_whose_buffers_are_all_refused_again_fails() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NO_REQUEUE_2", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        // Continuous.
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        wait_for("idle", || {
            h.read_int32_blocking(p.status, 0).unwrap() != ACQUIRE
        });
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let n = h.read_int32_blocking(p.base.array_counter, 0).unwrap();
        wait_for("frames again", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= n + 2
        });
        *crate::sdk::QUEUE_REFUSED.lock() = Some(AtError(15));
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(
            status_message(&rt),
            "no frame buffer left queued (AT_QueueBuffer: AT_ERR_INVALIDSIZE (15))"
        );
    }

    #[test]
    fn a_run_with_a_buffer_left_queued_goes_on() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_ONE_REFUSED", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        // Continuous.
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_QueueBuffer", AtError(15)));
        })
        .unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 8
        });
        assert_eq!(h.read_int32_blocking(p.acquire, 0).unwrap(), 1);
        assert_ne!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
    }

    #[test]
    fn a_start_refused_for_a_lost_connection_is_a_lost_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_START_LOST", &faults);
        let h = rt.port_handle();
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_QueueBuffer", AtError::CONNECTION));
        })
        .unwrap();
        crate::sdk::SDK_CALLS.lock().clear();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (AT_QueueBuffer: AT_ERR_CONNECTION (10))",
        );
        let calls = crate::sdk::SDK_CALLS.lock();
        assert!(
            !calls.iter().any(|&(c, _)| c == "AcquisitionStart"),
            "{calls:?}"
        );
    }

    #[test]
    fn the_port_makes_no_sdk_call_once_the_camera_is_lost() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NO_CALL_LOST", &faults);
        *faults.present.lock() = Some(Ok(false));
        let (made, refused) = rt
            .port_handle()
            .with_driver_blocking(|d: &mut Andor3| {
                d.call_back("CameraPresent");
                d.drain_changes();
                let mut made = false;
                let refused = d.sdk("AcquisitionStart", |_| {
                    made = true;
                    Ok(())
                });
                (made, refused)
            })
            .unwrap();
        assert!(!made);
        assert_eq!(refused, Err(AtError::NOTIMPLEMENTED));
        assert_lost(&rt, &faults, "camera disconnected");
    }

    #[test]
    fn a_command_refused_for_a_lost_connection_is_a_lost_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_COMMAND_LOST", &faults);
        let h = rt.port_handle();
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AcquisitionStart", AtError::CONNECTION));
        })
        .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (AcquisitionStart: AT_ERR_CONNECTION (10))",
        );
    }

    #[test]
    fn an_enum_read_refused_for_a_lost_connection_is_a_lost_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_ENUM_LOST", &faults);
        let encoding = rt.andor3_params.pixel_encoding;
        let choices = move |d: &mut Andor3| d.read_enum(&AsynUser::new(encoding)).unwrap().1.len();
        let h = rt.port_handle();
        assert!(h.with_driver_blocking(choices).unwrap() > 1);
        let lost = h
            .with_driver_blocking(move |d: &mut Andor3| {
                d.fail_next_call = Some(("PixelEncoding", AtError::CONNECTION));
                choices(d)
            })
            .unwrap();
        assert_eq!(lost, 0);
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (PixelEncoding: AT_ERR_CONNECTION (10))",
        );
    }

    fn assert_stop_refused_is_lost(port: &str, call: &'static str) {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind(port, &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        h.with_driver_blocking(move |d: &mut Andor3| {
            d.fail_next_call = Some((call, AtError::CONNECTION));
        })
        .unwrap();
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        let message = format!("camera disconnected ({call}: AT_ERR_CONNECTION (10))");
        assert_lost(&rt, &faults, &message);
    }

    #[test]
    fn a_stop_refused_for_a_lost_connection_is_a_lost_camera() {
        assert_stop_refused_is_lost("SIM_STOP_LOST", "AcquisitionStop");
    }

    #[test]
    fn a_flush_after_a_stop_refused_for_a_lost_connection_is_a_lost_camera() {
        assert_stop_refused_is_lost("SIM_FLUSH_LOST", "AT_Flush");
    }

    #[test]
    fn a_write_refused_for_a_lost_connection_is_a_lost_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_WRITE_LOST", &faults);
        let h = rt.port_handle();
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("ExposureTime", AtError::CONNECTION));
        })
        .unwrap();
        assert!(
            h.write_float64_blocking(rt.ad_params.acquire_time, 0, 0.5)
                .is_err()
        );
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (ExposureTime: AT_ERR_CONNECTION (10))",
        );
    }

    #[test]
    fn a_read_failed_for_a_lost_connection_is_a_lost_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_READ_LOST", &faults);
        let h = rt.port_handle();
        *faults.acquiring.lock() = Some(Err(AtError::CONNECTION));
        assert!(
            h.write_int32_blocking(rt.ad_params.read_status, 0, 1)
                .is_err()
        );
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (CameraAcquiring: AT_ERR_CONNECTION (10))",
        );
    }

    /// The driver dropped by its actor during a run, `end` doing it, while
    /// the image task waits on the camera: no SDK call from the drop.
    fn assert_dropped_mid_run_releases_nothing(port: &str, end: impl FnOnce(&Andor3Runtime)) {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind(port, &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        crate::sdk::SDK_CALLS.lock().clear();
        let freed = crate::sdk::FREED.load(Ordering::Acquire);
        end(&rt);
        wait_for("the driver to drop", || {
            h.with_driver_blocking(|_: &mut Andor3| ()).is_err()
        });
        wait_for("the image task to end", || {
            rt.tasks
                .lock()
                .image
                .as_ref()
                .is_some_and(|t| t.is_finished())
        });
        assert_eq!(*crate::sdk::SDK_CALLS.lock(), []);
        assert_eq!(crate::sdk::FREED.load(Ordering::Acquire), freed);
        assert!(crate::sdk::library_held());
    }

    #[test]
    fn a_panic_on_the_actor_during_a_run_leaves_the_camera_alone() {
        assert_dropped_mid_run_releases_nothing("SIM_PANIC_RUN", |rt| {
            rt.port_handle()
                .with_driver_blocking(|d: &mut Andor3| {
                    d.panic_in_service = true;
                    d.call_back("ExposureTime");
                })
                .unwrap();
        });
    }

    #[test]
    fn a_port_shut_down_during_a_run_leaves_the_camera_alone() {
        assert_dropped_mid_run_releases_nothing("SIM_SHUTDOWN_RUN", |rt| {
            rt.runtime_handle.shutdown_and_wait();
        });
    }

    #[test]
    fn a_shutdown_during_a_run_stops_and_closes_the_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_SHUTDOWN_CLOSES", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        crate::sdk::SDK_CALLS.lock().clear();
        rt.shutdown();
        let calls = crate::sdk::SDK_CALLS.lock();
        assert_eq!(
            calls.first(),
            Some(&("AcquisitionStop", Ok(()))),
            "{calls:?}"
        );
        assert_eq!(
            calls[calls.len() - 2..],
            [("AT_Close", Ok(())), ("AT_FinaliseLibrary", Ok(()))],
            "{calls:?}"
        );
        drop(calls);
        assert!(crate::sdk::library_finalised());
    }

    #[test]
    fn a_loss_in_the_process_exit_starts_no_second_exit() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_LOST_IN_EXIT", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        // Read by the stop the shutdown makes.
        *faults.acquiring.lock() = Some(Err(AtError::CONNECTION));
        let filter = InterruptFilter {
            reason: Some(p.status),
            iface: Some(InterfaceType::Int32),
            ..Default::default()
        };
        let mut posts = h
            .interrupts()
            .subscribe_async_filtered(filter, 64, 4096)
            .unwrap();
        crate::sdk::SDK_CALLS.lock().clear();
        epics_libcom_rs::runtime::exit::call_at_exits();
        let seen: Vec<i32> = std::iter::from_fn(|| posts.try_recv().ok())
            .filter_map(|v| match v.value {
                ParamValue::Int32(s) => Some(s),
                _ => None,
            })
            .collect();
        assert!(seen.contains(&ERROR), "the loss posted: {seen:?}");
        assert_eq!(*faults.exit.lock(), None, "no second exit");
        assert!(crate::sdk::SDK_CALLS.lock().contains(&("AT_Close", Ok(()))));
        assert!(crate::sdk::library_finalised());
    }

    #[test]
    fn a_refused_aoi_leaves_the_parameters_showing_the_cameras() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_AOI_REFUSED", &faults);
        let h = rt.port_handle();
        let (p, a3) = (rt.ad_params, rt.andor3_params);
        let width = h.read_int32_blocking(p.size_x, 0).unwrap();
        assert!(h.write_int32_blocking(p.size_x, 0, 100_000).is_err());
        assert_eq!(h.read_int32_blocking(p.size_x, 0).unwrap(), width);
        assert!(h.write_int32_blocking(a3.binning, 0, 99).is_err());
        assert_eq!(h.read_int32_blocking(a3.binning, 0).unwrap(), 0);
    }

    #[test]
    fn camera_writes_after_the_shutdown_are_refused() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_SHUT_WRITES", &faults);
        rt.shutdown();
        assert_closed_to_writes(&rt);
    }

    #[test]
    fn camera_writes_once_the_shutdown_began_are_refused() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_SHUTTING_WRITES", &faults);
        rt.port_handle()
            .with_driver_blocking(Andor3::begin_shutdown)
            .unwrap();
        assert_closed_to_writes(&rt);
    }

    fn assert_closed_to_writes(rt: &Andor3Runtime) {
        let h = rt.port_handle();
        let p = rt.ad_params;
        for (what, written) in [
            ("Acquire 1", h.write_int32_blocking(p.acquire, 0, 1)),
            (
                "AcquireTime",
                h.write_float64_blocking(p.acquire_time, 0, 0.5),
            ),
        ] {
            let Err(AsynError::Status { message, .. }) = written else {
                panic!("{what} accepted");
            };
            assert_eq!(message, "camera closed", "{what}");
        }
        assert_eq!(h.read_int32_blocking(p.acquire, 0).unwrap(), 0);
    }

    #[test]
    fn a_wait_buffer_connection_error_is_a_lost_camera() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_LOST_WAIT", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_WaitBuffer", AtError::CONNECTION))
        })
        .unwrap();
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (AT_WaitBuffer: AT_ERR_CONNECTION (10))",
        );
    }

    /// A run whose next AT_WaitBuffer fails with AT_ERR_COMM while
    /// CameraPresent reads `present`; returns once Acquire has dropped.
    fn comm_error(port: &str, present: AtResult<bool>) -> (Andor3Runtime, Arc<Faults>) {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind(port, &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        *faults.present.lock() = Some(present);
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_WaitBuffer", AtError::COMM))
        })
        .unwrap();
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        (rt, faults)
    }

    fn assert_failed_and_running(rt: &Andor3Runtime, faults: &Faults) {
        let p = rt.ad_params;
        assert_eq!(
            rt.port_handle().read_int32_blocking(p.status, 0).unwrap(),
            ERROR
        );
        assert_eq!(status_message(rt), "AT_WaitBuffer failed: AT_ERR_COMM (17)");
        assert_eq!(*faults.exit.lock(), None, "the IOC goes on");
        assert!(!camera_closed(rt));
    }

    #[test]
    fn a_comm_error_with_the_camera_present_fails_the_run_and_the_ioc_goes_on() {
        let (rt, faults) = comm_error("SIM_COMM_PRESENT", Ok(true));
        assert_failed_and_running(&rt, &faults);
    }

    #[test]
    fn a_comm_error_on_a_camera_without_camera_present_fails_the_run() {
        let (rt, faults) = comm_error("SIM_COMM_NOFEATURE", Err(AtError::NOTIMPLEMENTED));
        assert_failed_and_running(&rt, &faults);
    }

    #[test]
    fn a_comm_error_whose_presence_read_fails_otherwise_fails_the_run() {
        let (rt, faults) = comm_error("SIM_COMM_UNKNOWN", Err(AtError::COMM));
        assert_failed_and_running(&rt, &faults);
    }

    #[test]
    fn a_comm_error_with_the_camera_absent_ends_the_ioc() {
        let (rt, faults) = comm_error("SIM_COMM_ABSENT", Ok(false));
        assert_lost(
            &rt,
            &faults,
            "camera disconnected after AT_WaitBuffer: AT_ERR_COMM (17)",
        );
    }

    #[test]
    fn a_comm_error_whose_presence_read_fails_to_connect_ends_the_ioc() {
        let (rt, faults) = comm_error("SIM_COMM_UNREAD", Err(AtError::CONNECTION));
        assert_lost(
            &rt,
            &faults,
            "camera disconnected (CameraPresent: AT_ERR_CONNECTION (10)) after AT_WaitBuffer: \
             AT_ERR_COMM (17)",
        );
    }

    #[test]
    fn the_end_of_a_fixed_run_counts_images_not_sdk_frames() {
        let faults = Arc::new(Faults::default());
        *faults.accumulate_count.lock() = Some(2);
        let (rt, _arrays) = behind("SIM_ACCUM", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 0).unwrap();
        // FrameCount becomes NumImages × AccumulateCount = 8 while NumImages
        // stays 4.
        h.write_int32_blocking(p.num_images, 0, 4).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("Acquire to return to 0", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.num_images_counter, 0).unwrap(), 4);
        assert_eq!(h.read_int32_blocking(p.num_images, 0).unwrap(), 4);
        assert_eq!(frame_count(&rt), 8);
    }

    #[test]
    fn frame_count_takes_the_cameras_accumulate_count_not_num_exposures() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NO_ACCUM", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_float64_blocking(p.acquire_time, 0, 0.01).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 0).unwrap();
        // The simulator has no AccumulateCount to take it.
        let _ = h.write_int32_blocking(p.num_exposures, 0, 1_000_000);
        h.write_int32_blocking(p.num_images, 0, 3).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("Acquire to return to 0", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.num_images_counter, 0).unwrap(), 3);
        assert_eq!(frame_count(&rt), 3);
    }

    fn camera_acquiring(rt: &Andor3Runtime) -> bool {
        rt.port_handle()
            .with_driver_blocking(|d: &mut Andor3| d.camera().unwrap().get_bool("CameraAcquiring"))
            .unwrap()
            .unwrap()
    }

    #[test]
    fn a_stop_and_the_shutdown_do_not_wait_out_a_long_exposure() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_LONG", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_float64_blocking(p.acquire_time, 0, 10.0).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("the camera to start", || camera_acquiring(&rt));
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        wait_within("the camera to stop", Duration::from_secs(1), || {
            !camera_acquiring(&rt)
        });
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("the camera to start again", || camera_acquiring(&rt));
        let t = Instant::now();
        rt.shutdown();
        assert!(
            t.elapsed() < Duration::from_secs(2),
            "shutdown took {:?}",
            t.elapsed()
        );
        assert_eq!(h.read_int32_blocking(p.base.array_counter, 0).unwrap(), 0);
    }

    fn frame_count(rt: &Andor3Runtime) -> i64 {
        rt.port_handle()
            .with_driver_blocking(|d: &mut Andor3| d.camera().unwrap().get_int("FrameCount"))
            .unwrap()
            .unwrap()
    }

    /// A Fixed run of more images than the simulator's FrameCount of 20, set
    /// up with the camera in Continuous mode, where the SDK refuses
    /// FrameCount.
    fn run_25_fixed_after_continuous(rt: &Andor3Runtime) {
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_float64_blocking(p.acquire_time, 0, 0.001).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 0).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("Acquire to return to 0", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.num_images_counter, 0).unwrap(), 25);
        assert_eq!(frame_count(rt), 25);
    }

    #[test]
    fn num_images_written_in_continuous_mode_is_the_length_of_a_later_fixed_run() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NUM_CONT", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.num_images, 0, 25).unwrap();
        run_25_fixed_after_continuous(&rt);
    }

    /// The camera's FrameCount is set at the start, so a NumImages written
    /// during the run is the next run's.
    #[test]
    fn num_images_written_during_a_fixed_run_is_the_next_runs_length() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NUM_MID", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_float64_blocking(p.acquire_time, 0, 0.1).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 0).unwrap();
        h.write_int32_blocking(p.num_images, 0, 5).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("a frame", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 1
        });
        h.write_int32_blocking(p.num_images, 0, 30).unwrap();
        assert_eq!(
            h.read_int32_blocking(p.acquire, 0).unwrap(),
            1,
            "written during the run"
        );
        wait_for("Acquire to return to 0", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.num_images_counter, 0).unwrap(), 5);
        assert_eq!(frame_count(&rt), 5);

        h.write_float64_blocking(p.acquire_time, 0, 0.01).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("the next run to end", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(h.read_int32_blocking(p.num_images_counter, 0).unwrap(), 30);
        assert_eq!(frame_count(&rt), 30);
    }

    /// A camera reads CameraAcquiring true while it runs and false once
    /// stopped; DetectorState goes from Acquire straight to Error.
    #[test]
    fn a_failed_acquisition_posts_error_and_no_idle_before_it() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_FAIL_POSTS", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        *faults.acquiring.lock() = Some(Ok(true));
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        assert_eq!(h.read_int32_blocking(p.status, 0).unwrap(), ACQUIRE);
        let filter = InterruptFilter {
            reason: Some(p.status),
            iface: Some(InterfaceType::Int32),
            ..Default::default()
        };
        let mut posts = h
            .interrupts()
            .subscribe_async_filtered(filter, 64, 4096)
            .unwrap();
        *faults.acquiring.lock() = Some(Ok(false));
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_WaitBuffer", AtError(100)))
        })
        .unwrap();
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        let seen: Vec<i32> = std::iter::from_fn(|| posts.try_recv().ok())
            .filter_map(|v| match v.value {
                ParamValue::Int32(s) => Some(s),
                _ => None,
            })
            .collect();
        assert_eq!(seen, [ERROR], "DetectorState posts");
        assert_eq!(*faults.exit.lock(), None, "the IOC goes on");
    }

    fn report(rt: &Andor3Runtime, level: i32) -> String {
        rt.port_handle()
            .with_driver_blocking(move |d: &mut Andor3| {
                let mut out = String::new();
                d.report(&mut out, level);
                out
            })
            .unwrap()
    }

    #[test]
    fn the_report_of_a_lost_camera_says_so_in_place_of_its_features() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_REPORT_LOST", &faults);
        assert!(report(&rt, 1).contains("  ExposureTime: "));
        unplug(&rt, &faults);
        wait_for("the camera to close", || camera_closed(&rt));
        let out = report(&rt, 1);
        assert!(out.contains("\n  camera lost\n"), "{out}");
        assert!(!out.contains("ExposureTime"), "{out}");
        assert_lost(&rt, &faults, "camera disconnected");
    }

    #[test]
    fn the_report_of_a_closed_camera_says_so_in_place_of_its_features() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_REPORT_CLOSED", &faults);
        rt.shutdown();
        let out = report(&rt, 1);
        assert!(out.contains("\n  camera closed\n"), "{out}");
        assert!(!out.contains("ExposureTime"), "{out}");
    }

    #[test]
    fn report_at_level_0_is_the_sdk_version_alone() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_REPORT", &faults);
        let (out, version) = rt
            .port_handle()
            .with_driver_blocking(|d: &mut Andor3| {
                let mut out = String::new();
                d.report(&mut out, 0);
                let version =
                    d.ad.port_base
                        .get_string_param(d.params.software_version, 0);
                (out, String::from_utf8_lossy(version.unwrap()).into_owned())
            })
            .unwrap();
        assert_eq!(out, format!("Andor driver, SDK version={version}\n"));
    }

    #[test]
    fn a_clamp_notice_leaves_the_reason_for_an_error() {
        let faults = Arc::new(Faults::default());
        let (rt, _arrays) = behind("SIM_NOTICE", &faults);
        let h = rt.port_handle();
        let p = rt.ad_params;
        let clamp = "andor3:setFeature setting ExposureTime to max value ";
        h.write_float64_blocking(p.acquire_time, 0, 1e9).unwrap();
        assert!(
            status_message(&rt).starts_with(clamp),
            "{}",
            status_message(&rt)
        );

        h.write_float64_blocking(p.acquire_time, 0, 0.01).unwrap();
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });
        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_WaitBuffer", AtError(100)))
        })
        .unwrap();
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        let reason = "AT_WaitBuffer failed: AT_ERR_HARDWARE_OVERFLOW (100)";
        assert_eq!(status_message(&rt), reason);
        h.write_float64_blocking(p.acquire_time, 0, 1e9).unwrap();
        assert_eq!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
        assert_eq!(status_message(&rt), reason);
    }

    /// The simulator cannot overflow: the image task's next wait is given
    /// the SDK's error instead.
    #[test]
    fn a_wait_buffer_error_stops_the_acquisition_with_an_error() {
        let claim = claim_port("SIM_OVERFLOW").unwrap();
        let rt = create_andor3(&claim, SIMCAM, 0, 4, NDArrayOutput::new()).unwrap();
        claim
            .publish(rt.port_handle().clone(), &InterruptGate::opened())
            .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, 1).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("frames", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 2
        });

        h.with_driver_blocking(|d: &mut Andor3| {
            d.fail_next_call = Some(("AT_WaitBuffer", AtError(100)))
        })
        .unwrap();
        wait_for("Acquire to drop", || {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        let acquiring = h
            .with_driver_blocking(|d: &mut Andor3| d.camera().unwrap().get_bool("CameraAcquiring"))
            .unwrap();
        assert_eq!(acquiring, Ok(false));
        assert_eq!(h.read_int32_blocking(p.acquire, 0).unwrap(), 0);
        assert_eq!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
        let message = h
            .with_driver_blocking(move |d: &mut Andor3| {
                String::from_utf8_lossy(
                    d.ad.port_base
                        .get_string_param(p.status_message, 0)
                        .unwrap(),
                )
                .into_owned()
            })
            .unwrap();
        assert!(
            message.contains("AT_ERR_HARDWARE_OVERFLOW (100)"),
            "{message}"
        );
        // A camera calls CameraAcquiring back once stopped; the simulator
        // does not, so the callback is made here.
        let status = h
            .with_driver_blocking(move |d: &mut Andor3| {
                d.call_back("CameraAcquiring");
                d.drain_changes();
                d.ad.port_base.get_int32_param(p.status, 0).unwrap()
            })
            .unwrap();
        assert_eq!(status, ERROR, "Status after the CameraAcquiring callback");
        let stopped = h.read_int32_blocking(p.base.array_counter, 0).unwrap();
        std::thread::sleep(Duration::from_millis(300));
        assert_eq!(
            h.read_int32_blocking(p.base.array_counter, 0).unwrap(),
            stopped
        );

        // The next Acquire starts afresh.
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        assert_ne!(h.read_int32_blocking(p.status, 0).unwrap(), ERROR);
        wait_for("frames after the error", || {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= stopped + 2
        });
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
    }
}
