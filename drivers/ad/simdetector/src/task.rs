//! Port of `simDetector::simTask` (simDetector.cpp:729-883).

use std::sync::Arc;
use std::time::{Instant, SystemTime};

use epics_rs::asyn::port_handle::PortHandle;
use epics_rs::asyn::trace::TraceMask;

use epics_libcom_rs::runtime::sync::EpicsEvent;
use epics_rs::ad_core::driver::{ADDriver, ADStatus, ImageMode};
use epics_rs::ad_core::ndarray_pool::DriverPool;
use epics_rs::ad_core::plugin::channel::ArrayPublisher;
use epics_rs::ad_core::runtime as rt;

use crate::driver::SimDetector;
use crate::image::{Layout, SimConfig, SimEngine};
use crate::rng::Rng;
use crate::types::Signal;

/// `MIN_DELAY` (simDetector.cpp:30) — the exposure wait is never zero, so the
/// stop event always gets a chance to be seen.
const MIN_DELAY: f64 = 1e-5;

pub(crate) struct SimTaskContext {
    pub start_rx: rt::CommandReceiver<Signal>,
    pub stop: Arc<EpicsEvent>,
    pub handle: PortHandle,
    pub publisher: ArrayPublisher,
    pub pool: DriverPool,
}

pub(crate) fn start_sim_task(ctx: SimTaskContext) -> std::thread::JoinHandle<()> {
    // As C creates it (simDetector.cpp:1147-1151).
    rt::run_thread_named(
        "SimDetTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || sim_task(ctx),
    )
}

/// What simTask reads at the top of a frame (simDetector.cpp:761-768) and
/// `computeImage` reads before it computes (:524-536), under the lock C
/// holds from the top of the frame to the exposure wait.
struct FrameStart {
    image_mode: ImageMode,
    acquire_time: f64,
    acquire_period: f64,
    config: SimConfig,
    read_ok: bool,
    reset: bool,
}

/// The frame simTask reads out (simDetector.cpp:806-822).
struct Readout {
    image_counter: i32,
    num_images: i32,
    num_images_counter: i32,
    array_callbacks: bool,
    stamp: SystemTime,
}

/// simTask's stretches under the driver lock, on the driver's own params as
/// C's get/set calls are. C ignores every status here but `computeImage`'s.
impl SimDetector {
    /// simDetector.cpp:755-756; the first frame's callbacks post them.
    fn start_acquisition(&mut self) {
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        let _ = base.set_string_param(p.status_message, 0, "Acquiring data");
        let _ = base.set_int32_param(p.num_images_counter, 0, 0);
    }

    /// simDetector.cpp:761-774, then `computeImage` up to its compute
    /// (:524-597), whose geometry fixes the next callbacks post.
    fn begin_frame(&mut self) -> FrameStart {
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        let image_mode = ImageMode::from_i32(base.get_int32_param(p.image_mode, 0).unwrap_or(0));
        let acquire_time = base.get_float64_param(p.acquire_time, 0).unwrap_or(0.0);
        let acquire_period = base.get_float64_param(p.acquire_period, 0).unwrap_or(0.0);
        let _ = base.set_int32_param(p.status, 0, ADStatus::Acquire as i32);
        self.set_shutter(true);
        let _ = self.ad.port_base.call_param_callbacks(0);

        let base = &mut self.ad.port_base;
        let (mut config, read_ok) = self.sim.read_config(base, &p);
        // "Make sure parameters are consistent, fix them if they are not".
        let before = config.geometry;
        config.geometry.clamp();
        let g = config.geometry;
        for (changed, reason, value) in [
            (g.min_x != before.min_x, p.min_x, g.min_x),
            (g.min_y != before.min_y, p.min_y, g.min_y),
            (g.size_x != before.size_x, p.size_x, g.size_x),
            (g.size_y != before.size_y, p.size_y, g.size_y),
            (g.bin_x != before.bin_x, p.bin_x, g.bin_x),
            (g.bin_y != before.bin_y, p.bin_y, g.bin_y),
        ] {
            if changed {
                let _ = base.set_int32_param(reason, 0, value);
            }
        }
        // C clears it after the compute (:713), which it runs under the lock;
        // this compute runs unlocked, so a write during it must survive.
        let reset = base.get_int32_param(self.sim.reset_image, 0).unwrap_or(0) != 0;
        if reset {
            let _ = base.set_int32_param(self.sim.reset_image, 0, 0);
        }
        FrameStart {
            image_mode,
            acquire_time,
            acquire_period,
            config,
            read_ok,
            reset,
        }
    }

    /// `computeImage`'s sets after the new image (simDetector.cpp:709-717),
    /// posted by the next callbacks; false is its "error setting parameters".
    fn image_done(&mut self, array_size: i32, size_x: i32, size_y: i32) -> bool {
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        [
            (p.base.array_size, array_size),
            (p.base.array_size_x, size_x),
            (p.base.array_size_y, size_y),
        ]
        .into_iter()
        .fold(true, |ok, (reason, value)| {
            base.set_int32_param(reason, 0, value).is_ok() && ok
        })
    }

    /// Not C: a failed `computeImage` ends the acquisition
    /// (doc/upstream-c-defects.md #2). A reset the frame took stays owed,
    /// as C leaves SimResetImage set when `computeImage` fails.
    fn compute_failed(&mut self, reset: bool) {
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        if reset {
            let _ = base.set_int32_param(self.sim.reset_image, 0, 1);
        }
        let _ = base.set_int32_param(p.status, 0, ADStatus::Error as i32);
        let _ = base.set_string_param(p.status_message, 0, "Image computation failed");
        let _ = base.call_param_callbacks(0);
        self.set_shutter(false);
        let _ = self.ad.port_base.set_int32_param(p.acquire, 0, 0);
        let _ = self.ad.port_base.call_param_callbacks(0);
    }

    /// The `ADStatus` a stop landing mid-wait leaves (simDetector.cpp:792-800
    /// and 871-879).
    fn stopped(&mut self, image_mode: ImageMode) {
        let status = if image_mode == ImageMode::Continuous {
            ADStatus::Idle
        } else {
            ADStatus::Aborted
        };
        let p = self.ad.params;
        let _ = self
            .ad
            .port_base
            .set_int32_param(p.status, 0, status as i32);
        let _ = self.ad.port_base.call_param_callbacks(0);
    }

    /// After the exposure wait (simDetector.cpp:791-825); `None` when a stop
    /// ended it, `writeInt32` having already stored ADAcquire=0.
    fn read_out(&mut self, stopped: bool, image_mode: ImageMode) -> Option<Readout> {
        if stopped {
            self.stopped(image_mode);
        }
        self.set_shutter(false);
        if stopped {
            return None;
        }
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        let _ = base.set_int32_param(p.status, 0, ADStatus::Readout as i32);
        let _ = base.call_param_callbacks(0);
        let image_counter = base.get_int32_param(p.base.array_counter, 0).unwrap_or(0) + 1;
        let num_images = base.get_int32_param(p.num_images, 0).unwrap_or(0);
        let num_images_counter = base.get_int32_param(p.num_images_counter, 0).unwrap_or(0) + 1;
        let array_callbacks = base.get_int32_param(p.base.array_callbacks, 0).unwrap_or(0) != 0;
        let _ = base.set_int32_param(p.base.array_counter, 0, image_counter);
        let _ = base.set_int32_param(p.num_images_counter, 0, num_images_counter);
        // `updateTimeStamps` only stamps the NDArray; C's simDetector never
        // writes the NDTimeStamp / NDEpicsTSSec parameters.
        let stamp = base.update_time_stamp();
        Some(Readout {
            image_counter,
            num_images,
            num_images_counter,
            array_callbacks,
            stamp,
        })
    }

    /// The end of a read-out frame (simDetector.cpp:838-867): the period
    /// wait still owed, if any.
    fn end_frame(&mut self, done: bool, start_time: Instant, acquire_period: f64) -> Option<f64> {
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        if done {
            let _ = base.set_string_param(p.status_message, 0, "Waiting for acquisition");
            let _ = base.set_int32_param(p.status, 0, ADStatus::Idle as i32);
            let _ = base.call_param_callbacks(0);
            let _ = base.set_int32_param(p.acquire, 0, 0);
        }
        let _ = base.call_param_callbacks(0);
        if done {
            return None;
        }
        let delay = acquire_period - start_time.elapsed().as_secs_f64();
        if delay < 0.0 {
            return None;
        }
        let _ = base.set_int32_param(p.status, 0, ADStatus::Waiting as i32);
        let _ = base.call_param_callbacks(0);
        Some(delay)
    }
}

impl SimTaskContext {
    /// C `lock()` … `unlock()` around `f`, which runs on the driver on this
    /// thread. `None` once the port is gone.
    fn locked<R: Send + 'static>(
        &self,
        f: impl FnOnce(&mut SimDetector) -> R + Send + 'static,
    ) -> Option<R> {
        self.handle.with_driver_blocking::<SimDetector, R>(f).ok()
    }

    fn trace_error(&self, message: &str) {
        self.handle.trace().output_device(
            self.handle.port_name(),
            Some(0),
            0,
            TraceMask::ERROR,
            message,
        );
    }

    /// `simDetector::computeImage` from its compute on (simDetector.cpp:599-717).
    /// The error is the text of `computeImage`'s own asynPrint.
    fn compute_image(
        &self,
        engine: &mut SimEngine,
        frame: &FrameStart,
    ) -> Result<epics_rs::ad_core::ndarray_pool::PublishedArray, &'static str> {
        let image = engine.compute_image(&frame.config, &self.pool, frame.reset)?;
        let layout = Layout::for_color_mode(frame.config.color_mode);
        let elements: usize = image.dims.iter().map(|d| d.size).product();
        let total_bytes = elements * frame.config.data_type.element_size();
        let array_size = i32::try_from(total_bytes).unwrap_or(i32::MAX);
        let size_x = image.dims[layout.x_dim].size as i32;
        let size_y = image.dims[layout.y_dim].size as i32;
        match self.locked(move |det| det.image_done(array_size, size_x, size_y)) {
            Some(true) => Ok(image),
            _ => Err("error setting parameters"),
        }
    }
}

async fn sim_task(mut ctx: SimTaskContext) {
    let mut engine = SimEngine::new(Rng::from_entropy());
    let mut acquire = false;

    loop {
        if !acquire {
            // Wait for the start event. `None` = the driver has been dropped.
            if ctx.start_rx.recv().await.is_none() {
                return;
            }
            acquire = true;
            if ctx.locked(SimDetector::start_acquisition).is_none() {
                return;
            }
        }

        let start_time = Instant::now();
        let Some(frame) = ctx.locked(SimDetector::begin_frame) else {
            return;
        };
        if !frame.read_ok {
            ctx.trace_error("simDetector:computeImage: error getting parameters\n");
        }

        // It stays in pArrays[0] through the exposure wait.
        let image = match ctx.compute_image(&mut engine, &frame) {
            Ok(image) => image,
            Err(e) => {
                // FIXED (doc/upstream-c-defects.md #2): upstream does
                // `status = computeImage(); if (status) continue;` with ADAcquire
                // still set, so a persistently failing computeImage spins the
                // task hot, recomputing with no delay. Instead report the failure
                // via ADStatusError and end the acquisition, so the task returns
                // to waiting for the next start event rather than busy-looping.
                ctx.trace_error(&format!("simDetector:computeImage: {e}\n"));
                acquire = false;
                let reset = frame.reset;
                if ctx.locked(move |det| det.compute_failed(reset)).is_none() {
                    return;
                }
                continue;
            }
        };

        // Simulate being busy during the exposure.
        let mut delay = frame.acquire_time - start_time.elapsed().as_secs_f64();
        if delay <= 0.0 {
            delay = MIN_DELAY;
        }
        let stopped = ctx.stop.wait_timeout(delay);
        let image_mode = frame.image_mode;
        let Some(readout) = ctx.locked(move |det| det.read_out(stopped, image_mode)) else {
            return;
        };
        let Some(readout) = readout else {
            acquire = false;
            continue;
        };

        // C getAttributes (simDetector.cpp:828) ignores its status.
        let attributes = ctx.pool.owner().evaluate_attributes().await.ok().flatten();
        let (image_counter, stamp) = (readout.image_counter, readout.stamp.into());
        // simTask stamps pArrays[0] in place (simDetector.cpp:824-828).
        let Ok(image) = ctx.pool.owner().refill(0, image, |image| {
            image.set_unique_id(image_counter);
            image.update_time_stamps(stamp);
            if let Some(attributes) = &attributes {
                image.attributes_mut().copy_from(attributes);
            }
        }) else {
            continue;
        };

        if readout.array_callbacks {
            ctx.publisher.publish(image).await;
        }

        // See if acquisition is done.
        let done = image_mode == ImageMode::Single
            || (image_mode == ImageMode::Multiple
                && readout.num_images_counter >= readout.num_images);
        if done {
            acquire = false;
        }
        let acquire_period = frame.acquire_period;
        let Some(period_wait) =
            ctx.locked(move |det| det.end_frame(done, start_time, acquire_period))
        else {
            return;
        };

        // Sleep for the acquire period minus the elapsed time.
        if let Some(delay) = period_wait
            && ctx.stop.wait_timeout(delay)
        {
            acquire = false;
            if ctx.locked(move |det| det.stopped(image_mode)).is_none() {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_rs::ad_core::ndarray::NDDataType;
    use epics_rs::asyn::port::PortDriver;
    use epics_rs::asyn::user::AsynUser;

    fn detector() -> SimDetector {
        let (start_tx, _) = rt::command_channel::<Signal>(1);
        let stop = Arc::new(EpicsEvent::new());
        SimDetector::new("SIM_RESET", 64, 48, NDDataType::UInt8, 0, start_tx, stop).unwrap()
    }

    fn write_gain(det: &mut SimDetector) {
        let mut user = AsynUser::new(det.ad.params.gain);
        det.write_float64(&mut user, 2.0).unwrap();
    }

    #[test]
    fn a_write_during_the_compute_resets_the_next_frame() {
        let mut det = detector();
        assert!(det.begin_frame().reset);
        write_gain(&mut det);
        assert!(det.image_done(1, 1, 1));
        assert!(det.begin_frame().reset);
    }

    #[test]
    fn a_frame_takes_a_reset_once() {
        let mut det = detector();
        assert!(det.begin_frame().reset);
        assert!(det.image_done(1, 1, 1));
        assert!(!det.begin_frame().reset);
    }

    #[test]
    fn a_failed_compute_leaves_its_reset_to_the_next_frame() {
        let mut det = detector();
        let frame = det.begin_frame();
        assert!(frame.reset);
        det.compute_failed(frame.reset);
        assert!(det.begin_frame().reset);
    }
}
