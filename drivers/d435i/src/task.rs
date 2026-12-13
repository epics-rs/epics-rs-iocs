use std::ffi::CString;
use std::sync::Arc;
use std::time::Duration;

use epics_libcom_rs::cfmt::CFloat;
use epics_rs::asyn::port_handle::PortHandle;

use epics_rs::ad_core::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
use epics_rs::ad_core::color::NDColorMode;
use epics_rs::ad_core::driver::{ADStatus, ImageMode};
use epics_rs::ad_core::ndarray::{NDDataType, NDDimension};
use epics_rs::ad_core::ndarray_pool::{DriverArray, DriverPool};
use epics_rs::ad_core::params::ADBaseParams;
use epics_rs::ad_core::plugin::channel::{ArrayPublisher, NDArrayOutput};
use epics_rs::ad_core::runtime as rt;

use realsense_rust::config::Config;
use realsense_rust::context::Context;
use realsense_rust::frame::{AccelFrame, ColorFrame, CompositeFrame, DepthFrame, GyroFrame};
use realsense_rust::kind::{Rs2CameraInfo, Rs2Format, Rs2Option, Rs2StreamKind};
use realsense_rust::pipeline::InactivePipeline;
use realsense_rust::processing_blocks::align::Align;
use realsense_rust::processing_blocks::decimation::Decimation;
use realsense_rust::processing_blocks::hole_filling::HoleFillingFilter;
use realsense_rust::processing_blocks::options::{
    DecimationOptions, HoleFillingOptions, SpatialFilterOptions, TemporalFilterOptions,
};
use realsense_rust::processing_blocks::pointcloud::PointCloud;
use realsense_rust::processing_blocks::spatial_filter::SpatialFilter;
use realsense_rust::processing_blocks::temporal_filter::TemporalFilter;

use epics_rs::asyn::param::ParamValue;
use epics_rs::asyn::request::ParamSetValue;

use crate::params::{D435iConfigSnapshot, D435iParams};
use crate::trace::{self, TraceMask};
use crate::types::CameraCapabilities;
use crate::types::{AcqCommand, DirtyFlags};

const MAX_CONSECUTIVE_ERRORS: u32 = 50;
const MAX_CONNECT_RETRIES: u32 = 10;

/// Helper: update a single string param via the notify path.
async fn write_string(handle: &PortHandle, reason: usize, addr: i32, value: String) {
    let _ = handle
        .set_params_and_notify(
            addr,
            vec![ParamSetValue::new(
                reason,
                addr,
                ParamValue::Octet(value.into_bytes().into()),
            )],
        )
        .await;
}

/// Bundled state for the acquisition task thread.
pub(crate) struct AcquisitionContext {
    pub acq_rx: rt::CommandReceiver<AcqCommand>,
    // Color port
    pub color_handle: PortHandle,
    pub color_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    pub color_pool: DriverPool,
    // Depth port
    pub depth_handle: PortHandle,
    pub depth_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    pub depth_pool: DriverPool,
    // Pointcloud output
    /// Point clouds are the colour port's arrays.
    pub pc_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    // Shared
    pub dirty: Arc<parking_lot::Mutex<DirtyFlags>>,
    pub color_ad: ADBaseParams,
    pub depth_ad: ADBaseParams,
    pub rs_params: D435iParams,
    /// Device serial number (set at create time, not read from params).
    pub serial: String,
    /// What the camera supports, queried once at create time.
    pub caps: crate::types::CameraCapabilities,
}

impl AcquisitionContext {
    /// Lines of the acquisition task, printed on the colour (main) port.
    fn trace(&self, mask: TraceMask, msg: &str) {
        trace::print(self.color_handle.port_name(), mask, msg);
    }

    /// ADAcquireBusy follows the ADAcquire store, WaitForPlugins included, on
    /// the colour port's own queued count (asynNDArrayDriver.cpp:636-663).
    async fn end_acquisition(&self) {
        let _ = self
            .color_handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(
                        self.color_ad.status,
                        0,
                        ParamValue::Int32(ADStatus::Idle as i32),
                    ),
                    ParamSetValue::new(self.color_ad.acquire, 0, ParamValue::Int32(0)),
                    ParamSetValue::new(self.rs_params.rs_connected, 0, ParamValue::Int32(0)),
                ],
            )
            .await;
    }
}

/// Start the acquisition task thread via the `rt` facade.
pub(crate) fn start_acquisition_task(ctx: AcquisitionContext) -> std::thread::JoinHandle<()> {
    rt::run_thread_named(
        "D435iTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || acquisition_loop_async(ctx),
    )
}

/// Open a fresh context and start a pipeline for `config`.
fn start_pipeline(
    port: &str,
    config: &D435iConfigSnapshot,
    caps: &CameraCapabilities,
) -> anyhow::Result<realsense_rust::pipeline::ActivePipeline> {
    let rs_ctx = Context::new()?;
    let rs_pipeline = InactivePipeline::try_from(&rs_ctx)?;
    let rs_config = build_config(port, config, caps)?;
    rs_pipeline.start(Some(rs_config))
}

fn build_config(
    port: &str,
    config: &D435iConfigSnapshot,
    caps: &CameraCapabilities,
) -> anyhow::Result<Config> {
    let mut cfg = Config::new();
    let w = config.res_x as usize;
    let h = config.res_y as usize;
    let fps = config.frame_rate as usize;

    cfg.enable_stream(Rs2StreamKind::Color, None, w, h, Rs2Format::Rgb8, fps)?;
    cfg.enable_stream(Rs2StreamKind::Depth, None, w, h, Rs2Format::Z16, fps)?;
    // enable_stream for a kind the camera does not have is accepted here and
    // then makes the WHOLE config unresolvable: pipeline.start fails and not
    // one frame arrives, colour and depth included.
    if caps.has_imu {
        cfg.enable_stream(Rs2StreamKind::Accel, None, 0, 0, Rs2Format::MotionXyz32F, 0)?;
        cfg.enable_stream(Rs2StreamKind::Gyro, None, 0, 0, Rs2Format::MotionXyz32F, 0)?;
    } else {
        trace::print(
            port,
            TraceMask::FLOW,
            "D435i: no IMU on this camera; streaming colour and depth only\n",
        );
    }

    if !config.serial.is_empty() {
        let serial_cstr = CString::new(config.serial.as_str())
            .map_err(|e| anyhow::anyhow!("invalid serial string: {e}"))?;
        cfg.enable_device_from_serial(&serial_cstr)?;
    }

    Ok(cfg)
}

/// Apply one sensor option, saying so when the camera will not take it.
///
/// Options are not uniform across the D400 family, and a discarded error here
/// is indistinguishable from a setting that took effect -- the readback record
/// echoes the requested value either way.
fn set_sensor_option(
    port: &str,
    sensor: &mut realsense_rust::sensor::Sensor,
    option: Rs2Option,
    value: f32,
) {
    if !sensor.supports_option(option) {
        trace::print(
            port,
            TraceMask::WARNING,
            &format!("D435i: this camera has no {option:?} option; ignoring\n"),
        );
        return;
    }
    if let Err(e) = sensor.set_option(option, value) {
        trace::print(
            port,
            TraceMask::WARNING,
            &format!(
                "D435i: camera refused {option:?}={}: {e}\n",
                CFloat(f64::from(value)).g()
            ),
        );
    }
}

fn apply_sensor_options(
    port: &str,
    composite: &CompositeFrame,
    config: &D435iConfigSnapshot,
    caps: &CameraCapabilities,
) {
    use realsense_rust::frame::FrameEx;

    // Color sensor options (exposure, gain, auto-exposure)
    let color_frames: Vec<ColorFrame> = composite.frames_of_type();
    if let Some(color_frame) = color_frames.first()
        && let Ok(mut sensor) = FrameEx::sensor(color_frame)
    {
        if config.auto_exposure {
            set_sensor_option(port, &mut sensor, Rs2Option::EnableAutoExposure, 1.0);
        } else {
            set_sensor_option(port, &mut sensor, Rs2Option::EnableAutoExposure, 0.0);
            set_sensor_option(
                port,
                &mut sensor,
                Rs2Option::Exposure,
                config.exposure as f32,
            );
            set_sensor_option(port, &mut sensor, Rs2Option::Gain, config.gain as f32);
        }
    }

    // Depth sensor options (emitter, laser power)
    if !caps.has_emitter {
        return;
    }
    let depth_frames: Vec<DepthFrame> = composite.frames_of_type();
    if let Some(depth_frame) = depth_frames.first()
        && let Ok(mut sensor) = FrameEx::sensor(depth_frame)
    {
        set_sensor_option(
            port,
            &mut sensor,
            Rs2Option::EmitterEnabled,
            if config.emitter_enabled { 1.0 } else { 0.0 },
        );
        if config.emitter_enabled {
            set_sensor_option(
                port,
                &mut sensor,
                Rs2Option::LaserPower,
                config.laser_power as f32,
            );
        }
    }
}

/// Publish one stream's pinhole intrinsics and distortion.
///
/// `reasons` is (fx, fy, ppx, ppy, model, coeff1..coeff5) so the colour and
/// depth sets go through the same code with different parameter indices.
#[allow(clippy::too_many_arguments)]
async fn publish_intrinsics(
    handle: &PortHandle,
    intr: &realsense_rust::base::Rs2Intrinsics,
    fx: usize,
    fy: usize,
    ppx: usize,
    ppy: usize,
    model: usize,
    coeffs: [usize; 5],
) {
    let _ = handle
        .set_params_and_notify(
            0,
            vec![
                ParamSetValue::new(fx, 0, ParamValue::Float64(intr.fx() as f64)),
                ParamSetValue::new(fy, 0, ParamValue::Float64(intr.fy() as f64)),
                ParamSetValue::new(ppx, 0, ParamValue::Float64(intr.ppx() as f64)),
                ParamSetValue::new(ppy, 0, ParamValue::Float64(intr.ppy() as f64)),
            ],
        )
        .await;

    let distortion = intr.distortion();

    // Just the model, not the whole `Rs2Distortion`: its Debug spells out the
    // coefficient array too, which overruns a stringin's 40 characters and
    // truncates mid-name ("Rs2Distortion { model: BrownConradyInve"). The
    // variant name alone -- "BrownConradyInverse" -- fits and is what the SDK
    // docs use. The enum index would have made a client carry librealsense's
    // table.
    write_string(handle, model, 0, format!("{:?}", distortion.model)).await;

    // coeffs[] is a fixed five-element array in the C struct, kept in that
    // order: a client reading them back into rs2_intrinsics must not have to
    // reorder them.
    let _ = handle
        .set_params_and_notify(
            0,
            coeffs
                .iter()
                .zip(distortion.coeffs.iter())
                .map(|(&reason, &c)| ParamSetValue::new(reason, 0, ParamValue::Float64(c as f64)))
                .collect(),
        )
        .await;
}

/// Read the intrinsics of the profiles actually in use and publish both sets.
///
/// Taken from the frames rather than from the device, so these describe the
/// running configuration: intrinsics belong to a stream profile, and a
/// 1280x720 profile does not share a 640x480 profile's principal point. The
/// acquisition loop calls this on the first frame after every (re)start, and
/// an RSStreamMode change restarts the pipeline, so the values track the mode.
async fn update_intrinsics(ctx: &AcquisitionContext, composite: &CompositeFrame) {
    use realsense_rust::frame::FrameEx;

    let p = &ctx.rs_params;

    let color_frames: Vec<ColorFrame> = composite.frames_of_type();
    if let Some(frame) = color_frames.first()
        && let Ok(intr) = FrameEx::stream_profile(frame).intrinsics()
    {
        publish_intrinsics(
            &ctx.color_handle,
            &intr,
            p.rs_fx,
            p.rs_fy,
            p.rs_ppx,
            p.rs_ppy,
            p.rs_dist_model,
            [
                p.rs_dist_coeff1,
                p.rs_dist_coeff2,
                p.rs_dist_coeff3,
                p.rs_dist_coeff4,
                p.rs_dist_coeff5,
            ],
        )
        .await;
    }

    // Depth intrinsics also land on the Color port: `D435iDepthDriver` carries
    // only an `ADDriverBase` and has no parameter set to hang them on.
    let depth_frames: Vec<DepthFrame> = composite.frames_of_type();
    if let Some(frame) = depth_frames.first()
        && let Ok(intr) = FrameEx::stream_profile(frame).intrinsics()
    {
        publish_intrinsics(
            &ctx.color_handle,
            &intr,
            p.rs_depth_fx,
            p.rs_depth_fy,
            p.rs_depth_ppx,
            p.rs_depth_ppy,
            p.rs_depth_dist_model,
            [
                p.rs_depth_dist_coeff1,
                p.rs_depth_dist_coeff2,
                p.rs_depth_dist_coeff3,
                p.rs_depth_dist_coeff4,
                p.rs_depth_dist_coeff5,
            ],
        )
        .await;
    }
}

async fn update_device_info(ctx: &AcquisitionContext, composite: &CompositeFrame) {
    use realsense_rust::frame::FrameEx;

    let color_frames: Vec<ColorFrame> = composite.frames_of_type();
    if let Some(color_frame) = color_frames.first()
        && let Ok(sensor) = FrameEx::sensor(color_frame)
        && let Ok(device) = sensor.device()
    {
        if let Some(serial) = device.info(Rs2CameraInfo::SerialNumber) {
            let s = serial.to_string_lossy().into_owned();
            write_string(
                &ctx.color_handle,
                ctx.color_ad.base.serial_number,
                0,
                s.clone(),
            )
            .await;
            write_string(&ctx.color_handle, ctx.rs_params.rs_serial, 0, s).await;
        }
        if let Some(fw) = device.info(Rs2CameraInfo::FirmwareVersion) {
            write_string(
                &ctx.color_handle,
                ctx.color_ad.base.firmware_version,
                0,
                fw.to_string_lossy().into_owned(),
            )
            .await;
        }
        if let Some(name) = device.info(Rs2CameraInfo::Name) {
            write_string(
                &ctx.color_handle,
                ctx.color_ad.base.model,
                0,
                name.to_string_lossy().into_owned(),
            )
            .await;
        }
    }
}

/// Copy frame data into `out`, `row_bytes` per row, stripping any row stride
/// padding.
fn copy_frame_data(frame_ptr: *const u8, stride: usize, row_bytes: usize, out: &mut [u8]) {
    if stride == row_bytes {
        // No padding — fast path
        out.copy_from_slice(unsafe { std::slice::from_raw_parts(frame_ptr, out.len()) });
    } else {
        // Strip per-row padding
        for (row, dst) in out.chunks_exact_mut(row_bytes).enumerate() {
            let offset = row * stride;
            dst.copy_from_slice(unsafe {
                std::slice::from_raw_parts(frame_ptr.add(offset), row_bytes)
            });
        }
    }
}

/// Publish an NDArray through a port handle, updating counters and metadata.
async fn publish_array(
    handle: &PortHandle,
    output: &Arc<parking_lot::Mutex<NDArrayOutput>>,
    base_params: &epics_rs::ad_core::params::ndarray_driver::NDArrayDriverParams,
    pool: &DriverPool,
    mut array: DriverArray,
    color_mode: NDColorMode,
) {
    // Tag the array itself, not just the parameter. `NDArray::info()` resolves
    // the layout from the `ColorMode` attribute and defaults to Mono when it is
    // absent -- matching C ADCore, where `int colorMode = NDColorModeMono` is
    // overwritten only from the attribute and never inferred from the dims.
    // Publishing RGB1 frames without it made every downstream plugin read them
    // as Mono: NDColorConvert saw source == target and passed the frame through
    // unconverted, so `image1:ArraySize0_RBV` stayed 3 (the RGB component count)
    // where a viewer expects the image width.
    array.fill().attributes_mut().add(NDAttribute::new_static(
        "ColorMode",
        "Color mode",
        NDAttrSource::Driver,
        NDAttrValue::Int32(color_mode as i32),
    ));

    let ts = array.timestamp;
    let n_dims = array.dims.len();
    let (size_x, size_y, size_z) = match n_dims {
        2 => (array.dims[0].size as i32, array.dims[1].size as i32, 0),
        3 => (
            array.dims[1].size as i32,
            array.dims[2].size as i32,
            array.dims[0].size as i32,
        ),
        _ => (0, 0, 0),
    };
    let data_type = array.data().data_type();
    // ArraySize_RBV is total bytes (C ADCore NDPluginBase convention):
    //   size = prod(dims) * bytes_per_element
    let num_elements: i64 = array.dims.iter().map(|d| d.size as i64).product();
    let array_size: i32 = num_elements
        .saturating_mul(data_type.element_size() as i64)
        .min(i32::MAX as i64) as i32;

    let _ = handle
        .set_params_and_notify(
            0,
            vec![
                ParamSetValue::new(
                    base_params.array_counter,
                    0,
                    ParamValue::Int32(array.unique_id),
                ),
                ParamSetValue::new(
                    base_params.timestamp_rbv,
                    0,
                    ParamValue::Float64(ts.as_f64()),
                ),
                ParamSetValue::new(
                    base_params.epics_ts_sec,
                    0,
                    ParamValue::Int32(ts.sec as i32),
                ),
                ParamSetValue::new(
                    base_params.epics_ts_nsec,
                    0,
                    ParamValue::Int32(ts.nsec as i32),
                ),
                ParamSetValue::new(base_params.array_size_x, 0, ParamValue::Int32(size_x)),
                ParamSetValue::new(base_params.array_size_y, 0, ParamValue::Int32(size_y)),
                ParamSetValue::new(base_params.array_size_z, 0, ParamValue::Int32(size_z)),
                ParamSetValue::new(base_params.array_size, 0, ParamValue::Int32(array_size)),
                ParamSetValue::new(
                    base_params.n_dimensions,
                    0,
                    ParamValue::Int32(n_dims as i32),
                ),
                ParamSetValue::new(
                    base_params.color_mode,
                    0,
                    ParamValue::Int32(color_mode as i32),
                ),
                ParamSetValue::new(
                    base_params.data_type,
                    0,
                    ParamValue::Int32(data_type as u8 as i32),
                ),
            ],
        )
        .await;
    // The C areaDetector drivers' getAttributes before the callbacks, after
    // the counter store above so an ARRAY_COUNTER attribute reads this frame.
    let _ = pool
        .owner()
        .get_attributes(array.fill().attributes_mut())
        .await;

    // ArrayPublisher is the API for exactly this: it snapshots the sender
    // list under the lock, releases it, then fans out. Holding a parking_lot
    // guard across the await would block the whole executor thread the moment
    // a downstream queue applies back-pressure.
    ArrayPublisher::new(output.clone()).publish(array).await;
}

async fn process_color_frame(
    composite: &CompositeFrame,
    ctx: &AcquisitionContext,
    array_counter: i32,
) {
    let color_frames: Vec<ColorFrame> = composite.frames_of_type();
    if let Some(frame) = color_frames.first() {
        let w = frame.width();
        let h = frame.height();
        let stride = frame.stride();
        let row_bytes = w * 3; // RGB8: 3 bytes per pixel

        let ptr = unsafe { frame.get_data() as *const std::os::raw::c_void as *const u8 };

        // RGB1 layout: [3, width, height]
        let dims = vec![
            NDDimension::new(3),
            NDDimension::new(w),
            NDDimension::new(h),
        ];

        let ts = epics_rs::ad_core::timestamp::EpicsTimestamp::now();
        // No C driver to follow: a refused frame is dropped after the pool's
        // limit line.
        let Ok(mut array) = ctx.color_pool.alloc(dims, NDDataType::UInt8) else {
            return;
        };
        let mut out = array.fill();
        copy_frame_data(ptr, stride, row_bytes, out.data_mut().as_u8_slice_mut());
        out.set_unique_id(array_counter);
        out.update_time_stamps(ts);

        publish_array(
            &ctx.color_handle,
            &ctx.color_output,
            &ctx.color_ad.base,
            &ctx.color_pool,
            array,
            NDColorMode::RGB1,
        )
        .await;
    }
}

async fn process_depth_frame(
    depth_frame: DepthFrame,
    ctx: &AcquisitionContext,
    array_counter: i32,
    filters: &mut DepthFilterChain,
    config: &D435iConfigSnapshot,
) {
    // Apply post-processing filters (consumes the frame, returns filtered)
    let frame = match filters.apply(depth_frame, config) {
        Some(f) => f,
        None => return, // filter error consumed the frame
    };

    let w = frame.width();
    let h = frame.height();
    let stride = frame.stride();
    let row_bytes = w * 2; // Z16: 2 bytes per pixel

    let ptr = unsafe { frame.get_data() as *const std::os::raw::c_void as *const u8 };

    // Mono layout: [width, height]
    let dims = vec![NDDimension::new(w), NDDimension::new(h)];

    let ts = epics_rs::ad_core::timestamp::EpicsTimestamp::now();
    let Ok(mut array) = ctx.depth_pool.alloc(dims, NDDataType::UInt16) else {
        return;
    };
    let mut out = array.fill();
    copy_frame_data(ptr, stride, row_bytes, out.data_mut().as_u8_slice_mut());
    // RealSense USB protocol is little-endian.
    for p in out
        .data_mut()
        .as_mut_slice::<u16>()
        .expect("allocated as NDUInt16")
    {
        *p = u16::from_le(*p);
    }
    out.set_unique_id(array_counter);
    out.update_time_stamps(ts);

    publish_array(
        &ctx.depth_handle,
        &ctx.depth_output,
        &ctx.depth_ad.base,
        &ctx.depth_pool,
        array,
        NDColorMode::Mono,
    )
    .await;
}

async fn process_pointcloud(
    depth_frame: DepthFrame,
    ctx: &AcquisitionContext,
    pc_block: &mut PointCloud,
    array_counter: i32,
) {
    let w = depth_frame.width();
    let h = depth_frame.height();
    if pc_block.queue(depth_frame).is_err() {
        return;
    }
    if let Ok(points_frame) = pc_block.wait(Duration::from_millis(200)) {
        let vertices = points_frame.vertices();
        let count = points_frame.points_count();
        if count == 0 {
            return;
        }

        let ts = epics_rs::ad_core::timestamp::EpicsTimestamp::now();
        let Ok(mut array) = ctx.color_pool.alloc(
            vec![
                NDDimension::new(3),
                NDDimension::new(w),
                NDDimension::new(h),
            ],
            NDDataType::Float32,
        ) else {
            return;
        };
        let mut frame = array.fill();
        // librealsense emits one vertex per depth pixel, so `count` is w * h.
        let (points, _) = frame
            .data_mut()
            .as_mut_slice::<f32>()
            .expect("allocated as NDFloat32")
            .as_chunks_mut::<3>();
        for (dst, v) in points.iter_mut().zip(&vertices[..count]) {
            *dst = v.xyz;
        }
        frame.set_unique_id(array_counter);
        frame.update_time_stamps(ts);

        publish_array(
            &ctx.color_handle,
            &ctx.pc_output,
            &ctx.color_ad.base,
            &ctx.color_pool,
            array,
            NDColorMode::Mono,
        )
        .await;
    }
}

async fn process_imu(composite: &CompositeFrame, ctx: &AcquisitionContext) {
    let mut updates: Vec<ParamSetValue> = Vec::new();

    let accel_frames: Vec<AccelFrame> = composite.frames_of_type();
    if let Some(accel) = accel_frames.first() {
        let a = accel.acceleration();
        updates.push(ParamSetValue::new(
            ctx.rs_params.rs_accel_x,
            0,
            ParamValue::Float64(a[0] as f64),
        ));
        updates.push(ParamSetValue::new(
            ctx.rs_params.rs_accel_y,
            0,
            ParamValue::Float64(a[1] as f64),
        ));
        updates.push(ParamSetValue::new(
            ctx.rs_params.rs_accel_z,
            0,
            ParamValue::Float64(a[2] as f64),
        ));
    }

    let gyro_frames: Vec<GyroFrame> = composite.frames_of_type();
    if let Some(gyro) = gyro_frames.first() {
        let g = gyro.rotational_velocity();
        updates.push(ParamSetValue::new(
            ctx.rs_params.rs_gyro_x,
            0,
            ParamValue::Float64(g[0] as f64),
        ));
        updates.push(ParamSetValue::new(
            ctx.rs_params.rs_gyro_y,
            0,
            ParamValue::Float64(g[1] as f64),
        ));
        updates.push(ParamSetValue::new(
            ctx.rs_params.rs_gyro_z,
            0,
            ParamValue::Float64(g[2] as f64),
        ));
    }

    if !updates.is_empty() {
        let _ = ctx.color_handle.set_params_and_notify(0, updates).await;
    }
}

/// Depth post-processing filter chain, created once per acquisition session.
struct DepthFilterChain {
    /// The port the filter failures are printed on.
    port: String,
    decimation: Decimation,
    spatial: SpatialFilter,
    temporal: TemporalFilter,
    hole_fill: HoleFillingFilter,
}

impl DepthFilterChain {
    fn new(port: &str) -> anyhow::Result<Self> {
        Ok(Self {
            port: port.to_string(),
            decimation: Decimation::new(1)?,
            spatial: SpatialFilter::new(1)?,
            temporal: TemporalFilter::new(1)?,
            hole_fill: HoleFillingFilter::new(1)?,
        })
    }

    /// Update filter options from config snapshot.
    fn apply_options(&mut self, config: &D435iConfigSnapshot) {
        let _ = self.decimation.apply_options(&DecimationOptions {
            filter_magnitude: Some(config.decimation_magnitude as f32),
        });
        let _ = self.spatial.apply_options(&SpatialFilterOptions {
            smooth_alpha: Some(config.spatial_alpha as f32),
            smooth_delta: Some(config.spatial_delta as f32),
            magnitude: Some(config.spatial_magnitude as f32),
            holes_fill: None,
        });
        let _ = self.temporal.apply_options(&TemporalFilterOptions {
            smooth_alpha: Some(config.temporal_alpha as f32),
            smooth_delta: Some(config.temporal_delta as f32),
            persistence_control: None,
        });
        let _ = self.hole_fill.apply_options(&HoleFillingOptions {
            holes_fill: Some(config.hole_fill_mode as f32),
        });
    }

    /// Apply enabled filters sequentially. Each filter consumes the input frame.
    /// Returns None if a filter error caused the frame to be lost.
    fn apply(&mut self, frame: DepthFrame, config: &D435iConfigSnapshot) -> Option<DepthFrame> {
        let timeout = Duration::from_millis(100);
        let mut f = frame;

        macro_rules! apply_filter {
            ($filter:expr, $name:expr, $enable:expr) => {
                if $enable {
                    $filter.queue(f).ok()?;
                    f = $filter
                        .wait(timeout)
                        .map_err(|e| {
                            trace::print(
                                &self.port,
                                TraceMask::WARNING,
                                &format!("D435i: {} wait failed: {e}\n", $name),
                            );
                        })
                        .ok()?;
                }
            };
        }

        apply_filter!(self.decimation, "decimation", config.decimation_enable);
        apply_filter!(self.spatial, "spatial", config.spatial_enable);
        apply_filter!(self.temporal, "temporal", config.temporal_enable);
        apply_filter!(self.hole_fill, "hole_fill", config.hole_fill_enable);
        Some(f)
    }
}

/// Try to connect to the camera with retries.
/// Returns Some(pipeline) on success, None if all retries exhausted or Stop received.
async fn try_connect_pipeline(
    ctx: &mut AcquisitionContext,
    config: &D435iConfigSnapshot,
) -> Option<realsense_rust::pipeline::ActivePipeline> {
    let _ = ctx
        .color_handle
        .set_params_and_notify(
            0,
            vec![
                ParamSetValue::new(
                    ctx.color_ad.status_message,
                    0,
                    ParamValue::Octet("Connecting to camera...".as_bytes().into()),
                ),
                ParamSetValue::new(ctx.rs_params.rs_connected, 0, ParamValue::Int32(0)),
            ],
        )
        .await;

    let mut retry_count = 0u32;
    loop {
        // Check for Stop command
        if matches!(ctx.acq_rx.try_recv(), Ok(AcqCommand::Stop)) {
            return None;
        }

        let result = start_pipeline(ctx.color_handle.port_name(), config, &ctx.caps);

        match result {
            Ok(p) => return Some(p),
            Err(e) => {
                retry_count += 1;
                if retry_count == 1 || retry_count.is_multiple_of(5) {
                    ctx.trace(
                        TraceMask::WARNING,
                        &format!("D435i: connection attempt {retry_count} failed: {e}\n"),
                    );
                }
                if retry_count >= MAX_CONNECT_RETRIES {
                    ctx.trace(
                        TraceMask::ERROR,
                        &format!("D435i: giving up after {retry_count} connection attempts\n"),
                    );
                    write_string(
                        &ctx.color_handle,
                        ctx.color_ad.status_message,
                        0,
                        format!("Connection failed: {e}"),
                    )
                    .await;
                    return None;
                }
                // Exponential backoff: 1s, 2s, 4s, ... max 10s, interruptible by Stop.
                let backoff = Duration::from_secs((1u64 << retry_count.min(3)).min(10));
                if matches!(
                    rt::timeout(backoff, ctx.acq_rx.recv()).await,
                    Ok(Some(AcqCommand::Stop)) | Ok(None)
                ) {
                    return None;
                }
            }
        }
    }
}

async fn acquisition_loop_async(mut ctx: AcquisitionContext) {
    loop {
        // Wait for Start command
        match ctx.acq_rx.recv().await {
            Some(AcqCommand::Start) => {}
            Some(AcqCommand::Stop) => continue,
            None => break,
        }

        // Initialize counters
        let _ = ctx
            .color_handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(ctx.color_ad.num_images_counter, 0, ParamValue::Int32(0)),
                    ParamSetValue::new(
                        ctx.color_ad.status,
                        0,
                        ParamValue::Int32(ADStatus::Acquire as i32),
                    ),
                ],
            )
            .await;

        let mut num_counter = 0i32;
        let mut color_array_counter = ctx
            .color_handle
            .read_int32(ctx.color_ad.base.array_counter, 0)
            .await
            .unwrap_or(0);
        let mut depth_array_counter = ctx
            .depth_handle
            .read_int32(ctx.depth_ad.base.array_counter, 0)
            .await
            .unwrap_or(0);

        // Diagnostic counters
        let mut total_errors: i32 = 0;
        let mut frames_dropped: i32 = 0;

        // Read initial config
        let mut config = match D435iConfigSnapshot::read_via_handle(
            &ctx.color_handle,
            &ctx.color_ad,
            &ctx.rs_params,
            &ctx.serial,
        )
        .await
        {
            Ok(cfg) => cfg,
            Err(e) => {
                ctx.trace(
                    TraceMask::ERROR,
                    &format!("D435i: failed to read config: {e}\n"),
                );
                ctx.end_acquisition().await;
                continue;
            }
        };

        // Connect to camera with retries
        let mut pipeline = match try_connect_pipeline(&mut ctx, &config).await {
            Some(p) => p,
            None => {
                ctx.end_acquisition().await;
                continue;
            }
        };

        // Mark connected
        let _ = ctx
            .color_handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(ctx.rs_params.rs_connected, 0, ParamValue::Int32(1)),
                    ParamSetValue::new(
                        ctx.color_ad.status_message,
                        0,
                        ParamValue::Octet("Acquiring data".as_bytes().into()),
                    ),
                ],
            )
            .await;

        // Create processing blocks
        let mut depth_filters = match DepthFilterChain::new(ctx.color_handle.port_name()) {
            Ok(f) => f,
            Err(e) => {
                ctx.trace(
                    TraceMask::ERROR,
                    &format!("D435i: failed to create depth filters: {e}\n"),
                );
                ctx.end_acquisition().await;
                continue;
            }
        };
        depth_filters.apply_options(&config);

        let mut align = match Align::new(Rs2StreamKind::Color, 1) {
            Ok(a) => a,
            Err(e) => {
                ctx.trace(
                    TraceMask::ERROR,
                    &format!("D435i: failed to create align block: {e}\n"),
                );
                ctx.end_acquisition().await;
                continue;
            }
        };

        let mut pc_block = match PointCloud::new(1) {
            Ok(p) => p,
            Err(e) => {
                ctx.trace(
                    TraceMask::ERROR,
                    &format!("D435i: failed to create pointcloud block: {e}\n"),
                );
                ctx.end_acquisition().await;
                continue;
            }
        };

        let mut first_frame = true;
        let mut sensor_options_applied = false;
        let mut consecutive_errors: u32 = 0;

        // Inner acquisition loop
        loop {
            // Check dirty flags
            let dirty_flags = ctx.dirty.lock().take();

            if dirty_flags.reconfigure_pipeline {
                // Need to restart pipeline with new config
                let previous = config.clone();
                config = match D435iConfigSnapshot::read_via_handle(
                    &ctx.color_handle,
                    &ctx.color_ad,
                    &ctx.rs_params,
                    &ctx.serial,
                )
                .await
                {
                    Ok(cfg) => cfg,
                    Err(_) => break,
                };

                drop(pipeline.stop());
                pipeline = match start_pipeline(ctx.color_handle.port_name(), &config, &ctx.caps) {
                    Ok(p) => p,
                    Err(e) => {
                        // RSStreamMode offers every mode the D435i supports,
                        // and a D405 rejects the 1280x720 ones. Losing the
                        // stream over a refused mode is the wrong answer:
                        // report it, go back to the mode that was running, and
                        // only give up if that fails too.
                        ctx.trace(
                            TraceMask::ERROR,
                            &format!("D435i: stream mode refused by the camera: {e}\n"),
                        );
                        write_string(
                            &ctx.color_handle,
                            ctx.color_ad.status_message,
                            0,
                            format!("Stream mode refused, kept the previous one: {e}"),
                        )
                        .await;
                        config = previous;
                        let _ = ctx
                            .color_handle
                            .set_params_and_notify(
                                0,
                                vec![ParamSetValue::new(
                                    ctx.rs_params.rs_stream_mode,
                                    0,
                                    ParamValue::Int32(config.stream_mode),
                                )],
                            )
                            .await;
                        match start_pipeline(ctx.color_handle.port_name(), &config, &ctx.caps) {
                            Ok(p) => p,
                            Err(e) => {
                                ctx.trace(
                                    TraceMask::ERROR,
                                    &format!(
                                        "D435i: could not fall back to the previous mode: {e}\n"
                                    ),
                                );
                                write_string(
                                    &ctx.color_handle,
                                    ctx.color_ad.status_message,
                                    0,
                                    format!("Acquisition stopped: {e}"),
                                )
                                .await;
                                break;
                            }
                        }
                    }
                };
                sensor_options_applied = false;
                first_frame = true;
                depth_filters.apply_options(&config);
            } else if dirty_flags.update_sensor_options {
                config = match D435iConfigSnapshot::read_via_handle(
                    &ctx.color_handle,
                    &ctx.color_ad,
                    &ctx.rs_params,
                    &ctx.serial,
                )
                .await
                {
                    Ok(cfg) => cfg,
                    Err(_) => break,
                };
                sensor_options_applied = false;
                depth_filters.apply_options(&config);
            }

            // Wait for frames (dynamic timeout based on fps)
            let frame_timeout = config.frame_timeout();
            let composite = match pipeline.wait(Some(frame_timeout)) {
                Ok(f) => {
                    consecutive_errors = 0;
                    f
                }
                Err(e) => {
                    consecutive_errors += 1;
                    frames_dropped += 1;
                    total_errors += 1;
                    let _ = ctx
                        .color_handle
                        .set_params_and_notify(
                            0,
                            vec![
                                ParamSetValue::new(
                                    ctx.rs_params.rs_frames_dropped,
                                    0,
                                    ParamValue::Int32(frames_dropped),
                                ),
                                ParamSetValue::new(
                                    ctx.rs_params.rs_error_count,
                                    0,
                                    ParamValue::Int32(total_errors),
                                ),
                            ],
                        )
                        .await;
                    write_string(
                        &ctx.color_handle,
                        ctx.rs_params.rs_last_error,
                        0,
                        format!("Frame wait: {e}"),
                    )
                    .await;

                    // Log first error, then every 10th to avoid spam
                    if consecutive_errors == 1 || consecutive_errors.is_multiple_of(10) {
                        ctx.trace(
                            TraceMask::WARNING,
                            &format!("D435i: frame wait error ({consecutive_errors}x): {e}\n"),
                        );
                    }
                    if consecutive_errors >= MAX_CONSECUTIVE_ERRORS {
                        ctx.trace(
                            TraceMask::ERROR,
                            &format!("D435i: {consecutive_errors} consecutive frame errors\n"),
                        );

                        // Continuous mode: attempt reconnection
                        if config.image_mode == ImageMode::Continuous {
                            ctx.trace(TraceMask::FLOW, "D435i: attempting reconnection...\n");
                            write_string(
                                &ctx.color_handle,
                                ctx.color_ad.status_message,
                                0,
                                "Reconnecting...".into(),
                            )
                            .await;
                            drop(pipeline);

                            match try_connect_pipeline(&mut ctx, &config).await {
                                Some(p) => {
                                    pipeline = p;
                                    consecutive_errors = 0;
                                    first_frame = true;
                                    sensor_options_applied = false;
                                    let _ = ctx
                                        .color_handle
                                        .set_params_and_notify(
                                            0,
                                            vec![ParamSetValue::new(
                                                ctx.rs_params.rs_connected,
                                                0,
                                                ParamValue::Int32(1),
                                            )],
                                        )
                                        .await;
                                    continue;
                                }
                                None => {
                                    total_errors += 1;
                                    let _ = ctx
                                        .color_handle
                                        .set_params_and_notify(
                                            0,
                                            vec![ParamSetValue::new(
                                                ctx.rs_params.rs_error_count,
                                                0,
                                                ParamValue::Int32(total_errors),
                                            )],
                                        )
                                        .await;
                                    write_string(
                                        &ctx.color_handle,
                                        ctx.rs_params.rs_last_error,
                                        0,
                                        "Reconnection failed".into(),
                                    )
                                    .await;
                                    break;
                                }
                            }
                        } else {
                            break;
                        }
                    }
                    // Check for stop
                    if matches!(ctx.acq_rx.try_recv(), Ok(AcqCommand::Stop)) {
                        break;
                    }
                    // Backoff: sleep up to 2 seconds based on error count
                    let backoff = Duration::from_millis(100 * (consecutive_errors as u64).min(20));
                    rt::sleep(backoff).await;
                    continue;
                }
            };

            // Apply alignment if enabled (CompositeFrame → CompositeFrame)
            let composite = if config.align_enable {
                match align.queue(composite) {
                    Ok(()) => match align.wait(Duration::from_millis(100)) {
                        Ok(aligned) => aligned,
                        Err(_) => continue, // skip this frame
                    },
                    Err(_) => continue,
                }
            } else {
                composite
            };

            // On first frame, update device info
            if first_frame {
                update_device_info(&ctx, &composite).await;
                // Same hook, because intrinsics belong to the profile in use:
                // a stream-mode change restarts the pipeline and sets
                // first_frame, so the published values follow the mode.
                update_intrinsics(&ctx, &composite).await;
                first_frame = false;
            }

            // Apply sensor options on first frame after config change
            if !sensor_options_applied {
                apply_sensor_options(ctx.color_handle.port_name(), &composite, &config, &ctx.caps);
                sensor_options_applied = true;
            }

            // Process frames
            num_counter += 1;
            color_array_counter += 1;
            depth_array_counter += 1;

            let _ = ctx
                .color_handle
                .set_params_and_notify(
                    0,
                    vec![ParamSetValue::new(
                        ctx.color_ad.num_images_counter,
                        0,
                        ParamValue::Int32(num_counter),
                    )],
                )
                .await;

            if config.array_callbacks {
                process_color_frame(&composite, &ctx, color_array_counter).await;

                // Extract depth frames — each frames_of_type() call gives new owned frames
                let depth_frames: Vec<DepthFrame> = composite.frames_of_type();
                if let Some(depth_frame) = depth_frames.into_iter().next() {
                    // Read depth units from the original frame before filtering
                    if let Ok(units) = depth_frame.depth_units() {
                        let _ = ctx
                            .color_handle
                            .set_params_and_notify(
                                0,
                                vec![ParamSetValue::new(
                                    ctx.rs_params.rs_depth_units,
                                    0,
                                    ParamValue::Float64(units as f64),
                                )],
                            )
                            .await;
                    }
                    process_depth_frame(
                        depth_frame,
                        &ctx,
                        depth_array_counter,
                        &mut depth_filters,
                        &config,
                    )
                    .await;
                }

                if config.pointcloud_enable {
                    // Get another owned depth frame for pointcloud processing
                    let depth_frames: Vec<DepthFrame> = composite.frames_of_type();
                    if let Some(depth_frame) = depth_frames.into_iter().next() {
                        process_pointcloud(depth_frame, &ctx, &mut pc_block, depth_array_counter)
                            .await;
                    }
                }
            }

            process_imu(&composite, &ctx).await;
            let _ = ctx.color_handle.call_param_callbacks(0).await;
            let _ = ctx.depth_handle.call_param_callbacks(0).await;

            // Check stop conditions
            if config.image_mode == ImageMode::Single
                || (config.image_mode == ImageMode::Multiple && num_counter >= config.num_images)
            {
                break;
            }

            // Check for stop command (non-blocking)
            if matches!(ctx.acq_rx.try_recv(), Ok(AcqCommand::Stop)) {
                break;
            }
        }

        // Pipeline is dropped here (ActivePipeline::drop calls rs2_delete_pipeline)
        ctx.end_acquisition().await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn copy_frame_data_strips_the_row_padding() {
        let frame = [1u8, 2, 3, 0xee, 4, 5, 6, 0xee];
        let mut out = [0u8; 6];
        copy_frame_data(frame.as_ptr(), 4, 3, &mut out);
        assert_eq!(out, [1, 2, 3, 4, 5, 6]);
        let mut out = [0u8; 8];
        copy_frame_data(frame.as_ptr(), 4, 4, &mut out);
        assert_eq!(out, frame);
    }

    /// Every frame `publish_array` sends carries the port's NDAttributesFile
    /// set, its ARRAY_COUNTER at this frame's counter.
    #[test]
    fn a_published_frame_carries_the_attributes_file_set() {
        use crate::driver::D435iColorDriver;
        use crate::types::FALLBACK_STREAM_MODES;
        use epics_libcom_rs::runtime::task::test_block_on;
        use epics_rs::ad_core::plugin::channel::ndarray_channel;
        use epics_rs::asyn::registry::claim_port;
        use epics_rs::asyn::runtime::config::RuntimeConfig;
        use epics_rs::asyn::runtime::port::create_port_runtime;

        let name = "D435I_ATTRS";
        let (acq_tx, _acq_rx) = rt::command_channel::<AcqCommand>(16);
        let caps = CameraCapabilities {
            modes: FALLBACK_STREAM_MODES.to_vec(),
            has_imu: true,
            has_emitter: true,
        };
        let driver = D435iColorDriver::new(
            name,
            1280,
            720,
            0,
            acq_tx,
            Arc::new(parking_lot::Mutex::new(DirtyFlags::default())),
            caps,
        )
        .unwrap();
        let (ad, pool) = (driver.ad.params, driver.ad.pool.clone());
        let (runtime, _) =
            create_port_runtime(&claim_port(name).unwrap(), driver, RuntimeConfig::default())
                .unwrap();
        let handle = runtime.port_handle().clone();
        let output = Arc::new(parking_lot::Mutex::new(NDArrayOutput::new()));
        let (sender, mut receiver) = ndarray_channel("D435I_ATTRS_SINK", 4);
        output.lock().add(sender);

        let owner = pool.owner().clone();
        owner
            .attributes()
            .lock()
            .functions
            .register("tag", |p: &str| NDAttrValue::String(format!("tag:{p}")));
        let xml = r#"<Attributes>
            <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
            <Attribute name="Pv" type="EPICS_PV" source="D435I:ATTRS:PV" dbrtype="DBR_DOUBLE"/>
            <Attribute name="Fn" type="FUNCTION" source="tag" param="x"/>
        </Attributes>"#;

        let frame = test_block_on(async {
            handle
                .write_octet(ad.base.attributes_file, 0, xml.as_bytes().to_vec())
                .await
                .unwrap();
            owner
                .attributes()
                .lock()
                .list
                .get("Pv")
                .and_then(|a| a.epics_pv_source())
                .expect("EPICS_PV attribute loaded")
                .cell()
                .set(NDAttrValue::Float64(2.5));
            let mut array = pool
                .alloc(
                    vec![NDDimension::new(2), NDDimension::new(1)],
                    NDDataType::UInt16,
                )
                .unwrap();
            array.fill().set_unique_id(5);
            publish_array(&handle, &output, &ad.base, &pool, array, NDColorMode::Mono).await;
            receiver.recv().await.expect("the frame")
        });
        let value = |name| frame.attributes.get(name).map(|a| a.value.clone());
        assert_eq!(value("Counter"), Some(NDAttrValue::Int32(5)));
        assert_eq!(value("Pv"), Some(NDAttrValue::Float64(2.5)));
        assert_eq!(value("Fn"), Some(NDAttrValue::String("tag:x".into())));
        assert_eq!(
            value("ColorMode"),
            Some(NDAttrValue::Int32(NDColorMode::Mono as i32))
        );
        std::mem::forget(runtime);
    }
}
