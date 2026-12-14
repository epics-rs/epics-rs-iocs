use epics_libcom_rs::runtime::time::{duration_from_secs, sleep_secs};

use epics_rs::asyn::param::ParamValue;
use epics_rs::asyn::port_handle::PortHandle;
use epics_rs::asyn::request::ParamSetValue;
use epics_rs::asyn::trace::TraceMask;

use epics_rs::ad_core::attributes::{NDAttrSource, NDAttrValue, NDAttribute, NDAttributeList};
use epics_rs::ad_core::driver::{ADStatus, ImageMode, ShutterMode};
use epics_rs::ad_core::ndarray_pool::DriverPool;
use epics_rs::ad_core::params::ADBaseParams;
use epics_rs::ad_core::plugin::channel::ArrayPublisher;
use epics_rs::ad_core::runtime as rt;
use epics_rs::ad_core::timestamp::EpicsTimestamp;

use crate::decode::{DecodeError, decode_image};
use crate::fetch::{FetchError, fetch_bytes};
use crate::params::URLParams;
use crate::types::AcqCommand;

/// C++ `char URLString[MAX_FILENAME_LEN]` (ADCore `NDArray.h`, `MAX_FILENAME_LEN == 256`).
const MAX_FILENAME_LEN: usize = 256;

/// Bundled state for the acquisition task thread.
pub(crate) struct AcquisitionContext {
    pub acq_rx: rt::CommandReceiver<AcqCommand>,
    pub handle: PortHandle,
    pub publisher: ArrayPublisher,
    pub pool: DriverPool,
    pub ad: ADBaseParams,
    pub url: URLParams,
}

impl AcquisitionContext {
    /// ADAcquireBusy follows the ADAcquire store (asynNDArrayDriver.cpp:636-663),
    /// WaitForPlugins included.
    async fn end_acquisition(&self) {
        let _ = self
            .handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(self.ad.status, 0, ParamValue::Int32(ADStatus::Idle as i32)),
                    ParamSetValue::new(self.ad.acquire, 0, ParamValue::Int32(0)),
                ],
            )
            .await;
    }
}

/// Start the acquisition task thread via the `rt` facade.
pub(crate) fn start_acquisition_task(ctx: AcquisitionContext) -> std::thread::JoinHandle<()> {
    // As C creates URLDriverTask (URLDriver.cpp:421-425).
    rt::run_thread_named(
        "URLTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || acquisition_loop_async(ctx),
    )
}

/// Async equivalent of C++ `ADDriver::setShutter()`. Mirrors
/// `ADDriverBase::set_shutter` (which the task cannot call directly — it
/// only has an async `PortHandle`, not synchronous access to the port's
/// `ADDriverBase`).
async fn set_shutter_via_handle(handle: &PortHandle, ad: &ADBaseParams, open: bool) {
    let mode = ShutterMode::from_i32(handle.read_int32(ad.shutter_mode, 0).await.unwrap_or(0));
    match mode {
        Some(ShutterMode::None) | None => {}
        Some(ShutterMode::DetectorOnly) => {}
        Some(ShutterMode::EpicsOnly) => {
            let open_delay = handle
                .read_float64(ad.shutter_open_delay, 0)
                .await
                .unwrap_or(0.0);
            let close_delay = handle
                .read_float64(ad.shutter_close_delay, 0)
                .await
                .unwrap_or(0.0);
            let _ = handle
                .set_params_and_notify(
                    0,
                    vec![ParamSetValue::new(
                        ad.shutter_control_epics,
                        0,
                        ParamValue::Int32(if open { 1 } else { 0 }),
                    )],
                )
                .await;
            // C++: epicsThreadSleep(shutterOpenDelay - shutterCloseDelay), applied
            // identically on open and close (an upstream ADCore quirk, not specific
            // to this driver).
            let delay = open_delay - close_delay;
            if delay > 0.0 {
                sleep_secs(delay);
            }
        }
    }
}

/// Fetch + decode one image and publish it as an `NDArray`.
///
/// Returns `Ok(())` on success (image published if array callbacks are
/// enabled), `Err(())` on any fetch/decode failure — mirrors C++
/// `readImage()`'s `asynStatus` return, collapsed to success/failure since
/// the caller (matching `URLTask`) only branches on that.
async fn acquire_one_image(
    ctx: &AcquisitionContext,
    start_time: EpicsTimestamp,
    image_counter: i32,
    num_images_counter: i32,
) -> Result<(), ()> {
    let url_bytes = ctx
        .handle
        .get_string_param(ctx.url.url_name, 0, MAX_FILENAME_LEN)
        .await
        .unwrap_or_default();
    let url_string = String::from_utf8_lossy(&url_bytes).into_owned();

    // readImage's own lines (URLDriver.cpp:105,126,152); an empty URL returns
    // asynError without one.
    let decoded = fetch_bytes(&url_string)
        .map_err(|e| match e {
            FetchError::EmptyUrl => None,
            e => Some(format!("error reading URL={e}")),
        })
        .and_then(|bytes| {
            decode_image(&bytes).map_err(|e| {
                Some(match e {
                    DecodeError::Unsupported(t) => format!("unknown ImageType={t}"),
                    e => format!("error reading URL={e}"),
                })
            })
        });

    let mut decoded = match decoded {
        Ok(decoded) => decoded,
        Err(message) => {
            if let Some(message) = message {
                ctx.handle.trace().output_device(
                    ctx.handle.port_name(),
                    Some(0),
                    0,
                    TraceMask::ERROR,
                    &format!("URLDriver:readImage: {message}\n"),
                );
            }
            return Err(());
        }
    };

    // C++ readImage(): ADSizeX/NDArraySizeX use dims[ndims-2] (X), ADSizeY/
    // NDArraySizeY use dims[ndims-1] (Y) — true for both the 2-D Mono
    // ([x, y]) and 3-D RGB1 ([3, x, y]) layouts.
    let ndims = decoded.dims.len();
    let ncols = decoded.dims[ndims - 2].size as i32;
    let nrows = decoded.dims[ndims - 1].size as i32;
    let total_bytes: i64 = decoded.total_bytes() as i64;
    let array_size = total_bytes.min(i32::MAX as i64) as i32;
    let data_type = decoded.data_type;

    let array_callbacks = ctx
        .handle
        .read_int32(ctx.ad.base.array_callbacks, 0)
        .await
        .unwrap_or(0)
        != 0;

    let color_mode = decoded.color_mode;
    let mut attributes = NDAttributeList::new();
    attributes.add(NDAttribute::new_static(
        "ColorMode",
        "Color mode",
        NDAttrSource::Driver,
        NDAttrValue::Int32(color_mode as i32),
    ));

    // C updateTimeStamp (URLDriver.cpp:244): the port's stamp, moved now.
    let end_ts: EpicsTimestamp = ctx
        .handle
        .update_time_stamp()
        .await
        .unwrap_or_else(|_| std::time::SystemTime::now())
        .into();
    // C releases pArrays[0] and allocates into it under the driver lock
    // (URLDriver.cpp:132-133), where it stays through the callbacks. C
    // dereferences a refused alloc unchecked; here the frame is dropped after
    // the pool's limit line.
    let Some(array) = ctx.pool.owner().replace_array(0, || {
        let mut array = ctx
            .pool
            .alloc(std::mem::take(&mut decoded.dims), decoded.data_type)
            .ok()?;
        let mut frame = array.fill();
        decoded.write_into(frame.data_mut().view_mut());
        frame.set_unique_id(image_counter);
        frame.set_timestamp(end_ts);
        frame.set_time_stamp(start_time.as_f64());
        *frame.attributes_mut() = attributes;
        Some(array)
    }) else {
        return Ok(());
    };

    let _ = ctx
        .handle
        .set_params_and_notify(
            0,
            vec![
                ParamSetValue::new(ctx.ad.size_x, 0, ParamValue::Int32(ncols)),
                ParamSetValue::new(ctx.ad.base.array_size_x, 0, ParamValue::Int32(ncols)),
                ParamSetValue::new(ctx.ad.size_y, 0, ParamValue::Int32(nrows)),
                ParamSetValue::new(ctx.ad.base.array_size_y, 0, ParamValue::Int32(nrows)),
                ParamSetValue::new(ctx.ad.base.array_size, 0, ParamValue::Int32(array_size)),
                ParamSetValue::new(
                    ctx.ad.base.data_type,
                    0,
                    ParamValue::Int32(data_type as u8 as i32),
                ),
                ParamSetValue::new(
                    ctx.ad.base.color_mode,
                    0,
                    ParamValue::Int32(color_mode as i32),
                ),
                ParamSetValue::new(
                    ctx.ad.base.array_counter,
                    0,
                    ParamValue::Int32(image_counter),
                ),
                ParamSetValue::new(
                    ctx.ad.num_images_counter,
                    0,
                    ParamValue::Int32(num_images_counter),
                ),
            ],
        )
        .await;

    // C getAttributes, after the sizes and NDArrayCounter were stored
    // (URLDriver.cpp:236-247); its status is ignored.
    let attributes = ctx.pool.owner().evaluate_attributes().await.ok().flatten();
    let Ok(array) = ctx.pool.owner().refill(0, array, |frame| {
        if let Some(attributes) = &attributes {
            frame.attributes_mut().copy_from(attributes);
        }
    }) else {
        return Ok(());
    };

    if array_callbacks {
        ctx.publisher.publish(array).await;
    }

    Ok(())
}

async fn acquisition_loop_async(mut ctx: AcquisitionContext) {
    loop {
        let _ = ctx
            .handle
            .set_params_and_notify(
                0,
                vec![ParamSetValue::new(
                    ctx.ad.status,
                    0,
                    ParamValue::Int32(ADStatus::Idle as i32),
                )],
            )
            .await;
        let _ = ctx.handle.call_param_callbacks(0).await;

        match ctx.acq_rx.recv().await {
            Some(AcqCommand::Start) => {}
            Some(AcqCommand::Stop) => continue,
            None => break,
        }

        let _ = ctx
            .handle
            .set_params_and_notify(
                0,
                vec![ParamSetValue::new(
                    ctx.ad.num_images_counter,
                    0,
                    ParamValue::Int32(0),
                )],
            )
            .await;

        loop {
            let start_time = EpicsTimestamp::now();
            let acquire_period = ctx
                .handle
                .read_float64(ctx.ad.acquire_period, 0)
                .await
                .unwrap_or(1.0);

            let _ = ctx
                .handle
                .set_params_and_notify(
                    0,
                    vec![ParamSetValue::new(
                        ctx.ad.status,
                        0,
                        ParamValue::Int32(ADStatus::Acquire as i32),
                    )],
                )
                .await;

            set_shutter_via_handle(&ctx.handle, &ctx.ad, true).await;
            let _ = ctx.handle.call_param_callbacks(0).await;

            // C re-reads both counters every frame (URLDriver.cpp:231-233), so a
            // write to either during acquisition is where the next frame counts
            // from. acquire_one_image stores them only on success, as C does.
            let image_counter = ctx
                .handle
                .read_int32(ctx.ad.base.array_counter, 0)
                .await
                .unwrap_or(0)
                + 1;
            let num_images_counter = ctx
                .handle
                .read_int32(ctx.ad.num_images_counter, 0)
                .await
                .unwrap_or(0)
                + 1;
            let image_result =
                acquire_one_image(&ctx, start_time, image_counter, num_images_counter).await;

            set_shutter_via_handle(&ctx.handle, &ctx.ad, false).await;
            let _ = ctx.handle.call_param_callbacks(0).await;

            // C++ short-circuits on `imageStatus != asynSuccess` before reading
            // ImageMode/NDNumImages, so a failed fetch always stops acquisition
            // regardless of mode (no retry/backoff, unlike hardware-camera ports).
            let stop = if image_result.is_err() {
                true
            } else {
                let image_mode = ImageMode::from_i32(
                    ctx.handle
                        .read_int32(ctx.ad.image_mode, 0)
                        .await
                        .unwrap_or(0),
                );
                let num_images = ctx
                    .handle
                    .read_int32(ctx.ad.num_images, 0)
                    .await
                    .unwrap_or(1);
                image_mode == ImageMode::Single
                    || (image_mode == ImageMode::Multiple && num_images_counter >= num_images)
            };

            if stop {
                let _ = ctx
                    .handle
                    .set_params_and_notify(
                        0,
                        vec![ParamSetValue::new(ctx.ad.acquire, 0, ParamValue::Int32(0))],
                    )
                    .await;
            }

            let _ = ctx.handle.call_param_callbacks(0).await;

            let acquire = ctx.handle.read_int32(ctx.ad.acquire, 0).await.unwrap_or(0);
            if acquire == 0 {
                break;
            }

            let elapsed = EpicsTimestamp::now().as_f64() - start_time.as_f64();
            let mut delay = acquire_period - elapsed;
            if delay <= 0.0 {
                delay = 0.001;
            }

            let _ = ctx
                .handle
                .set_params_and_notify(
                    0,
                    vec![ParamSetValue::new(
                        ctx.ad.status,
                        0,
                        ParamValue::Int32(ADStatus::Waiting as i32),
                    )],
                )
                .await;
            let _ = ctx.handle.call_param_callbacks(0).await;

            match rt::timeout(duration_from_secs(delay), ctx.acq_rx.recv()).await {
                Ok(Some(AcqCommand::Stop)) | Ok(None) => break,
                _ => {}
            }
        }

        ctx.end_acquisition().await;
    }
}
