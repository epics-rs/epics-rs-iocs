use std::sync::Arc;

use epics_rs::ad_core::plugin::runtime::ASYN_NONE;
use epics_rs::asyn::error::AsynResult;
use epics_rs::asyn::port::InterfaceMask;
use epics_rs::asyn::port::{PortDriver, PortDriverBase};
use epics_rs::asyn::port_handle::PortHandle;
use epics_rs::asyn::registry::PortClaim;
use epics_rs::asyn::runtime::config::RuntimeConfig;
use epics_rs::asyn::runtime::port::{PortRuntimeHandle, create_port_runtime};
use epics_rs::asyn::user::AsynUser;

use epics_rs::ad_core::driver::write_tail::{OwnList, WriteTail};
use epics_rs::ad_core::driver::{ADDriver, ADDriverBase, ADStatus};
use epics_rs::ad_core::ndarray_pool::DriverPool;
use epics_rs::ad_core::params::ADBaseParams;
use epics_rs::ad_core::plugin::channel::{ArrayPublisher, NDArrayOutput, NDArraySender};
use epics_rs::ad_core::runtime as rt;

use crate::params::URLParams;
use crate::task::{AcquisitionContext, start_acquisition_task};
use crate::types::AcqCommand;

const INT32_TAIL: WriteTail = WriteTail {
    error: "URLDriver:writeInt32 error, ",
    done: "URLDriver:writeInt32: ",
    list: OwnList::Zero,
};

/// C++ `#define DRIVER_VERSION 2` / `DRIVER_REVISION 3` / `DRIVER_MODIFICATION 0`,
/// formatted the same way as `epicsSnprintf(versionString, ..., "%d.%d.%d", ...)`.
const DRIVER_VERSION_STRING: &str = "2.3.0";

pub struct URLDriver {
    pub ad: ADDriverBase,
    pub url_params: URLParams,
    acq_tx: rt::CommandSender<AcqCommand>,
}

impl URLDriver {
    /// `max_memory`: NDArrayPool byte budget (C++ `maxMemory`).
    ///
    /// C++ `URLDriver::URLDriver` never sets `ADMaxSizeX`/`ADMaxSizeY`, so
    /// they keep ADDriver's 1.
    pub fn new(
        port_name: &str,
        max_memory: usize,
        acq_tx: rt::CommandSender<AcqCommand>,
    ) -> AsynResult<Self> {
        let mut ad = ADDriverBase::new(
            port_name,
            1,
            max_memory,
            ASYN_NONE,
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        )?;
        let url_params = URLParams::create(&mut ad.port_base)?;

        let base = &mut ad.port_base;
        base.set_string_param(ad.params.base.manufacturer, 0, "URL Driver")?;
        // Deviation from C++ (was "GraphicsMagick"): this port decodes with the
        // `image` crate and fetches with `ureq` instead of GraphicsMagick, so the
        // literal upstream string would misidentify the backend.
        base.set_string_param(ad.params.base.model, 0, "image-rs")?;
        base.set_string_param(ad.params.base.serial_number, 0, "No serial number")?;
        base.set_string_param(ad.params.base.firmware_version, 0, "No firmware")?;
        // Deviation from C++ (was GraphicsMagick's `MagickLibVersionText`): no
        // equivalent version macro exists for the substituted Rust crates.
        base.set_string_param(ad.params.base.sdk_version, 0, "image 0.25 + ureq 2")?;
        // C++ explicitly overrides NDDriverVersion with its own DRIVER_VERSION.
        // DRIVER_REVISION.DRIVER_MODIFICATION, distinct from the ad-core-rs/
        // Cargo package version ADDriverBase::new() defaults it to.
        base.set_string_param(ad.params.base.driver_version, 0, DRIVER_VERSION_STRING)?;

        Ok(Self {
            ad,
            url_params,
            acq_tx,
        })
    }
}

impl PortDriver for URLDriver {
    fn base(&self) -> &PortDriverBase {
        &self.ad.port_base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.ad.port_base
    }

    /// C inherits `ADDriver::writeOctet`.
    fn write_octet(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        self.ad.write_octet(user, data)
    }

    /// C++ `URLDriver::writeInt32`: only `ADAcquire` is special-cased
    /// (start/stop-signals the acquisition task, gated on `ADStatus` being
    /// idle or not); every other Int32 param goes to `ADDriver::writeInt32`.
    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        let reason = user.reason;
        INT32_TAIL.write_int32(self, user, value, |drv, user, status| {
            if reason == drv.ad.params.acquire {
                let adstatus = drv
                    .ad
                    .port_base
                    .get_int32_param(drv.ad.params.status, 0)
                    .unwrap_or(ADStatus::Idle as i32);
                if value != 0 && adstatus == ADStatus::Idle as i32 {
                    let _ = drv.acq_tx.try_send(AcqCommand::Start);
                } else if value == 0 && adstatus != ADStatus::Idle as i32 {
                    let _ = drv.acq_tx.try_send(AcqCommand::Stop);
                }
            } else if reason < drv.url_params.url_name {
                return ADDriver::ad_write_int32(drv, user, value);
            }
            status
        })
    }
}

impl ADDriver for URLDriver {
    fn ad_base(&self) -> &ADDriverBase {
        &self.ad
    }

    fn ad_base_mut(&mut self) -> &mut ADDriverBase {
        &mut self.ad
    }
}

pub struct URLRuntime {
    pub runtime_handle: PortRuntimeHandle,
    pub ad_params: ADBaseParams,
    pub url_params: URLParams,
    pool: DriverPool,
    array_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    #[allow(dead_code)] // kept alive for the acquisition task's lifetime
    task_handle: Option<std::thread::JoinHandle<()>>,
}

impl URLRuntime {
    pub fn port_handle(&self) -> &PortHandle {
        self.runtime_handle.port_handle()
    }

    pub fn pool(&self) -> &DriverPool {
        &self.pool
    }

    pub fn array_output(&self) -> &Arc<parking_lot::Mutex<NDArrayOutput>> {
        &self.array_output
    }

    pub fn connect_downstream(&self, sender: NDArraySender) {
        self.array_output.lock().add(sender);
    }
}

/// Create the URL detector port and start its acquisition task.
///
/// `max_memory` is C++ `URLDriverConfig`'s `maxMemory` argument. C++'s
/// `maxBuffers`/`priority`/`stackSize` arguments have no equivalent in this
/// framework: `ADDriverBase::new` takes only a byte budget, and C gives
/// `priority`/`stackSize` to the asyn port thread, which the runtime
/// schedules itself.
pub fn create_url_detector(claim: &PortClaim, max_memory: usize) -> AsynResult<URLRuntime> {
    let port_name = claim.name();
    let (acq_tx, acq_rx) = rt::command_channel::<AcqCommand>(16);

    let det = URLDriver::new(port_name, max_memory, acq_tx)?;
    let ad_params = det.ad.params;
    let url_params = det.url_params;
    let pool = det.ad.pool.clone();
    let (runtime_handle, _) = create_port_runtime(claim, det, RuntimeConfig::default())?;
    let array_output = Arc::new(parking_lot::Mutex::new(NDArrayOutput::new()));

    let task_handle = start_acquisition_task(AcquisitionContext {
        acq_rx,
        handle: runtime_handle.port_handle().clone(),
        publisher: ArrayPublisher::new(array_output.clone()),
        pool: pool.clone(),
        ad: ad_params,
        url: url_params,
    });

    Ok(URLRuntime {
        runtime_handle,
        ad_params,
        url_params,
        pool,
        array_output,
        task_handle: Some(task_handle),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_rs::ad_core::driver::ShutterMode;

    #[test]
    fn a_base_class_write_reaches_addriver() {
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let mut det = URLDriver::new("URL_BASE_WRITE", 1 << 20, acq_tx).unwrap();
        let p = det.ad.params;
        det.ad
            .port_base
            .set_int32_param(p.shutter_mode, 0, ShutterMode::EpicsOnly as i32)
            .unwrap();
        let mut user = AsynUser::new(p.shutter_control);
        det.write_int32(&mut user, 1).unwrap();
        assert_eq!(
            det.ad
                .port_base
                .get_int32_param(p.shutter_control_epics, 0)
                .unwrap(),
            1,
            "ADShutterControl did not reach ADDriver::setShutter"
        );
    }

    /// URLDriver.cpp sets no ADMaxSizeX/Y: they stay at ADDriver.cpp:180-181's 1.
    #[test]
    fn max_size_keeps_addrivers_1() {
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let det = URLDriver::new("URL_MAX_SIZE", 1 << 20, acq_tx).unwrap();
        let p = det.ad.params;
        let get = |r| det.ad.port_base.get_int32_param(r, 0).unwrap();
        assert_eq!((get(p.max_size_x), get(p.max_size_y)), (1, 1));
    }

    /// URLDriver.cpp:305-319: setIntegerParam(function, value) is list 0,
    /// so an acquire at another address sets list 0 and starts.
    #[test]
    fn an_acquire_at_another_address_sets_list_zero_and_starts() {
        let (acq_tx, mut acq_rx) = rt::command_channel(1);
        let mut det = URLDriver::new("URL_LIST_ZERO", 1 << 20, acq_tx).unwrap();
        let acquire = det.ad.params.acquire;
        let mut user = AsynUser::new(acquire).with_addr(1);
        assert!(det.write_int32(&mut user, 1).is_ok());
        assert_eq!(det.ad.port_base.get_int32_param(acquire, 0).unwrap(), 1);
        assert!(matches!(acq_rx.try_recv(), Ok(AcqCommand::Start)));
    }

    /// URLDriver.cpp:327-330 prints asynPortDriver::writeInt32's
    /// asynParamWrongType for an int written to a float param.
    #[test]
    fn a_refused_write_prints_the_param_librarys_status() {
        use epics_rs::asyn::services::PortServices;
        use epics_rs::asyn::trace::TraceFile;
        use epics_rs::asyn::user::UserTrace;
        let port = "URL_STATUS_CODE";
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let mut det = URLDriver::new(port, 1 << 20, acq_tx).unwrap();
        let manager = PortServices::global().trace().clone();
        let log = std::env::temp_dir().join(format!("url-status-{}.log", std::process::id()));
        let file = std::fs::File::create(&log).unwrap();
        manager.set_trace_file(
            Some(port),
            TraceFile::File(Arc::new(std::sync::Mutex::new(file))),
        );
        let reason = det.ad.params.acquire_time;
        let mut user = AsynUser::new(reason);
        user.trace = Some(UserTrace {
            manager,
            port: port.into(),
        });
        assert!(det.write_int32(&mut user, 1).is_err());
        let text = std::fs::read_to_string(&log).unwrap();
        let _ = std::fs::remove_file(&log);
        assert!(
            text.contains(&format!(
                "URLDriver:writeInt32 error, status=8 function={reason}, value=1"
            )),
            "{text}"
        );
    }

    #[test]
    fn a_counter_written_during_acquisition_is_where_the_next_frame_counts_from() {
        use epics_rs::ad_core::driver::ImageMode;
        use epics_rs::ad_core::plugin::channel::ndarray_channel;
        use epics_rs::asyn::param::ParamValue;
        use epics_rs::asyn::registry::claim_port;
        use epics_rs::asyn::request::ParamSetValue;

        let dir = std::env::temp_dir().join(format!("url-counter-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let png = dir.join("frame.png");
        image::DynamicImage::ImageLuma8(image::GrayImage::new(2, 2))
            .save(&png)
            .unwrap();

        let rt = create_url_detector(&claim_port("URL_COUNTER").unwrap(), 1 << 20).unwrap();
        let (tx, mut rx) = ndarray_channel("URL_COUNTER_SINK", 8);
        rt.connect_downstream(tx);
        let (h, ad) = (rt.port_handle(), rt.ad_params);
        h.set_params_and_notify_blocking(
            0,
            vec![
                ParamSetValue::new(
                    rt.url_params.url_name,
                    0,
                    ParamValue::Octet(format!("file://{}", png.display()).into_bytes().into()),
                ),
                ParamSetValue::new(ad.base.array_callbacks, 0, ParamValue::Int32(1)),
                ParamSetValue::new(
                    ad.image_mode,
                    0,
                    ParamValue::Int32(ImageMode::Continuous as i32),
                ),
                ParamSetValue::new(ad.acquire_period, 0, ParamValue::Float64(0.2)),
            ],
        )
        .unwrap();

        h.write_int32_blocking(ad.acquire, 0, 1).unwrap();
        let first = rx.blocking_recv().expect("first frame").unique_id;
        h.write_int32_blocking(ad.base.array_counter, 0, 100)
            .unwrap();
        let mut next = rx.blocking_recv().expect("next frame").unique_id;
        // A frame already past its counter read when the write landed.
        if next == first + 1 {
            next = rx.blocking_recv().expect("next frame").unique_id;
        }
        h.write_int32_blocking(ad.acquire, 0, 0).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(next, 101);
        std::mem::forget(rt);
    }

    /// C `getAttributes` before the callbacks, after NDArrayCounter was
    /// stored (URLDriver.cpp:236-247); readImage's ColorMode stays.
    #[test]
    fn a_frame_carries_the_attributes_file_set() {
        use epics_rs::ad_core::attributes::NDAttrValue;
        use epics_rs::ad_core::driver::ImageMode;
        use epics_rs::ad_core::plugin::channel::ndarray_channel;
        use epics_rs::asyn::param::ParamValue;
        use epics_rs::asyn::registry::claim_port;
        use epics_rs::asyn::request::{ParamSetValue, RequestOp};

        let dir = std::env::temp_dir().join(format!("url-attrs-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let png = dir.join("frame.png");
        image::DynamicImage::ImageLuma8(image::GrayImage::new(2, 2))
            .save(&png)
            .unwrap();

        let rt = create_url_detector(&claim_port("URL_ATTRS").unwrap(), 1 << 20).unwrap();
        let (tx, mut rx) = ndarray_channel("URL_ATTRS_SINK", 8);
        rt.connect_downstream(tx);
        let (h, ad) = (rt.port_handle(), rt.ad_params);
        h.set_params_and_notify_blocking(
            0,
            vec![
                ParamSetValue::new(
                    rt.url_params.url_name,
                    0,
                    ParamValue::Octet(format!("file://{}", png.display()).into_bytes().into()),
                ),
                ParamSetValue::new(ad.base.array_callbacks, 0, ParamValue::Int32(1)),
                ParamSetValue::new(
                    ad.image_mode,
                    0,
                    ParamValue::Int32(ImageMode::Single as i32),
                ),
            ],
        )
        .unwrap();
        let owner = rt.pool().owner().clone();
        owner
            .attributes()
            .lock()
            .functions
            .register("tag", |p: &str| NDAttrValue::String(format!("tag:{p}")));
        let xml = r#"<Attributes>
            <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
            <Attribute name="Pv" type="EPICS_PV" source="URL:ATTRS:PV" dbrtype="DBR_DOUBLE"/>
            <Attribute name="Fn" type="FUNCTION" source="tag" param="x"/>
        </Attributes>"#;
        h.submit_blocking(
            RequestOp::OctetWrite {
                data: xml.as_bytes().to_vec(),
            },
            AsynUser::new(ad.base.attributes_file).with_addr(0),
        )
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

        h.write_int32_blocking(ad.acquire, 0, 1).unwrap();
        let frame = rx.blocking_recv().expect("frame");
        let _ = std::fs::remove_dir_all(&dir);
        let value = |name| frame.attributes.get(name).map(|a| a.value.clone());
        assert_eq!(value("Counter"), Some(NDAttrValue::Int32(frame.unique_id)));
        assert_eq!(frame.unique_id, 1);
        assert_eq!(value("Pv"), Some(NDAttrValue::Float64(2.5)));
        assert_eq!(value("Fn"), Some(NDAttrValue::String("tag:x".into())));
        assert!(value("ColorMode").is_some());
        std::mem::forget(rt);
    }

    #[test]
    fn wait_for_plugins_holds_acquire_busy_until_the_frame_is_released() {
        use epics_rs::ad_core::driver::ImageMode;
        use epics_rs::ad_core::plugin::channel::ndarray_channel;
        use epics_rs::asyn::param::ParamValue;
        use epics_rs::asyn::registry::claim_port;
        use epics_rs::asyn::request::ParamSetValue;
        use std::time::{Duration, Instant};

        let dir = std::env::temp_dir().join(format!("url-busy-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let png = dir.join("frame.png");
        image::DynamicImage::ImageLuma8(image::GrayImage::new(2, 2))
            .save(&png)
            .unwrap();

        let rt = create_url_detector(&claim_port("URL_BUSY").unwrap(), 1 << 20).unwrap();
        let (tx, mut rx) = ndarray_channel("URL_BUSY_SINK", 8);
        rt.connect_downstream(tx);
        let (h, ad) = (rt.port_handle(), rt.ad_params);
        h.set_params_and_notify_blocking(
            0,
            vec![
                ParamSetValue::new(
                    rt.url_params.url_name,
                    0,
                    ParamValue::Octet(format!("file://{}", png.display()).into_bytes().into()),
                ),
                ParamSetValue::new(ad.base.array_callbacks, 0, ParamValue::Int32(1)),
                ParamSetValue::new(ad.base.wait_for_plugins, 0, ParamValue::Int32(1)),
                ParamSetValue::new(
                    ad.image_mode,
                    0,
                    ParamValue::Int32(ImageMode::Single as i32),
                ),
            ],
        )
        .unwrap();

        let read = |reason| h.read_int32_blocking(reason, 0).unwrap();
        let wait_for = |reason, value| {
            let deadline = Instant::now() + Duration::from_secs(10);
            while read(reason) != value {
                assert!(
                    Instant::now() < deadline,
                    "param {reason} never became {value}"
                );
                std::thread::sleep(Duration::from_millis(10));
            }
        };
        h.write_int32_blocking(ad.acquire, 0, 1).unwrap();
        wait_for(ad.acquire, 0);
        // Idle is the task's last store of the acquisition.
        wait_for(ad.status, ADStatus::Idle as i32);
        assert_eq!(read(ad.acquire_busy), 1, "busy cleared with a frame queued");
        drop(rx.blocking_recv().expect("frame"));
        wait_for(ad.acquire_busy, 0);
        let _ = std::fs::remove_dir_all(&dir);
        std::mem::forget(rt);
    }

    /// C's readImage releases pArrays[0] and reads the next image into it
    /// under the driver lock, which URLTask holds through the stamps and
    /// callbacks (URLDriver.cpp:132-137, :220-252), so free-running, a reader
    /// never finds the slot empty once the first image is there.
    #[test]
    fn a_free_running_acquisition_never_leaves_parrays0_empty() {
        use epics_rs::ad_core::driver::ImageMode;
        use epics_rs::asyn::param::ParamValue;
        use epics_rs::asyn::registry::claim_port;
        use epics_rs::asyn::request::ParamSetValue;
        use std::time::{Duration, Instant};

        let dir = std::env::temp_dir().join(format!("url-slot-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let png = dir.join("frame.png");
        image::DynamicImage::ImageLuma8(image::GrayImage::new(2, 2))
            .save(&png)
            .unwrap();

        let rt = create_url_detector(&claim_port("URL_SLOT_FREE").unwrap(), 1 << 20).unwrap();
        let (h, ad) = (rt.port_handle(), rt.ad_params);
        h.set_params_and_notify_blocking(
            0,
            vec![
                ParamSetValue::new(
                    rt.url_params.url_name,
                    0,
                    ParamValue::Octet(format!("file://{}", png.display()).into_bytes().into()),
                ),
                ParamSetValue::new(ad.base.array_callbacks, 0, ParamValue::Int32(0)),
                ParamSetValue::new(
                    ad.image_mode,
                    0,
                    ParamValue::Int32(ImageMode::Continuous as i32),
                ),
                ParamSetValue::new(ad.acquire_period, 0, ParamValue::Float64(0.0)),
            ],
        )
        .unwrap();

        h.write_int32_blocking(ad.acquire, 0, 1).unwrap();
        let owner = rt.pool().owner().clone();
        let deadline = Instant::now() + Duration::from_secs(60);
        while owner.array(0).is_none() {
            assert!(Instant::now() < deadline, "no image");
            std::thread::yield_now();
        }
        let first = h.read_int32_blocking(ad.base.array_counter, 0).unwrap();
        let (mut samples, mut empty) = (0u32, 0u32);
        while h.read_int32_blocking(ad.base.array_counter, 0).unwrap() < first + 3 {
            assert!(Instant::now() < deadline, "no third image");
            for _ in 0..100 {
                samples += 1;
                empty += u32::from(owner.array(0).is_none());
                std::thread::yield_now();
            }
        }
        h.write_int32_blocking(ad.acquire, 0, 0).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(
            empty, 0,
            "{empty} of {samples} samples found pArrays[0] empty"
        );
        std::mem::forget(rt);
    }

    /// C keeps the last image in pArrays[0] until the next alloc
    /// (URLDriver.cpp:132-134), published or not.
    #[test]
    fn the_last_image_stays_charged_after_the_acquisition() {
        use epics_rs::ad_core::driver::ImageMode;
        use epics_rs::asyn::param::ParamValue;
        use epics_rs::asyn::registry::claim_port;
        use epics_rs::asyn::request::ParamSetValue;
        use std::time::{Duration, Instant};

        let dir = std::env::temp_dir().join(format!("url-last-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let png = dir.join("frame.png");
        image::DynamicImage::ImageLuma8(image::GrayImage::new(2, 2))
            .save(&png)
            .unwrap();

        let rt = create_url_detector(&claim_port("URL_LAST").unwrap(), 1 << 20).unwrap();
        let (h, ad) = (rt.port_handle(), rt.ad_params);
        h.set_params_and_notify_blocking(
            0,
            vec![
                ParamSetValue::new(
                    rt.url_params.url_name,
                    0,
                    ParamValue::Octet(format!("file://{}", png.display()).into_bytes().into()),
                ),
                ParamSetValue::new(ad.base.array_callbacks, 0, ParamValue::Int32(0)),
                ParamSetValue::new(
                    ad.image_mode,
                    0,
                    ParamValue::Int32(ImageMode::Single as i32),
                ),
            ],
        )
        .unwrap();

        h.write_int32_blocking(ad.acquire, 0, 1).unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        while h.read_int32_blocking(ad.base.array_counter, 0).unwrap() != 1
            || h.read_int32_blocking(ad.status, 0).unwrap() != ADStatus::Idle as i32
        {
            assert!(Instant::now() < deadline, "no image");
            std::thread::sleep(Duration::from_millis(10));
        }
        let _ = std::fs::remove_dir_all(&dir);
        let pool = rt.pool();
        assert_eq!(pool.num_alloc_buffers() - pool.num_free_buffers(), 1);

        // pArrays[0] is preAllocateBuffers' template (asynNDArrayDriver.cpp:717-726).
        let p = &ad.base;
        h.write_int32_blocking(p.pool_num_pre_alloc_buffers, 0, 2)
            .unwrap();
        let free = pool.num_free_buffers();
        h.write_int32_blocking(p.pool_pre_alloc, 0, 1).unwrap();
        assert_eq!(pool.num_free_buffers(), free + 2);
        std::mem::forget(rt);
    }
}
