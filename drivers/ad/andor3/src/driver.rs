//! Port of ADAndor3 `andor3.cpp` (master 8d250fd): Andor sCMOS cameras (Zyla, Neo,
//! iStar) through version 3 of the Andor SDK.
//!
//! The port actor owns the camera, its frame buffers and the acquisition
//! state. The image task waits for frames and hands each to the actor; the
//! service task drains SDK feature callbacks and polls the temperature.
//! Neither writes a parameter itself.

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::param::{EnumEntry, ParamType};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase};
use asyn_rs::trace::TraceMask;
use asyn_rs::user::AsynUser;

use ad_core_rs::driver::{ADDriver, ADDriverBase, ADStatus, undefined_as_zero};
use ad_core_rs::ndarray::{NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::DriverArray;
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use ad_core_rs::runtime as rt;
use ad_core_rs::timestamp::EpicsTimestamp;
use epics_libcom_rs::cfmt::CFloat;

use crate::frame::{Encoding, Geometry};
use crate::sdk::{AtError, AtResult, BufferSet, Camera, FeatureSignals, Handle, Library, Seam};
use crate::task::NotWaiting;

const DRIVER_NAME: &str = "andor3";

/// C `maxFrames` of 0.
const DEFAULT_MAX_FRAMES: usize = 10;

/// `AOIBinning` index to binning factor.
const BIN_VALUES: [i32; 5] = [1, 2, 3, 4, 8];

/// The IOC's exit status when its camera is lost.
const LOST_EXIT_STATUS: i32 = 1;

/// asyn's enum interface carries 16 choices, an mbbo's worth.
const MAX_ENUM_CHOICES: i32 = 16;

#[derive(Clone, Copy, Debug)]
pub struct Andor3Params {
    pub frame_rate: usize,
    pub pixel_encoding: usize,
    pub full_aoi_control: usize,
    pub binning: usize,
    pub shutter_mode: usize,
    pub software_trigger: usize,
    pub sensor_cooling: usize,
    pub temp_control: usize,
    pub temp_status: usize,
    pub serial_number: usize,
    pub firmware_version: usize,
    pub software_version: usize,
    pub controller_id: usize,
    pub overlap: usize,
    pub readout_rate: usize,
    pub readout_time: usize,
    pub transfer_rate: usize,
    pub preamp_gain: usize,
    pub noise_filter: usize,
    pub fan_speed: usize,
    pub gate_mode: usize,
    pub insertion_delay: usize,
    pub mcp_gain: usize,
    pub mcp_intelligate: usize,
}

impl Andor3Params {
    fn create(base: &mut PortDriverBase) -> AsynResult<Self> {
        use ParamType::{Float64, Int32, Octet};
        Ok(Self {
            frame_rate: base.create_param("A3_FRAME_RATE", Float64)?,
            pixel_encoding: base.create_param("A3_PIXEL_ENCODING", Int32)?,
            full_aoi_control: base.create_param("A3_FULL_AOI_CONTROL", Int32)?,
            binning: base.create_param("A3_BINNING", Int32)?,
            shutter_mode: base.create_param("A3_SHUTTER_MODE", Int32)?,
            software_trigger: base.create_param("A3_SOFTWARE_TRIGGER", Int32)?,
            sensor_cooling: base.create_param("A3_SENSOR_COOLING", Int32)?,
            temp_control: base.create_param("A3_TEMP_CONTROL", Int32)?,
            temp_status: base.create_param("A3_TEMP_STATUS", Int32)?,
            serial_number: base.create_param("A3_SERIAL_NUMBER", Octet)?,
            firmware_version: base.create_param("A3_FIRMWARE_VERSION", Octet)?,
            software_version: base.create_param("A3_SOFTWARE_VERSION", Octet)?,
            controller_id: base.create_param("A3_CONTROLLER_ID", Octet)?,
            overlap: base.create_param("A3_OVERLAP", Int32)?,
            readout_rate: base.create_param("A3_READOUT_RATE", Int32)?,
            readout_time: base.create_param("A3_READOUT_TIME", Float64)?,
            transfer_rate: base.create_param("A3_TRANSFER_RATE", Float64)?,
            preamp_gain: base.create_param("A3_PREAMP_GAIN", Int32)?,
            noise_filter: base.create_param("A3_NOISE_FILTER", Int32)?,
            fan_speed: base.create_param("A3_FAN_SPEED", Int32)?,
            gate_mode: base.create_param("A3_GATE_MODE", Int32)?,
            insertion_delay: base.create_param("A3_INSERTION_DELAY", Int32)?,
            mcp_gain: base.create_param("A3_MCP_GAIN", Int32)?,
            mcp_intelligate: base.create_param("A3_MCP_INTELLIGATE", Int32)?,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Int,
    Float,
    Bool,
    Enum,
    Str,
    /// SoftwareTrigger, the only command a write sends.
    Trigger,
}

/// Where a feature's value goes when the SDK calls it back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sink {
    /// Mirrored into the parameter.
    Param(usize),
    /// One input to ADStatus; the driver's own faults are the other.
    Acquiring,
    /// Watched for the camera's loss.
    Present,
    /// Written, never read back.
    Unbound,
}

/// C `featureInfo`: one SDK feature and where its value goes.
struct Feature {
    name: &'static str,
    kind: Kind,
    sink: Sink,
    implemented: bool,
}

/// What the port asks of the camera: Acquire, and the IOC's exit. The image
/// task's steps bring the camera there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Wanted {
    Idle,
    /// The `n`th Acquire 1 since the IOC started.
    Run(u64),
    Exit,
}

/// An acquisition the camera was started for and not stopped since.
#[derive(Clone, Copy, Debug)]
struct Run {
    /// The request it was started for, `Wanted::Run(id)`.
    id: u64,
    /// None when the pixel encoding has no NDArray layout here: frames are
    /// counted but not published.
    geometry: Option<Geometry>,
    /// `CycleMode` is Fixed: the run ends after this many images, NumImages
    /// at its start, which is what the camera's FrameCount was set from.
    images: Option<i32>,
}

/// The camera the port drives. The port runs only with it: it is opened on
/// the port before the port is published, and its loss ends the IOC.
enum Link {
    /// Opened, its features being registered, on a port running but not yet
    /// published: open_camera, not lose(), deals with its loss.
    Opening(Camera),
    Open(Camera),
    /// Reported gone, and the IOC's exit requested. Its handle may be inside
    /// AT_WaitBuffer, so the image task's next step closes it.
    Lost(Camera),
    /// Lost, and closed by the image task.
    Gone,
    Closed,
}

impl Link {
    /// The camera the image task may still have to stop, lost or not.
    fn held(&mut self) -> Option<&mut Camera> {
        match self {
            Link::Opening(camera) | Link::Open(camera) | Link::Lost(camera) => Some(camera),
            Link::Gone | Link::Closed => None,
        }
    }

    /// The camera the port may still call.
    fn open(&mut self) -> Option<&mut Camera> {
        match self {
            Link::Opening(camera) | Link::Open(camera) => Some(camera),
            _ => None,
        }
    }

    fn buffers(&self) -> Option<&BufferSet> {
        match self {
            Link::Opening(camera) | Link::Open(camera) | Link::Lost(camera) => camera.buffers(),
            Link::Gone | Link::Closed => None,
        }
    }

    fn close(&mut self, after: Link, q: &NotWaiting) {
        if let Link::Opening(camera) | Link::Open(camera) | Link::Lost(camera) =
            std::mem::replace(self, after)
        {
            camera.close(q);
        }
    }

    /// Open becomes Lost; false when no camera was open.
    fn lose(&mut self) -> bool {
        match std::mem::replace(self, Link::Closed) {
            Link::Open(camera) => {
                *self = Link::Lost(camera);
                true
            }
            other => {
                *self = other;
                false
            }
        }
    }
}

/// What the image task does next, as the actor decides it.
pub(crate) enum Next {
    /// No acquisition: wait for the driver's wake.
    Idle,
    /// Wait for a buffer of run `run`.
    Wait {
        handle: Handle,
        run: u64,
    },
    /// Publish a frame of run `run`; `last` when the run ends with it, at
    /// its Fixed length, with the camera lost or with no buffer left queued.
    Publish {
        array: Option<Box<DriverArray>>,
        handle: Handle,
        run: u64,
        last: bool,
    },
    Exit,
}

pub struct Andor3 {
    pub ad: ADDriverBase,
    pub params: Andor3Params,
    features: Vec<Feature>,
    signals: Arc<FeatureSignals>,
    image_wake: rt::CommandSender<()>,
    max_frames: usize,
    wanted: Wanted,
    requests: u64,
    /// Written only by the image task's steps.
    started: Option<Run>,
    /// The camera was lost, or the driver ended an acquisition, and no
    /// Acquire 1 has come since: ADStatus is Error.
    fault: bool,
    /// The open camera's CameraAcquiring, as last read.
    acquiring: bool,
    /// The next SDK call of this name fails with this error: unmade through
    /// `sdk`, in place of its result in `stop_camera`.
    #[cfg(test)]
    pub(crate) fail_next_call: Option<(&'static str, AtError)>,
    /// The service task's next turn panics, on the actor thread.
    #[cfg(test)]
    pub(crate) panic_in_service: bool,
    serial: String,
    seam: Seam,
    link: Link,
}

fn sdk_error(what: &str, e: AtError) -> AsynError {
    AsynError::Status {
        status: AsynStatus::Error,
        message: format!("{what}: {e}"),
    }
}

impl Andor3 {
    pub(crate) fn new(
        port_name: &str,
        camera_serial: &str,
        max_memory: usize,
        max_frames: usize,
        image_wake: rt::CommandSender<()>,
        feature_wake: rt::CommandSender<()>,
        seam: Seam,
    ) -> AsynResult<Self> {
        let mut ad = ADDriverBase::new(
            port_name,
            1,
            max_memory,
            ASYN_CANBLOCK,
            InterfaceMask::ENUM,
            InterfaceMask::ENUM,
        )?;
        let params = Andor3Params::create(&mut ad.port_base)?;

        let base = &mut ad.port_base;
        let nd = ad.params.base;
        base.set_int32_param(nd.data_type, 0, NDDataType::UInt16 as i32)?;
        base.set_int32_param(nd.color_mode, 0, 0)?;
        base.set_int32_param(nd.array_size_z, 0, 0)?;
        base.set_string_param(ad.params.string_to_server, 0, "<not used by driver>")?;
        base.set_string_param(ad.params.string_from_server, 0, "<not used by driver>")?;

        let features = feature_table(&ad, &params);
        Ok(Self {
            ad,
            params,
            features,
            signals: Arc::new(FeatureSignals {
                changed: AtomicU64::new(0),
                wake: feature_wake,
            }),
            image_wake,
            max_frames: if max_frames == 0 {
                DEFAULT_MAX_FRAMES
            } else {
                max_frames
            },
            wanted: Wanted::Idle,
            requests: 0,
            started: None,
            fault: false,
            acquiring: false,
            #[cfg(test)]
            fail_next_call: None,
            #[cfg(test)]
            panic_in_service: false,
            serial: camera_serial.to_string(),
            seam,
            link: Link::Closed,
        })
    }

    fn trace_error(&self, args: std::fmt::Arguments<'_>) {
        #[cfg(test)]
        self.seam.faults.traced.lock().push(args.to_string());
        self.ad.port_base.trace_print(TraceMask::ERROR, args);
    }

    /// The camera whose features the port reads and writes.
    fn handle(&self) -> Option<Handle> {
        match &self.link {
            Link::Opening(camera) | Link::Open(camera) => Some(camera.handle()),
            _ => None,
        }
    }

    /// The camera, for a write from the port.
    fn writable(&self) -> AsynResult<Handle> {
        self.usable().map_err(|refused| AsynError::Status {
            status: AsynStatus::Error,
            message: refused.to_string(),
        })
    }

    /// The camera the port uses, or why it no longer does: from its loss,
    /// or the start of the shutdown, on.
    fn usable(&self) -> Result<Handle, &'static str> {
        match &self.link {
            Link::Lost(_) | Link::Gone => Err("camera lost"),
            _ if self.wanted == Wanted::Exit => Err("camera closed"),
            Link::Opening(camera) | Link::Open(camera) => Ok(camera.handle()),
            Link::Closed => Err("camera closed"),
        }
    }

    fn slot_of_param(&self, param: usize) -> Option<usize> {
        self.features
            .iter()
            .position(|f| f.sink == Sink::Param(param))
    }

    fn slot_named(&self, name: &str) -> usize {
        self.features
            .iter()
            .position(|f| f.name == name)
            .expect("feature in the table")
    }

    /// C `connectCamera` and the feature registration after it, before the
    /// port is published. C returns from its constructor half-built when this
    /// fails (andor3.cpp:1438-1444); here the port is shut down unpublished.
    pub(crate) fn open_camera(&mut self, q: &NotWaiting) -> Result<(), String> {
        let library =
            Library::acquire().map_err(|e| format!("Andor Library initialization failed ({e})"))?;
        match library.software_version() {
            Ok(v) => {
                let param = self.params.software_version;
                let _ = self.ad.port_base.set_string_param(param, 0, v);
            }
            Err(e) => self.trace_error(format_args!(
                "{DRIVER_NAME}:andor3: unable to get SDK SoftwareVersion ({e})\n"
            )),
        }
        let camera = Camera::open(library, &self.serial, q)
            .map_err(|e| format!("camera connection failed ({e})"))?;
        self.link = Link::Opening(camera);
        self.attach();
        // The CameraPresent callback inside registration found it gone.
        if let Some(reason) = self.handle().and_then(|h| self.gone(h)) {
            self.close(q);
            return Err(reason);
        }
        if let Link::Opening(camera) = std::mem::replace(&mut self.link, Link::Closed) {
            self.link = Link::Open(camera);
        }
        Ok(())
    }

    /// C registerFeature for every feature of the camera just opened.
    fn attach(&mut self) {
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        let _ = base.set_string_param(p.status_message, 0, "");
        let _ = base.set_string_param(p.base.manufacturer, 0, "Andor");
        for slot in 0..self.features.len() {
            let name = self.features[slot].name;
            let implemented = self.sdk(name, |c| c.handle().is_implemented(name));
            self.features[slot].implemented = implemented.unwrap_or(false);
        }
        // The SDK calls each callback once from inside its registration,
        // which reads the feature's value in.
        let mut failed = false;
        for slot in 0..self.features.len() {
            let f = &self.features[slot];
            let (name, wanted) = (f.name, f.implemented && f.sink != Sink::Unbound);
            if !wanted {
                continue;
            }
            let signals = self.signals.clone();
            if let Err(e) = self.sdk(name, |c| c.register(name, &signals, 1 << slot)) {
                failed = true;
                self.trace_error(format_args!(
                    "{DRIVER_NAME}:registerFeature: unable to register feature {name} ({e})\n"
                ));
            }
        }
        if failed {
            let serial = self.link.held().map(|c| c.serial().to_owned());
            self.trace_error(format_args!(
                "{DRIVER_NAME}:andor3: failed to register all features for camera {}\n",
                serial.unwrap_or_default()
            ));
        }
        #[cfg(test)]
        if self.seam.faults.present_registered.load(Ordering::Acquire) {
            self.call_back("CameraPresent");
        }
        self.drain_changes();
        let _ = self.read_acquiring();
    }

    /// CameraPresent called back.
    fn check_present(&mut self) {
        if let Some(reason) = self.handle().and_then(|h| self.gone(h)) {
            self.lose(reason);
        }
    }

    /// Why the camera says it is gone, if it does: CameraPresent reads
    /// false, or its read fails with AT_ERR_CONNECTION. Other read errors,
    /// NOTIMPLEMENTED among them, say nothing of it.
    fn gone(&self, h: Handle) -> Option<String> {
        match self.seam.present(h) {
            Ok(false) => Some("camera disconnected".to_string()),
            Err(e @ AtError::CONNECTION) => {
                Some(format!("camera disconnected (CameraPresent: {e})"))
            }
            Ok(true) | Err(_) => None,
        }
    }

    /// Every SDK call the port makes on its camera, or result the image
    /// task hands it, but for the stop and close that end the camera: made
    /// only while the camera is open (NOTIMPLEMENTED after, as for a feature
    /// it lacks), and its error classified by `sdk_failed`.
    pub(crate) fn sdk<T>(
        &mut self,
        call: &str,
        f: impl FnOnce(&mut Camera) -> AtResult<T>,
    ) -> AtResult<T> {
        #[cfg(test)]
        if self.link.open().is_some()
            && let Some(e) = self.injected(call)
        {
            self.sdk_failed(call, e);
            return Err(e);
        }
        let Some(camera) = self.link.open() else {
            return Err(AtError::NOTIMPLEMENTED);
        };
        let r = f(camera);
        if let Err(e) = r {
            self.sdk_failed(call, e);
        }
        r
    }

    #[cfg(test)]
    fn injected(&mut self, call: &str) -> Option<AtError> {
        match self.fail_next_call {
            Some((name, e)) if name == call => {
                self.fail_next_call = None;
                Some(e)
            }
            _ => None,
        }
    }

    /// An SDK error, lost by the same rule on every path: AT_ERR_CONNECTION
    /// says the camera is gone, and after AT_ERR_COMM CameraPresent says
    /// whether it is.
    fn sdk_failed(&mut self, call: &str, e: AtError) {
        let gone = match e {
            AtError::CONNECTION => Some(format!("camera disconnected ({call}: {e})")),
            AtError::COMM => self
                .handle()
                .and_then(|h| self.gone(h))
                .map(|gone| format!("{gone} after {call}: {e}")),
            _ => None,
        };
        if let Some(reason) = gone {
            self.lose(reason);
        }
    }

    /// The camera is gone: its acquisition ends through Acquire 0's path,
    /// the image task closes it, and the IOC exits, since it runs only with
    /// its camera.
    fn lose(&mut self, message: String) {
        if !self.link.lose() {
            return;
        }
        self.trace_error(format_args!("{DRIVER_NAME}: {message}; exiting\n"));
        self.request_stop();
        let _ = self.ad.set_acquire(0);
        self.set_fault(message);
        let _ = self.image_wake.try_send(());
        self.seam.exit(LOST_EXIT_STATUS);
    }

    /// Read every feature the SDK reported changed (C `c_getfeature`), here
    /// on the port actor that owns the parameters.
    pub(crate) fn drain_changes(&mut self) {
        let mut changed = self.signals.changed.swap(0, Ordering::AcqRel);
        while changed != 0 {
            let slot = changed.trailing_zeros() as usize;
            changed &= changed - 1;
            match self.features[slot].sink {
                Sink::Present => self.check_present(),
                Sink::Acquiring => {
                    let _ = self.read_acquiring();
                }
                Sink::Param(_) | Sink::Unbound => {
                    let _ = self.get_feature(slot);
                }
            }
        }
    }

    /// C `getFeature`: read the feature into its parameter.
    fn get_feature(&mut self, slot: usize) -> AtResult<()> {
        let (name, kind, sink, implemented) = {
            let f = &self.features[slot];
            (f.name, f.kind, f.sink, f.implemented)
        };
        let param = match sink {
            Sink::Param(param) => Some(param),
            _ => None,
        };
        self.ad.port_base.trace_print(
            TraceMask::IO_DRIVER,
            format_args!("{DRIVER_NAME}:getFeature: entry, feature={name}\n"),
        );
        if !implemented || self.handle().is_none() {
            return Err(AtError::NOTIMPLEMENTED);
        }
        enum Read {
            Int(i64),
            Float(f64),
            Bool(bool),
            Enum(i32),
            Str(String),
            Nothing,
        }
        let read = self.sdk(name, |c| {
            let h = c.handle();
            Ok(match kind {
                Kind::Int => Read::Int(h.get_int(name)?),
                Kind::Float => Read::Float(h.get_float(name)?),
                Kind::Bool => Read::Bool(h.get_bool(name)?),
                Kind::Enum => Read::Enum(h.get_enum_index(name)?),
                Kind::Str => Read::Str(h.get_string(name)?),
                Kind::Trigger => Read::Nothing,
            })
        });
        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        if let (Ok(value), Some(param)) = (&read, param) {
            let _ = match value {
                Read::Int(v) => base.set_int32_param(param, 0, *v as i32),
                Read::Float(v) => base.set_float64_param(param, 0, *v),
                Read::Bool(v) => base.set_int32_param(param, 0, *v as i32),
                Read::Enum(v) => base.set_int32_param(param, 0, *v),
                Read::Str(v) => base.set_string_param(param, 0, v.clone()),
                Read::Nothing => Ok(()),
            };
        }
        if let (Ok(Read::Float(v)), "FrameRate") = (&read, name) {
            let period = if *v != 0.0 { 1.0 / v } else { 0.0 };
            let _ = base.set_float64_param(p.acquire_period, 0, period);
        }
        let read = read.map(drop);
        if read.is_ok() && name.starts_with("AOI") {
            let _ = self.get_aoi();
        }
        if let Err(e) = read {
            self.trace_error(format_args!(
                "{DRIVER_NAME}:getFeature: unable to get feature {name} ({e})\n"
            ));
        }
        let _ = self.ad.port_base.call_param_callbacks(0);
        read
    }

    /// C `setFeature`, with the value to write given rather than staged in
    /// the parameter.
    fn set_feature(&mut self, slot: usize, value: f64) -> AtResult<()> {
        let (name, kind) = (self.features[slot].name, self.features[slot].kind);
        self.ad.port_base.trace_print(
            TraceMask::IO_DRIVER,
            format_args!("{DRIVER_NAME}:setFeature: entry, feature={name}\n"),
        );
        let mut clamped = None;
        let set = format!("{DRIVER_NAME}:setFeature setting {name}");
        let written = self.sdk(name, |c| {
            let h = c.handle();
            match kind {
                Kind::Int => h.int_range(name).and_then(|(min, max)| {
                    let mut v = value as i64;
                    if v < min {
                        clamped = Some(format!("{set} to minimum value {min} (was {v})"));
                        v = min;
                    } else if v > max {
                        clamped = Some(format!("{set} to max value {max} (was {v})"));
                        v = max;
                    }
                    h.set_int(name, v)
                }),
                Kind::Float => h.float_range(name).and_then(|(min, max)| {
                    let mut v = value;
                    if v < min {
                        clamped = Some(format!(
                            "{set} to minimum value {:.6} (was {:.6})",
                            CFloat(min),
                            CFloat(v)
                        ));
                        v = min;
                    } else if v > max {
                        clamped = Some(format!(
                            "{set} to max value {:.6} (was {:.6})",
                            CFloat(max),
                            CFloat(v)
                        ));
                        v = max;
                    }
                    h.set_float(name, v)
                }),
                Kind::Bool => h.set_bool(name, value != 0.0),
                Kind::Enum => h.set_enum_index(name, value as i32),
                Kind::Str => Err(AtError::NOTIMPLEMENTED),
                Kind::Trigger => h.software_trigger(),
            }
        });
        if let Some(text) = clamped {
            self.trace_error(format_args!("{text}\n"));
            // Not in C, which only prints it: a client that watches PVs
            // alone learns its value was not the one set.
            self.notice(text);
        }
        // The SDK called back from inside the write.
        self.drain_changes();
        if let Err(e) = written {
            self.trace_error(format_args!(
                "{DRIVER_NAME}:setFeature: unable to set feature {name} ({e})\n"
            ));
            let _ = self.get_feature(slot);
        }
        written
    }

    /// `set_feature` with the value of the feature's own parameter.
    fn set_feature_from_param(&mut self, param: usize) -> AsynResult<()> {
        let Some(slot) = self.slot_of_param(param) else {
            return Ok(());
        };
        self.writable()?;
        let value = match self.features[slot].kind {
            Kind::Float => self.ad.port_base.get_float64_param(param, 0)?,
            _ => self.ad.port_base.get_int32_param(param, 0)? as f64,
        };
        let name = self.features[slot].name;
        self.set_feature(slot, value)
            .map_err(|e| sdk_error(name, e))
    }

    /// C `getAOI`: the AOI features into ADSizeX/Y, ADMinX/Y, ADBinX/Y and
    /// NDArraySizeX/Y.
    fn get_aoi(&mut self) -> AtResult<()> {
        if self.handle().is_none() {
            return Err(AtError::NOTIMPLEMENTED);
        }
        let int = |d: &mut Self, name| d.sdk(name, |c| c.handle().get_int(name));
        let read = |d: &mut Self| -> AtResult<_> {
            let width = int(d, "AOIWidth")?;
            let left = int(d, "AOILeft")?;
            let height = int(d, "AOIHeight")?;
            let top = int(d, "AOITop")?;
            // C gives up on a camera without AOIBinning (the Andor
            // simulator), so NDArraySizeX/Y never follow its AOI.
            let binning = match d.sdk("AOIBinning", |c| c.handle().get_enum_index("AOIBinning")) {
                Err(AtError::NOTIMPLEMENTED) => 0,
                r => r?,
            };
            // C indexes binValues with whatever the SDK returned.
            let bin = *BIN_VALUES.get(binning as usize).ok_or(AtError(6))? as i64;
            Ok((width, left, height, top, binning, bin))
        };
        let (width, left, height, top, binning, bin) = match read(self) {
            Ok(v) => v,
            Err(e) => {
                self.trace_error(format_args!(
                    "{DRIVER_NAME}:getAOI: error getting values, error={}\n",
                    e.0
                ));
                return Err(e);
            }
        };
        self.ad.port_base.trace_print(
            TraceMask::IO_DRIVER,
            format_args!(
                "{DRIVER_NAME}:getAOI: minX={left}, sizeX={width}, minY={top}, sizeY={height}, binning={binning}\n"
            ),
        );
        let p = self.ad.params;
        let a3 = self.params;
        let base = &mut self.ad.port_base;
        for (param, v) in [
            (p.bin_x, bin),
            (p.bin_y, bin),
            (p.size_x, width * bin),
            (p.min_x, left),
            (p.size_y, height * bin),
            (p.min_y, top),
            (a3.binning, binning as i64),
            (p.base.array_size_x, width),
            (p.base.array_size_y, height),
        ] {
            let _ = base.set_int32_param(param, 0, v as i32);
        }
        Ok(())
    }

    /// C `setAOI`.
    fn set_aoi(&mut self) -> AsynResult<()> {
        self.writable()?;
        let p = self.ad.params;
        let get = |param| self.ad.port_base.get_int32_param(param, 0);
        let (size_x, size_y, binning, min_x, min_y) = (
            get(p.size_x)?,
            get(p.size_y)?,
            get(self.params.binning)?,
            get(p.min_x)?,
            get(p.min_y)?,
        );
        let (max_x, max_y) = (get(p.max_size_x)?, get(p.max_size_y)?);
        let Some(&bin) = usize::try_from(binning)
            .ok()
            .and_then(|i| BIN_VALUES.get(i))
        else {
            let _ = self.get_aoi();
            return Err(sdk_error("AOIBinning", AtError(6)));
        };
        let int = |name: &'static str, v: i32| (name, Some(v as i64), None);
        let en = |v: i32| ("AOIBinning", None, Some(v));
        // The SDK crashes setting an AOI that is not a multiple of the
        // binning, so the AOI goes through 1x1 and a multiple of it first.
        let steps = [
            en(0),
            int("AOILeft", 1),
            int("AOITop", 1),
            int("AOIWidth", max_x / bin * bin),
            int("AOIHeight", max_y / bin * bin),
            en(binning),
            int("AOIWidth", size_x / bin),
            int("AOILeft", min_x),
            int("AOIHeight", size_y / bin),
            int("AOITop", min_y),
        ];
        let mut first = None;
        for (name, int_value, enum_value) in steps {
            let r = self.sdk(name, |c| match (int_value, enum_value) {
                (Some(v), _) => c.handle().set_int(name, v),
                (_, Some(v)) => c.handle().set_enum_index(name, v),
                _ => Ok(()),
            });
            if let Err(e) = r {
                first.get_or_insert((name, e));
            }
            if self.handle().is_none() {
                break;
            }
        }
        self.drain_changes();
        match first {
            Some((name, e)) => {
                // As set_feature: the parameters show the AOI the camera has.
                let _ = self.get_aoi();
                Err(sdk_error(name, e))
            }
            None => Ok(()),
        }
    }

    // ---------------------------------------------------------------
    // Acquisition. The port's writes only say what they want; the camera
    // is started, stopped, flushed and given buffers by the image task's
    // steps, which hold a NotWaiting.
    // ---------------------------------------------------------------

    /// Acquire 1.
    fn request_start(&mut self) -> AsynResult<()> {
        // C resets NumImagesCounter and signals again, which restarts a
        // finished Fixed run and stalls a running one short of its end.
        if let Wanted::Run(_) = self.wanted {
            return Ok(());
        }
        if let Err(e) = self.writable() {
            self.ad.set_acquire(0)?;
            return Err(e);
        }
        let p = self.ad.params;
        self.ad
            .port_base
            .set_int32_param(p.num_images_counter, 0, 0)?;
        self.ad
            .port_base
            .set_string_param(p.status_message, 0, "")?;
        self.fault = false;
        self.publish_status();
        self.ad.set_shutter(true);
        self.requests += 1;
        self.wanted = Wanted::Run(self.requests);
        let _ = self.image_wake.try_send(());
        Ok(())
    }

    /// Acquire 0, from the port or at the end of an acquisition.
    fn request_stop(&mut self) {
        if let Wanted::Run(_) = self.wanted {
            self.wanted = Wanted::Idle;
        }
        self.ad.set_shutter(false);
    }

    /// The image task's step between two waits: bring the camera to what
    /// the port wants.
    pub(crate) fn step(&mut self, q: &NotWaiting) -> Next {
        loop {
            if let Link::Lost(_) = self.link {
                self.close_lost(q);
                continue;
            }
            match (self.wanted, self.started) {
                (Wanted::Run(n), Some(run)) if run.id == n => {
                    let Some(handle) = self.handle() else {
                        return Next::Exit;
                    };
                    return Next::Wait { handle, run: n };
                }
                (_, Some(_)) => self.stop_camera(q),
                (Wanted::Run(n), None) => {
                    if let Err(e) = self.start_run(n, q) {
                        self.fail(e, q);
                    }
                }
                (Wanted::Idle, None) => return Next::Idle,
                (Wanted::Exit, None) => return Next::Exit,
            }
        }
    }

    fn stop_camera(&mut self, q: &NotWaiting) {
        self.started = None;
        let Some(camera) = self.link.held() else {
            return;
        };
        let stopped = camera.handle().stop(q);
        // The SDK requires a flush after a stop, before its buffers are
        // queued again or freed.
        let flushed = camera.flush(q);
        #[cfg(test)]
        let (stopped, flushed) = (
            self.injected("AcquisitionStop").map_or(stopped, Err),
            self.injected("AT_Flush").map_or(flushed, Err),
        );
        for (call, done) in [("AcquisitionStop", stopped), ("AT_Flush", flushed)] {
            if let Err(e) = done {
                self.trace_error(format_args!("{DRIVER_NAME}:imageTask: {call} error: {e}\n"));
                self.sdk_failed(call, e);
            }
        }
        let _ = self.read_acquiring();
    }

    fn close_lost(&mut self, q: &NotWaiting) {
        if self.started.is_some() {
            self.stop_camera(q);
        }
        self.link.close(Link::Gone, q);
    }

    /// Read CameraAcquiring, which C leaves to the SDK's callback (the
    /// simulator never calls it).
    fn read_acquiring(&mut self) -> AtResult<()> {
        let slot = self.slot_named("CameraAcquiring");
        let read = if self.features[slot].implemented {
            let seam = self.seam.clone();
            self.sdk("CameraAcquiring", |c| seam.acquiring(c.handle()))
        } else {
            Err(AtError::NOTIMPLEMENTED)
        };
        match read {
            Ok(v) => self.acquiring = v,
            Err(AtError::NOTIMPLEMENTED) => {}
            Err(e) => self.trace_error(format_args!(
                "{DRIVER_NAME}:getFeature: unable to get feature CameraAcquiring ({e})\n"
            )),
        }
        self.publish_status();
        let _ = self.ad.port_base.call_param_callbacks(0);
        read.map(drop)
    }

    /// The only writer of ADStatus.
    fn publish_status(&mut self) {
        let status = if self.fault {
            ADStatus::Error
        } else if self.acquiring {
            ADStatus::Acquire
        } else {
            ADStatus::Idle
        };
        let _ = self
            .ad
            .port_base
            .set_int32_param(self.ad.params.status, 0, status as i32);
    }

    /// `text` in StatusMessage, unless Status is Error, whose reason stays.
    fn notice(&mut self, text: String) {
        if self.fault {
            return;
        }
        let status_message = self.ad.params.status_message;
        let _ = self.ad.port_base.set_string_param(status_message, 0, text);
    }

    /// Status Error until the next Acquire 1, with `message` in
    /// StatusMessage.
    fn set_fault(&mut self, message: String) {
        self.fault = true;
        self.publish_status();
        let status_message = self.ad.params.status_message;
        let base = &mut self.ad.port_base;
        let _ = base.set_string_param(status_message, 0, message);
        let _ = base.call_param_callbacks(0);
    }

    /// An acquisition ended by the driver: the camera stopped, Acquire 0,
    /// Status Error and the reason in StatusMessage.
    fn fail(&mut self, message: String, q: &NotWaiting) {
        // Lost, by this failure or before it: the loss ended the run.
        if self.handle().is_none() {
            return;
        }
        self.trace_error(format_args!("{DRIVER_NAME}:imageTask: {message}\n"));
        self.request_stop();
        let _ = self.ad.set_acquire(0);
        // Before the stop, whose CameraAcquiring read would post Idle first.
        self.set_fault(message);
        if self.started.is_some() {
            self.stop_camera(q);
        }
    }

    /// C imageTask's start: flush, queue every buffer and AcquisitionStart.
    /// Buffers are sized here from ImageSizeBytes, and only here, with the
    /// camera stopped and flushed.
    fn start_run(&mut self, id: u64, q: &NotWaiting) -> Result<(), String> {
        let unread = |name: &str, e| format!("unable to read {name}: {e}");
        let int = |d: &mut Self, name| {
            d.sdk(name, |c| c.handle().get_int(name))
                .map(|v| v.max(0) as usize)
                .map_err(|e| unread(name, e))
        };
        let text = |d: &mut Self, name| {
            d.sdk(name, |c| c.handle().enum_current(name))
                .map_err(|e| unread(name, e))
        };
        // C falls back to 11059200 bytes, a 16-bit Zyla 5.5 frame, whatever
        // the camera.
        let size = int(self, "ImageSizeBytes")?;
        let (width, height, stride) = (
            int(self, "AOIWidth")?,
            int(self, "AOIHeight")?,
            int(self, "AOIStride")?,
        );
        let (encoding, cycle) = (text(self, "PixelEncoding")?, text(self, "CycleMode")?);
        let images = (cycle == "Fixed").then(|| self.run_length());
        if let Some(images) = images {
            self.set_frame_count(images)?;
        }
        let geometry = match Encoding::from_name(&encoding) {
            Some(encoding) => Some(Geometry {
                width,
                height,
                stride,
                encoding,
            }),
            None => {
                // C allocates the array and publishes it unfilled.
                self.trace_error(format_args!(
                    "{DRIVER_NAME}:imageTask: PixelEncoding {encoding} has no NDArray layout; \
                     frames are counted but not published\n"
                ));
                None
            }
        };

        let max_frames = self.max_frames;
        let _ = self.sdk("AT_Flush", |c| c.flush(q));
        let Some(camera) = self.link.open() else {
            return Err("camera lost".to_string());
        };
        let resized = camera.buffers().map(BufferSet::len_each) != Some(size);
        let buffers = if resized {
            camera.allocate_buffers(max_frames, size, q)
        } else {
            camera.buffers_mut()
        };
        let Some(count) = buffers.map(|b| b.count()) else {
            return Err(format!(
                "unable to allocate {max_frames} frame buffers of {size} bytes"
            ));
        };
        if resized {
            let _ =
                self.ad
                    .port_base
                    .set_int32_param(self.ad.params.base.array_size, 0, size as i32);
        }
        let mut refused = None;
        for i in 0..count {
            let queue = self.sdk("AT_QueueBuffer", |c| {
                c.buffers_mut().expect("allocated above").queue(i, q)
            });
            match queue {
                Ok(()) => {}
                // Its close takes the buffers back.
                Err(_) if self.handle().is_none() => return Err("camera lost".to_string()),
                Err(e) => {
                    self.trace_error(format_args!(
                        "{DRIVER_NAME}:imageTask: AT_QueueBuffer error: {e}\n"
                    ));
                    refused = Some(e);
                }
            }
        }
        // C starts a camera that has no buffer to fill, and waits for frames
        // forever.
        if let Some(starved) = refused.and_then(|e| self.starved(e)) {
            let _ = self.sdk("AT_Flush", |c| c.flush(q));
            return Err(starved);
        }
        // C ignores AcquisitionStart's status and waits forever on a camera
        // that never started.
        if let Err(e) = self.sdk("AcquisitionStart", |c| c.handle().start(q)) {
            let _ = self.sdk("AT_Flush", |c| c.flush(q));
            return Err(format!("AcquisitionStart failed: {e}"));
        }
        self.started = Some(Run {
            id,
            geometry,
            images,
        });
        let _ = self.read_acquiring();
        Ok(())
    }

    /// What AT_WaitBuffer gave the image task, waiting for run `run`.
    pub(crate) fn take_buffer(
        &mut self,
        run: u64,
        waited: AtResult<(usize, usize)>,
        q: &NotWaiting,
    ) -> Next {
        let current = match (self.wanted, self.started) {
            (Wanted::Run(n), Some(r)) if n == run && r.id == run => r,
            // A run being stopped: its buffer goes with the flush, not
            // counted and not queued again.
            _ => return self.step(q),
        };
        match self.sdk("AT_WaitBuffer", |_| waited) {
            Err(AtError::TIMEDOUT) => self.step(q),
            Err(e) => {
                // C logs the error and waits again on the same queue; after
                // an AT_ERR_HARDWARE_OVERFLOW no buffer ever comes back.
                self.fail(format!("AT_WaitBuffer failed: {e}"), q);
                self.step(q)
            }
            Ok((addr, size)) => self.frame(current, addr, size, q),
        }
    }

    /// C imageTask's frame: count it, copy it into an NDArray and queue the
    /// buffer again.
    fn frame(&mut self, run: Run, addr: usize, size: usize, q: &NotWaiting) -> Next {
        let returned = self.link.held().and_then(Camera::buffers_mut);
        let Some(i) = returned.and_then(|b| b.returned(addr)) else {
            self.trace_error(format_args!(
                "{DRIVER_NAME}:imageTask: AT_WaitBuffer returned a buffer not queued here\n"
            ));
            return self.step(q);
        };
        let Some(h) = self.handle() else {
            return self.step(q);
        };

        let p = self.ad.params;
        let base = &mut self.ad.port_base;
        let get = |base: &PortDriverBase, param| undefined_as_zero(base.get_int32_param(param, 0));
        let number = get(base, p.num_images_counter).unwrap_or(0).wrapping_add(1);
        let count = get(base, p.base.array_counter).unwrap_or(0).wrapping_add(1);
        let _ = base.set_int32_param(p.num_images_counter, 0, number);
        let _ = base.set_int32_param(p.base.array_counter, 0, count);
        let _ = base.call_param_callbacks(0);

        let callbacks = get(base, p.base.array_callbacks).unwrap_or(0) != 0;
        let array = match run.geometry {
            Some(g) if callbacks => self.build(g, i, size, count).map(Box::new),
            _ => None,
        };

        let last = run.images.is_some_and(|images| number >= images);
        if !last {
            let queue = self.sdk("AT_QueueBuffer", |c| {
                c.buffers_mut().expect("buffer found above").queue(i, q)
            });
            if let Err(e) = queue {
                self.trace_error(format_args!(
                    "{DRIVER_NAME}:imageTask: AT_QueueBuffer 2: error={e}\n"
                ));
                // C never queues a refused buffer again, and once none is
                // left waits for frames forever (andor3.cpp:337-342).
                if let Some(starved) = self.starved(e) {
                    self.fail(starved, q);
                }
            }
        }
        let _ = self.ad.port_base.call_param_callbacks(0);
        Next::Publish {
            array,
            handle: h,
            run: run.id,
            // Ended by the queue, the camera lost or starved: the image task
            // waits on it no more.
            last: last || self.started.is_none() || self.handle().is_none(),
        }
    }

    /// A run with no buffer left queued, after `e` refused the last, fails:
    /// the camera has nothing to fill.
    fn starved(&self, e: AtError) -> Option<String> {
        let waiting = self.link.buffers().map_or(0, BufferSet::waiting);
        (waiting == 0).then(|| format!("no frame buffer left queued (AT_QueueBuffer: {e})"))
    }

    fn build(&mut self, g: Geometry, i: usize, size: usize, count: i32) -> Option<DriverArray> {
        let data_type = g.encoding.data_type();
        let _ =
            self.ad
                .port_base
                .set_int32_param(self.ad.params.base.data_type, 0, data_type as i32);
        let dims = vec![NDDimension::new(g.width), NDDimension::new(g.height)];
        let mut array = match self.ad.pool.alloc(dims, data_type) {
            Ok(array) => array,
            Err(e) => {
                self.trace_error(format_args!(
                    "{DRIVER_NAME}:imageTask: unable to allocate an NDArray: {e}\n"
                ));
                return None;
            }
        };
        let buffers = self.link.buffers().expect("buffer found by the caller");
        // SAFETY: AT_WaitBuffer returned buffer `i` and it is not queued again
        // until this copy is done.
        let src = unsafe { buffers.bytes(i) };
        let src = &src[..size.min(src.len())];
        let stamp = EpicsTimestamp::from(self.ad.port_base.update_time_stamp());
        let mut out = array.fill();
        let copied = g.copy(src, out.data_mut().as_u8_slice_mut());
        if copied.is_ok() {
            out.set_unique_id(count);
            out.update_time_stamps(stamp);
            self.ad.attach_attributes(out.attributes_mut());
        }
        match copied {
            Ok(()) => Some(array),
            Err(e) => {
                self.trace_error(format_args!("{DRIVER_NAME}:imageTask: {e}\n"));
                None
            }
        }
    }

    /// The end of a run, after its last frame was published.
    pub(crate) fn finish(&mut self, run: u64, q: &NotWaiting) -> Next {
        if self.wanted == Wanted::Run(run) {
            self.request_stop();
            let _ = self.ad.set_acquire(0);
            let _ = self.ad.port_base.call_param_callbacks(0);
        }
        self.step(q)
    }

    /// What the SDK's callback for `name` does.
    #[cfg(test)]
    pub(crate) fn call_back(&self, name: &str) {
        let slot = self.slot_named(name);
        self.signals.changed.fetch_or(1 << slot, Ordering::AcqRel);
        let _ = self.signals.wake.try_send(());
    }

    /// The open camera.
    #[cfg(test)]
    pub(crate) fn camera(&self) -> Option<Handle> {
        self.handle()
    }

    /// The camera was closed, lost or not.
    #[cfg(test)]
    pub(crate) fn camera_closed(&self) -> bool {
        matches!(self.link, Link::Gone | Link::Closed)
    }

    /// The service task's turn: read what the SDK reported changed and, on
    /// `tick`, make C tempTask's once-a-second reads. False once exiting.
    pub(crate) fn service(&mut self, tick: bool) -> bool {
        #[cfg(test)]
        assert!(!self.panic_in_service, "driver code panics");
        if self.wanted == Wanted::Exit {
            return false;
        }
        self.drain_changes();
        if tick && self.handle().is_some() {
            let p = self.ad.params;
            for param in [
                p.temperature_actual,
                self.params.sensor_cooling,
                self.params.temp_status,
            ] {
                let Some(slot) = self.slot_of_param(param) else {
                    continue;
                };
                match self.get_feature(slot) {
                    Ok(()) | Err(AtError::NOTIMPLEMENTED) => {}
                    Err(e) => self.trace_error(format_args!(
                        "{DRIVER_NAME}:tempTask: temperature read error = {e}\n"
                    )),
                }
            }
        }
        true
    }

    /// First half of C `shutdown`: send the tasks home. The image task stops
    /// the camera on its way out.
    pub(crate) fn begin_shutdown(&mut self) {
        self.request_stop();
        self.wanted = Wanted::Exit;
        let _ = self.image_wake.try_send(());
        let _ = self.signals.wake.try_send(());
    }

    /// Second half of C `shutdown`, once both tasks are joined: close the
    /// camera, which frees its buffers and releases its library hold.
    pub(crate) fn close(&mut self, q: &NotWaiting) {
        // Buffers are queued only while a run is started, and its stop
        // flushed them, so this does not flush again as C does.
        if self.started.is_some() {
            self.stop_camera(q);
        }
        self.link.close(Link::Closed, q);
    }

    // ---------------------------------------------------------------
    // asyn writes
    // ---------------------------------------------------------------

    fn write_int32_body(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        let reason = user.reason;
        let p = self.ad.params;
        let a3 = self.params;
        let sdk = |name: &str, r: AtResult<()>| r.map_err(|e| sdk_error(name, e));
        if reason == p.acquire {
            if value != 0 {
                self.request_start()
            } else {
                self.request_stop();
                Ok(())
            }
        } else if reason == p.image_mode || reason == p.trigger_mode {
            self.set_feature_from_param(reason)
        } else if reason == p.num_exposures {
            self.set_feature_from_param(p.num_exposures)
        } else if reason == p.num_images {
            // The next Fixed run's start sets FrameCount from it.
            Ok(())
        } else if [a3.binning, p.min_x, p.size_x, p.min_y, p.size_y].contains(&reason) {
            self.set_aoi()
        } else if reason == p.read_status {
            self.writable()?;
            let status = self.read_acquiring();
            let aoi = self.get_aoi();
            sdk("CameraAcquiring", status).and(sdk("AOI", aoi))
        } else if [
            a3.pixel_encoding,
            a3.sensor_cooling,
            a3.shutter_mode,
            a3.temp_control,
            a3.overlap,
            a3.fan_speed,
            a3.readout_rate,
            a3.preamp_gain,
            a3.noise_filter,
        ]
        .contains(&reason)
        {
            self.set_feature_from_param(reason)
        } else if reason == a3.software_trigger {
            if value == 0 {
                return Ok(());
            }
            let slot = self.slot_named("SoftwareTrigger");
            let fired = self
                .writable()
                .and_then(|_| sdk("SoftwareTrigger", self.set_feature(slot, 1.0)));
            self.ad
                .port_base
                .set_int32_param(a3.software_trigger, 0, 0)?;
            fired
        } else if [
            a3.gate_mode,
            a3.insertion_delay,
            a3.mcp_gain,
            a3.mcp_intelligate,
        ]
        .contains(&reason)
        {
            match self.slot_of_param(reason) {
                Some(slot) if self.features[slot].implemented => {
                    self.set_feature_from_param(reason)
                }
                _ => Ok(()),
            }
        } else if reason < a3.frame_rate {
            ADDriver::ad_write_int32(self, user, value)
        } else {
            Ok(())
        }
    }

    /// The images a Fixed run started now delivers: NumImages, at least 1.
    fn run_length(&self) -> i32 {
        let p = self.ad.params;
        undefined_as_zero(self.ad.port_base.get_int32_param(p.num_images, 0))
            .unwrap_or(0)
            .max(1)
    }

    /// The SDK's FrameCount for a Fixed run of `images`: every frame summed
    /// into them, NumImages × AccumulateCount, written only here. C writes it
    /// on each NumImages write, which the SDK refuses in Continuous mode, and
    /// a Fixed run after it then waits for frames the camera never sends.
    fn set_frame_count(&mut self, images: i32) -> Result<(), String> {
        if !self.features[self.slot_named("FrameCount")].implemented {
            // The run is ended here after `images`, as the SDK asks of a
            // camera without fixed-length series.
            return Ok(());
        }
        // C multiplies by NumExposures, which the camera may have refused or
        // not have.
        let seam = self.seam.clone();
        let accumulated = match self.sdk("AccumulateCount", |c| seam.accumulate_count(c.handle())) {
            Ok(n) => n.max(1),
            Err(AtError::NOTIMPLEMENTED) => 1,
            Err(e) => return Err(format!("unable to read AccumulateCount: {e}")),
        };
        let frames = i64::from(images) * accumulated;
        // Exact, not clamped: fewer frames than counted on would never end
        // the run.
        self.sdk("FrameCount", |c| c.handle().set_int("FrameCount", frames))
            .map_err(|e| format!("unable to set FrameCount to {frames}: {e}"))
    }

    fn write_float64_body(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        let reason = user.reason;
        let p = self.ad.params;
        let a3 = self.params;
        if reason == p.temperature || reason == p.acquire_time || reason == a3.frame_rate {
            self.set_feature_from_param(reason)
        } else if reason == p.acquire_period {
            let rate = if value != 0.0 { 1.0 / value } else { 0.0 };
            self.ad
                .port_base
                .set_float64_param(a3.frame_rate, 0, rate)?;
            self.set_feature_from_param(a3.frame_rate)
        } else if reason < a3.frame_rate {
            self.ad.port_base.write_float64_param(user, value)
        } else {
            Ok(())
        }
    }

    fn write_tail(
        &self,
        user: &AsynUser,
        what: &str,
        status: &AsynResult<()>,
        value: &dyn std::fmt::Display,
    ) {
        let reason = user.reason;
        let name = self.ad.port_base.params.param_name(reason).unwrap_or("");
        match status {
            Err(e) => user.print(
                TraceMask::ERROR,
                file!(),
                line!(),
                format_args!(
                    "{DRIVER_NAME}:{what}: error, status={} param={name}({reason}) value={value}\n",
                    e.c_status_code()
                ),
            ),
            Ok(()) => user.print(
                TraceMask::IO_DRIVER,
                file!(),
                line!(),
                format_args!("{DRIVER_NAME}:{what}: param={name}({reason}) value={value}\n"),
            ),
        }
    }

    /// The table C `readEnum` gives the record of the feature in `slot`;
    /// None when the record keeps its own strings.
    fn enum_table(&mut self, slot: usize) -> Option<Vec<EnumEntry>> {
        self.handle()?;
        let f = &self.features[slot];
        let entry = |string: &str, value| EnumEntry {
            string: string.to_string(),
            value,
            severity: 0,
        };
        if !f.implemented {
            return Some(if f.kind == Kind::Bool {
                vec![entry("N.A. 0", 0), entry("N.A. 1", 1)]
            } else {
                vec![entry("N.A.", 0)]
            });
        }
        if f.kind != Kind::Enum {
            return None;
        }
        let name = f.name;
        let mut status = Ok(());
        let count = self.sdk(name, |c| c.handle().enum_count(name));
        let mut entries = Vec::new();
        for i in 0..(*count.as_ref().unwrap_or(&0)).min(MAX_ENUM_CHOICES) {
            let read = self.sdk(name, |c| {
                let h = c.handle();
                match h.enum_index_implemented(name, i)? {
                    true => h.enum_string(name, i).map(Some),
                    false => Ok(None),
                }
            });
            match read {
                Ok(Some(s)) => entries.push(entry(&s, i)),
                Ok(None) => {}
                Err(e) => status = Err(e),
            }
            if self.handle().is_none() {
                break;
            }
        }
        if let Err(e) = count.and(status) {
            self.trace_error(format_args!(
                "{DRIVER_NAME}:readEnum: error calling AT enum functions, status={e}\n"
            ));
        }
        Some(entries)
    }

    fn report_feature(&self, out: &mut dyn std::fmt::Write, slot: usize) {
        let f = &self.features[slot];
        let name = f.name;
        let Some(h) = self.handle() else {
            return;
        };
        if !f.implemented {
            let _ = writeln!(out, "  {name}: not implemented");
            return;
        }
        let mut status = Ok(());
        let mut keep = |r: AtResult<()>| {
            if status.is_ok() {
                status = r;
            }
        };
        match f.kind {
            Kind::Int => {
                let v = h.get_int(name);
                let range = h.int_range(name);
                let (min, max) = *range.as_ref().unwrap_or(&(0, 0));
                let _ = writeln!(
                    out,
                    "  {name}: type=Integer, range=[{min} : {max}], value={}",
                    v.unwrap_or(0)
                );
                keep(v.map(drop));
                keep(range.map(drop));
            }
            Kind::Float => {
                let v = h.get_float(name);
                let range = h.float_range(name);
                let (min, max) = *range.as_ref().unwrap_or(&(0.0, 0.0));
                let _ = writeln!(
                    out,
                    "  {name}: type=Float, range=[{:.6} : {:.6}], value={:.6}",
                    CFloat(min),
                    CFloat(max),
                    CFloat(v.unwrap_or(0.0))
                );
                keep(v.map(drop));
                keep(range.map(drop));
            }
            Kind::Bool => {
                let v = h.get_bool(name);
                let text = if *v.as_ref().unwrap_or(&false) {
                    "True"
                } else {
                    "False"
                };
                let _ = writeln!(out, "  {name}: type=Bool, value={text}");
                keep(v.map(drop));
            }
            Kind::Enum => {
                let count = h.enum_count(name);
                let index = h.get_enum_index(name);
                let current = index.and_then(|i| h.enum_string(name, i));
                let _ = writeln!(
                    out,
                    "  {name}: type=Enum, index={}, value={}",
                    index.unwrap_or(0),
                    current.as_deref().unwrap_or("")
                );
                let count = *count.as_ref().unwrap_or(&0);
                let _ = writeln!(out, "    {count} enum choices:");
                for i in 0..count {
                    let implemented = h.enum_index_implemented(name, i);
                    let available = h.enum_index_available(name, i);
                    let text = h.enum_string(name, i);
                    let yes = |r: &AtResult<bool>| {
                        if *r.as_ref().unwrap_or(&false) {
                            "True"
                        } else {
                            "False"
                        }
                    };
                    let _ = writeln!(
                        out,
                        "    index={i}, Implemented={}, Available={}, string={}",
                        yes(&implemented),
                        yes(&available),
                        text.as_deref().unwrap_or("")
                    );
                    keep(implemented.map(drop));
                    keep(available.map(drop));
                    keep(text.map(drop));
                }
                keep(current.map(drop));
            }
            Kind::Str => {
                let v = h.get_string(name);
                let _ = writeln!(
                    out,
                    "  {name}: type=String, value={}",
                    v.as_deref().unwrap_or("")
                );
                keep(v.map(drop));
            }
            Kind::Trigger => {
                let _ = writeln!(out, "  {name}: type=Command, implemented");
            }
        }
        if let Err(e) = status {
            self.trace_error(format_args!(
                "{DRIVER_NAME}:reportFeature: error reading values for feature={name} ({e})\n"
            ));
        }
    }
}

/// The C constructor's `registerFeature` list, in its order.
fn feature_table(ad: &ADDriverBase, a3: &Andor3Params) -> Vec<Feature> {
    use Kind::*;
    use Sink::*;
    let p = ad.params;
    let f = |name, kind, sink| Feature {
        name,
        kind,
        sink,
        implemented: false,
    };
    vec![
        f("CameraModel", Str, Param(p.base.model)),
        f("SensorWidth", Int, Param(p.max_size_x)),
        f("SensorHeight", Int, Param(p.max_size_y)),
        f("SerialNumber", Str, Param(a3.serial_number)),
        f("FirmwareVersion", Str, Param(a3.firmware_version)),
        f("ControllerID", Str, Param(a3.controller_id)),
        f("FullAOIControl", Bool, Param(a3.full_aoi_control)),
        f("AOIWidth", Int, Param(p.size_x)),
        f("AOIHeight", Int, Param(p.size_y)),
        f("AOILeft", Int, Param(p.min_x)),
        f("AOITop", Int, Param(p.min_y)),
        f("AOIBinning", Enum, Param(a3.binning)),
        f("ImageSizeBytes", Int, Param(p.base.array_size)),
        f("SensorCooling", Bool, Param(a3.sensor_cooling)),
        f("TargetSensorTemperature", Float, Param(p.temperature)),
        f("SensorTemperature", Float, Param(p.temperature_actual)),
        f("TemperatureControl", Enum, Param(a3.temp_control)),
        f("TemperatureStatus", Enum, Param(a3.temp_status)),
        f("FanSpeed", Enum, Param(a3.fan_speed)),
        f("CycleMode", Enum, Param(p.image_mode)),
        f("ExposureTime", Float, Param(p.acquire_time)),
        f("AccumulateCount", Int, Param(p.num_exposures)),
        f("FrameCount", Int, Unbound),
        // C mirrors it into ADStatus, which here also carries the driver's Error.
        f("CameraAcquiring", Bool, Acquiring),
        f("TriggerMode", Enum, Param(p.trigger_mode)),
        f("SoftwareTrigger", Trigger, Param(a3.software_trigger)),
        f("FrameRate", Float, Param(a3.frame_rate)),
        f("PixelEncoding", Enum, Param(a3.pixel_encoding)),
        f("ElectronicShutteringMode", Enum, Param(a3.shutter_mode)),
        f("Overlap", Bool, Param(a3.overlap)),
        f("PixelReadoutRate", Enum, Param(a3.readout_rate)),
        f("ReadoutTime", Float, Param(a3.readout_time)),
        f("MaxInterfaceTransferRate", Float, Param(a3.transfer_rate)),
        f("SimplePreAmpGainControl", Enum, Param(a3.preamp_gain)),
        f("SpuriousNoiseFilter", Bool, Param(a3.noise_filter)),
        f("GateMode", Enum, Param(a3.gate_mode)),
        f("InsertionDelay", Enum, Param(a3.insertion_delay)),
        f("MCPGain", Int, Param(a3.mcp_gain)),
        f("MCPIntelligate", Bool, Param(a3.mcp_intelligate)),
        f("CameraPresent", Bool, Present),
    ]
}

impl PortDriver for Andor3 {
    fn base(&self) -> &PortDriverBase {
        &self.ad.port_base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.ad.port_base
    }

    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        let p = self.ad.params;
        // Locked parameters.
        let value = if user.reason == p.base.data_type {
            NDDataType::UInt16 as i32
        } else if user.reason == p.base.color_mode {
            0
        } else {
            value
        };
        let set = if user.reason == p.acquire {
            self.ad.set_acquire(value)
        } else {
            self.ad.port_base.set_int32_param(user.reason, 0, value)
        };
        let status = set.and_then(|()| self.write_int32_body(user, value));
        let _ = self.ad.port_base.call_param_callbacks(0);
        self.write_tail(user, "writeInt32", &status, &value);
        status
    }

    fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        let status = self
            .ad
            .port_base
            .set_float64_param(user.reason, 0, value)
            .and_then(|()| self.write_float64_body(user, value));
        let _ = self.ad.port_base.call_param_callbacks(0);
        self.write_tail(
            user,
            "writeFloat64",
            &status,
            &format_args!("{:.6}", CFloat(value)),
        );
        status
    }

    /// C `readEnum`: the choices of the SDK's enum feature, implemented
    /// indices only.
    fn read_enum(&mut self, user: &AsynUser) -> AsynResult<(usize, Arc<[EnumEntry]>)> {
        let reason = user.reason;
        let Some(entries) = self
            .slot_of_param(reason)
            .and_then(|slot| self.enum_table(slot))
        else {
            return Err(AsynError::ParamNotFound(format!(
                "no enum feature for {reason}"
            )));
        };
        let current = self.ad.port_base.get_int32_param(reason, 0).unwrap_or(0);
        let index = entries.iter().position(|e| e.value == current).unwrap_or(0);
        Ok((index, entries.into()))
    }

    fn report(&mut self, out: &mut dyn std::fmt::Write, level: i32) {
        let version = self
            .ad
            .port_base
            .get_string_param(self.params.software_version, 0)
            .map(|v| String::from_utf8_lossy(v).into_owned())
            .unwrap_or_default();
        let _ = writeln!(out, "Andor driver, SDK version={version}");
        if level < 1 {
            return;
        }
        if let Err(state) = self.usable() {
            let _ = writeln!(out, "  {state}");
        } else {
            for name in [
                "CameraModel",
                "SerialNumber",
                "FirmwareVersion",
                "ControllerID",
                "SensorWidth",
                "SensorHeight",
                "FullAOIControl",
                "AOIWidth",
                "AOIHeight",
                "AOILeft",
                "AOITop",
                "AOIBinning",
                "ElectronicShutteringMode",
                "PixelEncoding",
                "PixelReadoutRate",
                "FrameRate",
                "Overlap",
                "SimplePreAmpGainControl",
                "ReadoutTime",
                "MaxInterfaceTransferRate",
                "SpuriousNoiseFilter",
                "CycleMode",
                "ExposureTime",
                "AccumulateCount",
                "FrameCount",
                "CameraAcquiring",
                "TriggerMode",
                "SoftwareTrigger",
                "SensorCooling",
                "TargetSensorTemperature",
                "SensorTemperature",
                "TemperatureControl",
                "TemperatureStatus",
                "FanSpeed",
                "GateMode",
                "InsertionDelay",
                "MCPGain",
                "MCPIntelligate",
            ] {
                let slot = self.slot_named(name);
                self.report_feature(out, slot);
            }
        }
        self.asyn_port_driver_report(out, level);
    }
}

impl ADDriver for Andor3 {
    fn ad_base(&self) -> &ADDriverBase {
        &self.ad
    }

    fn ad_base_mut(&mut self) -> &mut ADDriverBase {
        &mut self.ad
    }
}
