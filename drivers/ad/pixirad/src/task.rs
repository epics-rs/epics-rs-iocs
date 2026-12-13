//! The three threads behind the driver (C `udpDataListenerTask`, `dataTask`
//! and `statusTask`).

use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::{Receiver, SyncSender};
use std::time::{Duration, Instant};

use epics_rs::asyn::interfaces::InterfaceType;
use epics_rs::asyn::param::ParamValue;
use epics_rs::asyn::port_handle::PortHandle;
use epics_rs::asyn::request::{ParamSetValue, RequestOp};
use epics_rs::asyn::sync_io::SyncIOHandle;
use epics_rs::asyn::trace::TraceMask;
use epics_rs::asyn::user::AsynUser;

use epics_rs::ad_core::attributes::{NDAttrSource, NDAttrValue, NDAttribute, NDAttributeList};
use epics_rs::ad_core::ndarray::{NDDataType, NDDataViewMut, NDDimension};
use epics_rs::ad_core::ndarray_pool::{DriverArray, DriverPool};
use epics_rs::ad_core::params::ADBaseParams;
use epics_rs::ad_core::plugin::channel::ArrayPublisher;
use epics_rs::ad_core::runtime as rt;
use epics_rs::ad_core::timestamp::EpicsTimestamp;

use crate::decode::Decoder;
use crate::driver::{PixiradDetector, SharedState};
use crate::params::PixiradParams;
use crate::protocol;
use crate::types::{
    FrameType, MAX_UDP_DATA_BUFFER, MAX_UDP_PACKET_LEN, PACKET_SENSOR_DATA_BYTES, Sensor,
};
use crate::udp::{self, Frame, FrameAssembler, strerror};

/// The box sends the colours in the order thresh2, thresh1, thresh4, thresh3
/// (C `colorOffsetMap`).
const COLOR_OFFSET_MAP: [usize; 4] = [1, 0, 3, 2];

// ───────────────────────────── UDP data listener ─────────────────────────────

/// Read packets and hand complete frames on (C `udpDataListenerTask`).
pub(crate) fn start_udp_listener(
    data_port: u16,
    handle: PortHandle,
    sensor: Sensor,
    frames: SyncSender<Frame>,
    shared: Arc<SharedState>,
) -> std::thread::JoinHandle<()> {
    std::thread::Builder::new()
        .name("PixiradUDPDataTask".into())
        .spawn(move || {
            let trace_error = |message: &str| {
                handle.trace().output_device(
                    handle.port_name(),
                    Some(0),
                    0,
                    TraceMask::ERROR,
                    message,
                );
            };
            let (socket, rcvbuf) = match udp::bind_data_socket(data_port) {
                Ok(bound) => bound,
                Err(e) => {
                    trace_error(&format!("pixirad:udpDataListenerTask: {e}\n"));
                    return;
                }
            };
            if rcvbuf != MAX_UDP_DATA_BUFFER {
                trace_error(&format!(
                    "pixirad:udpDataListenerTask: Unable to set requested buffer size for \
                     SO_RCVBUF, actual={rcvbuf}\n"
                ));
            }
            let mut assembler = FrameAssembler::new(sensor);
            let mut packet = vec![0u8; MAX_UDP_PACKET_LEN];
            let mut started_at: Option<Instant> = None;

            loop {
                let n = match socket.recv(&mut packet) {
                    Ok(n) => n,
                    Err(e) => {
                        trace_error(&format!(
                            "pixirad:udpDataListenerTask: Error calling recvfrom = {}\n",
                            strerror(&e)
                        ));
                        continue;
                    }
                };
                // C times a frame from its first full-length packet
                // (pixirad.cpp:1174).
                if n == MAX_UDP_PACKET_LEN {
                    started_at.get_or_insert_with(Instant::now);
                }

                let Some(frame) = assembler.accept(&packet[..n]) else {
                    continue;
                };

                let seconds = started_at
                    .take()
                    .expect("only a full-length packet completes a frame")
                    .elapsed()
                    .as_secs_f64();
                // C counts whole packets (pixirad.cpp:1207).
                let packets = frame.payload.len() / PACKET_SENSOR_DATA_BYTES;
                let speed = (packets * MAX_UDP_PACKET_LEN) as f64 / (seconds * 1024.0 * 1024.0);

                shared.queued_frames.fetch_add(1, Ordering::AcqRel);
                if frames.send(frame).is_err() {
                    // The data task is gone; so is the point of reading.
                    return;
                }
                let _ = handle
                    .with_driver_blocking(move |d: &mut PixiradDetector| d.post_udp_frame(speed));
            }
        })
        .expect("failed to spawn the Pixirad UDP thread")
}

// ─────────────────────────────────── data ────────────────────────────────────

pub(crate) struct DataContext {
    pub handle: PortHandle,
    pub output: ArrayPublisher,
    pub pool: DriverPool,
    pub ad_params: ADBaseParams,
    pub params: PixiradParams,
    pub sensor: Sensor,
    pub shared: Arc<SharedState>,
    pub frames: Receiver<Frame>,
}

pub(crate) fn start_data_task(ctx: DataContext) -> std::thread::JoinHandle<()> {
    // As C creates it (pixirad.cpp:671-674).
    rt::run_thread_named(
        "PixiradDataTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || data_loop(ctx),
    )
}

/// The image being built out of one frame per colour.
struct Image {
    array: DriverArray,
    colors: usize,
}

/// C's `dims` at the colour-0 alloc (pixirad.cpp:1026-1033).
fn image_dims(sensor: Sensor, colors: usize) -> Vec<NDDimension> {
    let mut dims = vec![
        NDDimension::new(sensor.rows),
        NDDimension::new(sensor.cols * sensor.modules),
    ];
    if colors > 1 {
        dims.push(NDDimension::new(colors));
    }
    dims
}

async fn data_loop(ctx: DataContext) {
    let sync = SyncIOHandle::from_handle(
        ctx.handle.clone(),
        0,
        Duration::from_secs(30),
        InterfaceType::Int32,
    )
    .expect("an areaDetector port registers asynInt32");
    let mut decoder = Decoder::new(ctx.sensor);
    let pixels_per_color = ctx.sensor.image_pixels();
    // C allocates the NDArray only when ColorsCollected is 0 and memcpys into
    // it whatever the count is (pixirad.cpp:1023-1044), so a frame with no
    // image to go into (a refused colour-0 alloc, a stale count) wrote
    // through a null pointer. Here it is dropped and still takes its colour
    // slot: an image starts only at colour 0.
    let mut image: Option<Image> = None;

    loop {
        // A blocking receive on this thread's own runtime: nothing else runs on
        // it, and the decode below blocks for far longer anyway.
        let Ok(frame) = ctx.frames.recv() else {
            return;
        };
        ctx.shared.queued_frames.fetch_sub(1, Ordering::AcqRel);

        if frame.align_errors {
            ctx.handle.trace().output_device(
                ctx.handle.port_name(),
                Some(0),
                0,
                TraceMask::ERROR,
                "pixirad:dataTask: frame has alignment errors\n",
            );
        }

        let auto_calibrate = sync.read_int32(ctx.params.auto_calibrate).unwrap_or(0) != 0;
        let frame_type =
            FrameType::from_i32(sync.read_int32(ctx.ad_params.frame_type).unwrap_or(0))
                .unwrap_or(FrameType::OneColorLow);
        // An autocalibration run sends one frame, whatever the frame type says.
        let num_colors = if auto_calibrate {
            1
        } else {
            frame_type.num_colors()
        };
        let mut colors_collected = sync
            .read_int32(ctx.params.colors_collected)
            .unwrap_or(0)
            .max(0) as usize;
        if colors_collected >= num_colors {
            // The frame type changed under a part-built image.
            colors_collected = 0;
            image = None;
        }

        let decoded = match decoder.decode(frame.is_autocal, &frame.payload) {
            Ok(pixels) => pixels,
            Err(_) => continue,
        };
        // dataTask's own UDP param (pixirad.cpp:1012-1013).
        let udp_buffers_free =
            ctx.shared.max_buffers - ctx.shared.queued_frames.load(Ordering::Acquire);

        if image.as_ref().is_some_and(|i| i.colors != num_colors) {
            image = None;
        }
        if colors_collected == 0 {
            // C allocates whether or not NDArrayCallbacks is set
            // (pixirad.cpp:1033); a refusal has printed the pool's limit line.
            image = ctx
                .pool
                .alloc(image_dims(ctx.sensor, num_colors), NDDataType::UInt16)
                .ok()
                .map(|mut array| {
                    array.fill().set_timestamp(EpicsTimestamp::now());
                    Image {
                        array,
                        colors: num_colors,
                    }
                });
        }
        if let Some(building) = image.as_mut() {
            let mut frame = building.array.fill();
            let NDDataViewMut::U16(pixels) = frame.data_mut().view_mut() else {
                unreachable!("allocated as NDUInt16")
            };
            let offset = if num_colors == 1 {
                0
            } else {
                COLOR_OFFSET_MAP[colors_collected] * pixels_per_color
            };
            pixels[offset..offset + pixels_per_color].copy_from_slice(decoded);
        }
        colors_collected += 1;

        // C posts one pass per frame and stores Acquire=0 only once the
        // finished image is on the plugins (pixirad.cpp:1053-1083), so
        // WaitForPlugins finds it queued.
        let mut updates = vec![ParamSetValue::new(
            ctx.params.udp_buffers_free,
            0,
            ParamValue::Int32(udp_buffers_free),
        )];
        // A finished image whose colour-0 alloc was refused counts nothing.
        if let Some(Image { array, colors }) = image.take_if(|_| colors_collected >= num_colors) {
            let unique_id = sync
                .read_int32(ctx.ad_params.base.array_counter)
                .unwrap_or(0)
                + 1;
            let images_taken = sync
                .read_int32(ctx.ad_params.num_images_counter)
                .unwrap_or(0)
                + 1;
            updates.push(ParamSetValue::new(
                ctx.ad_params.base.array_counter,
                0,
                ParamValue::Int32(unique_id),
            ));
            updates.push(ParamSetValue::new(
                ctx.ad_params.num_images_counter,
                0,
                ParamValue::Int32(images_taken),
            ));
            // C moves the port's stamp for every finished image, published
            // or not (pixirad.cpp:1063-1064).
            let epics_ts: EpicsTimestamp = ctx
                .handle
                .update_time_stamp()
                .await
                .unwrap_or_else(|_| std::time::SystemTime::now())
                .into();
            if sync
                .read_int32(ctx.ad_params.base.array_callbacks)
                .unwrap_or(1)
                != 0
            {
                // C stores these before getAttributes reads them
                // (pixirad.cpp:1013, :1055-1060); the pass below posts them.
                let _ = ctx.handle.submit_unanswered(
                    RequestOp::SetParams {
                        updates: updates.clone(),
                    },
                    AsynUser::new(0).with_addr(0),
                );
                publish(&ctx, array, colors, unique_id, epics_ts).await;
            }
            if images_taken >= sync.read_int32(ctx.ad_params.num_images).unwrap_or(1) {
                updates.push(ParamSetValue::new(
                    ctx.ad_params.acquire,
                    0,
                    ParamValue::Int32(0),
                ));
            }
            if auto_calibrate {
                updates.push(ParamSetValue::new(
                    ctx.params.auto_calibrate,
                    0,
                    ParamValue::Int32(0),
                ));
            }
        }
        updates.push(ParamSetValue::new(
            ctx.params.colors_collected,
            0,
            ParamValue::Int32((colors_collected % num_colors) as i32),
        ));
        let _ = ctx.handle.set_params_and_notify(0, updates).await;
    }
}

async fn publish(
    ctx: &DataContext,
    mut array: DriverArray,
    colors: usize,
    unique_id: i32,
    epics_ts: EpicsTimestamp,
) {
    let ts = array.timestamp;

    let mut attributes = NDAttributeList::new();
    attributes.add(NDAttribute {
        name: "ColorsCollected".into(),
        description: "Colours in this image".into(),
        source: NDAttrSource::Driver,
        value: NDAttrValue::Int32(colors as i32),
        source_impl: None,
    });

    let mut frame = array.fill();
    frame.set_unique_id(unique_id);
    // C: timeStamp is the first colour's startTime, epicsTS the port's.
    frame.set_timestamp(epics_ts);
    frame.set_time_stamp(ts.as_f64());
    *frame.attributes_mut() = attributes;
    // C getAttributes (pixirad.cpp:1067) ignores its status.
    let _ = ctx
        .pool
        .owner()
        .get_attributes(frame.attributes_mut())
        .await;

    // C stores no array size, dimension or time-stamp param per image; the
    // constructor's values stand (pixirad.cpp:1051-1079).
    ctx.output.publish(array).await;
}

// ────────────────────────────────── status ───────────────────────────────────

pub(crate) struct StatusContext {
    pub handle: PortHandle,
    pub ad_params: ADBaseParams,
    pub params: PixiradParams,
}

impl StatusContext {
    fn trace_error(&self, message: &str) {
        self.handle.trace().output_device(
            self.handle.port_name(),
            Some(0),
            0,
            TraceMask::ERROR,
            message,
        );
    }
}

pub(crate) fn start_status_task(
    status_port: u16,
    ctx: StatusContext,
) -> std::thread::JoinHandle<()> {
    // As C creates it (pixirad.cpp:665-668).
    rt::run_thread_named(
        "PixiradStatusTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || async move {
            match udp::bind_status_socket(status_port) {
                Ok(socket) => status_loop(socket, ctx).await,
                // C returns here still holding the port lock, which wedges the
                // port; only the task stops.
                Err(e) => ctx.trace_error(&format!("pixirad:statusTask: {e}\n")),
            }
        },
    )
}

/// The status task on a socket the caller already holds, so no other socket
/// can take the port between a bind and the task's own.
#[cfg(test)]
pub(crate) fn start_status_task_on(
    socket: std::net::UdpSocket,
    ctx: StatusContext,
) -> std::thread::JoinHandle<()> {
    rt::run_thread_named(
        "PixiradStatusTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || status_loop(socket, ctx),
    )
}

/// Read the environmental broadcast, work out the dew point, and switch the
/// cooling off if the box is in trouble (C `statusTask`).
async fn status_loop(socket: std::net::UdpSocket, ctx: StatusContext) {
    // C blocked in `recvfrom` for ever; a timeout keeps the loop alive when the
    // box stops broadcasting.
    let _ = socket.set_read_timeout(Some(Duration::from_secs(5)));
    let mut buffer = [0u8; 256];

    loop {
        rt::sleep(Duration::from_secs(1)).await;

        let n = match socket.recv(&mut buffer) {
            Ok(n) => n,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => continue,
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
            Err(e) => {
                ctx.trace_error(&format!(
                    "pixirad:statusTask: error reading status broadcast message: {}\n",
                    strerror(&e)
                ));
                continue;
            }
        };
        let datagram = &buffer[..n];
        let message = String::from_utf8_lossy(protocol::c_string(datagram)).to_string();

        let readings = [
            ("READ_TCOLD", ctx.ad_params.temperature_actual),
            ("READ_THOT", ctx.params.hot_temperature),
            ("READ_BOX_TEMP", ctx.params.box_temperature),
            ("READ_BOX_HUM", ctx.params.box_humidity),
            ("READ_PELTIER_PWR", ctx.params.peltier_power),
            ("READ_HV", ctx.params.hv_actual),
            ("READ_HV_CURRENT", ctx.params.hv_current),
        ];

        let mut found = Vec::new();
        let mut cold_temp = None;
        let mut hot_temp = None;
        let mut box_temp = None;
        let mut humidity = None;
        for (key, reason) in readings {
            let Some(value) = protocol::status_value(datagram, key) else {
                ctx.trace_error(&format!(
                    "pixirad:statusTask: {} {key} in status broadcast message={message}\n",
                    if message.contains(key) {
                        "error parsing"
                    } else {
                        "cannot find string"
                    }
                ));
                continue;
            };
            match key {
                "READ_TCOLD" => cold_temp = Some(value),
                "READ_THOT" => hot_temp = Some(value),
                "READ_BOX_TEMP" => box_temp = Some(value),
                "READ_BOX_HUM" => humidity = Some(value),
                _ => {}
            }
            found.push((reason, value));
        }

        // C computed the dew point from whatever was last in the parameter
        // library, so a broadcast that was missing the humidity produced a dew
        // point from a stale reading and could switch the cooling off on it.
        let cooling = match (cold_temp, hot_temp, box_temp, humidity) {
            (Some(cold_temp), Some(hot_temp), Some(box_temp), Some(humidity)) => {
                let dew_point = protocol::dew_point(humidity, box_temp);
                Some((
                    dew_point,
                    protocol::cooling_status(cold_temp, hot_temp, dew_point),
                ))
            }
            _ => None,
        };
        let _ = ctx
            .handle
            .with_driver(move |d: &mut PixiradDetector| d.post_status(&found, cooling))
            .await;
    }
}
