//! Driver tests against the Andor SDK3 camera simulator (`SIMCAM CMOS`,
//! libatdevsimcam), which needs the SDK but no hardware. Each test runs in
//! its own process under nextest, so each opens its own simulated camera.

mod support;

use std::sync::Arc;
use std::time::{Duration, Instant};

use ad_andor3::{Andor3, Andor3Runtime, create_andor3};
use ad_core_rs::driver::ADStatus;
use ad_core_rs::ndarray::{NDArray, NDDataType};
use ad_core_rs::plugin::channel::{NDArrayOutput, NDArrayReceiver, ndarray_channel};
use asyn_rs::param::EnumEntry;
use asyn_rs::port::PortDriver;
use asyn_rs::user::AsynUser;
use epics_rs::base::runtime::interrupt_accept::InterruptGate;
use support::{SIMCAM, wait_for};

/// CycleMode's choices on the simulator.
const FIXED: i32 = 0;
const CONTINUOUS: i32 = 1;

fn simulated(port: &str) -> (Andor3Runtime, NDArrayReceiver) {
    support::require();
    let (sender, receiver) = ndarray_channel("SIMCAM_TEST", 64);
    let mut output = NDArrayOutput::new();
    output.add(sender);
    let claim = asyn_rs::registry::claim_port(port).unwrap();
    let rt = create_andor3(&claim, SIMCAM, 0, 4, output).unwrap();
    claim
        .publish(rt.port_handle().clone(), &InterruptGate::opened())
        .unwrap();
    (rt, receiver)
}

fn int(rt: &Andor3Runtime, reason: usize) -> i32 {
    rt.port_handle().read_int32_blocking(reason, 0).unwrap()
}

fn put(rt: &Andor3Runtime, reason: usize, value: i32) {
    rt.port_handle()
        .write_int32_blocking(reason, 0, value)
        .unwrap();
}

fn string(rt: &Andor3Runtime, reason: usize) -> String {
    rt.port_handle()
        .with_driver_blocking(move |d: &mut Andor3| {
            String::from_utf8_lossy(d.ad.port_base.get_string_param(reason, 0).unwrap())
                .into_owned()
        })
        .unwrap()
}

fn choices(rt: &Andor3Runtime, reason: usize) -> Vec<String> {
    let (_, entries): (usize, Arc<[EnumEntry]>) = rt
        .port_handle()
        .with_driver_blocking(move |d: &mut Andor3| d.read_enum(&AsynUser::new(reason)))
        .unwrap()
        .unwrap();
    entries.iter().map(|e| e.string.clone()).collect()
}

/// The largest pixel value and the number of distinct values.
fn spread(array: &NDArray) -> (u16, usize) {
    let pixels = array.data().as_slice::<u16>().expect("UInt16");
    let mut seen = vec![false; 1 << 16];
    for &v in pixels {
        seen[v as usize] = true;
    }
    let max = seen.iter().rposition(|&s| s).unwrap_or(0) as u16;
    (max, seen.iter().filter(|&&s| s).count())
}

/// Every array queued once `window` passed with none arriving.
fn drain(rx: &mut NDArrayReceiver, window: Duration) -> Vec<Arc<NDArray>> {
    let mut pending = rx.pending();
    let mut last = Instant::now();
    while last.elapsed() < window {
        std::thread::sleep(Duration::from_millis(10));
        if rx.pending() != pending {
            pending = rx.pending();
            last = Instant::now();
        }
    }
    (0..pending).filter_map(|_| rx.blocking_recv()).collect()
}

#[test]
fn the_camera_fills_the_standard_parameters() {
    let (rt, _rx) = simulated("SIM_STD");
    let p = rt.ad_params;
    assert_eq!(int(&rt, p.max_size_x), 2560);
    assert_eq!(int(&rt, p.max_size_y), 2160);
    assert_eq!(int(&rt, p.size_x), 2560);
    // The simulator has no AOIBinning; the AOI still reaches the array size.
    assert_eq!(int(&rt, p.base.array_size_x), 2560);
    assert_eq!(int(&rt, p.base.array_size_y), 2160);
    assert_eq!(int(&rt, p.base.array_size), 2560 * 2160 * 2);
    assert_eq!(string(&rt, p.base.manufacturer), "Andor");
    assert_eq!(string(&rt, p.base.model), "SIMCAM CMOS");
    assert!(!string(&rt, rt.andor3_params.software_version).is_empty());
    assert!(
        rt.port_handle()
            .read_float64_blocking(p.acquire_time, 0)
            .unwrap()
            > 0.0
    );
}

#[test]
fn an_exposure_out_of_range_is_clamped_and_said_in_status_message() {
    let (rt, _rx) = simulated("SIM_CLAMP");
    let p = rt.ad_params;
    rt.port_handle()
        .write_float64_blocking(p.acquire_time, 0, 1e9)
        .unwrap();
    let set = rt
        .port_handle()
        .read_float64_blocking(p.acquire_time, 0)
        .unwrap();
    assert!(set < 1e9, "AcquireTime {set}");
    let message = string(&rt, p.status_message);
    assert!(
        message.starts_with("andor3:setFeature setting ExposureTime to max value ")
            && message.ends_with(" (was 1000000000.000000)"),
        "{message}"
    );
}

#[test]
fn enum_choices_come_from_the_sdk() {
    let (rt, _rx) = simulated("SIM_ENUM");
    assert_eq!(
        choices(&rt, rt.ad_params.image_mode),
        ["Fixed", "Continuous"]
    );
    let encodings = choices(&rt, rt.andor3_params.pixel_encoding);
    assert_eq!(&encodings[..3], ["Mono12", "Mono12Packed", "Mono16"]);
    assert!(!encodings.iter().any(|e| e == "RGB8Packed"));
    // Not on the simulator.
    assert_eq!(choices(&rt, rt.andor3_params.overlap), ["N.A. 0", "N.A. 1"]);
    assert_eq!(choices(&rt, rt.andor3_params.preamp_gain), ["N.A."]);
}

#[test]
fn fixed_mode_stops_after_num_images() {
    let (rt, mut rx) = simulated("SIM_FIXED");
    let p = rt.ad_params;
    put(&rt, p.image_mode, FIXED);
    put(&rt, p.num_images, 3);
    put(&rt, p.base.array_callbacks, 1);
    put(&rt, p.acquire, 1);
    wait_for("Acquire to return to 0", || int(&rt, p.acquire) == 0);
    assert_eq!(int(&rt, p.num_images_counter), 3);
    assert_eq!(int(&rt, p.base.array_counter), 3);
    assert_ne!(int(&rt, p.status), ADStatus::Error as i32);

    let arrays = drain(&mut rx, Duration::from_millis(300));
    assert_eq!(arrays.len(), 3);
    for (i, a) in arrays.iter().enumerate() {
        assert_eq!(a.unique_id, i as i32 + 1);
        assert_eq!(a.data().data_type(), NDDataType::UInt16);
        let dims: Vec<usize> = a.dims.iter().map(|d| d.size).collect();
        assert_eq!(dims, [2560, 2160]);
        // The simulator's Mono12 frame is a ramp over every 11-bit value.
        assert_eq!(spread(a), (0x7ff, 0x800));
    }

    // A second run starts from there.
    put(&rt, p.acquire, 1);
    wait_for("the second run", || {
        int(&rt, p.acquire) == 0 && int(&rt, p.base.array_counter) == 6
    });
}

#[test]
fn a_second_acquire_while_running_neither_resets_nor_restarts() {
    let (rt, _rx) = simulated("SIM_AGAIN");
    let p = rt.ad_params;
    rt.port_handle()
        .write_float64_blocking(p.acquire_time, 0, 0.1)
        .unwrap();
    put(&rt, p.image_mode, FIXED);
    put(&rt, p.num_images, 10);
    put(&rt, p.acquire, 1);
    wait_for("two frames", || int(&rt, p.base.array_counter) >= 2);
    put(&rt, p.acquire, 1);
    assert!(
        int(&rt, p.base.array_counter) < 10,
        "written during the run"
    );
    wait_for("Acquire to return to 0", || int(&rt, p.acquire) == 0);
    assert_eq!(int(&rt, p.num_images_counter), 10);
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(int(&rt, p.base.array_counter), 10, "no second run");
}

#[test]
fn continuous_mode_runs_until_stopped() {
    let (rt, _rx) = simulated("SIM_CONT");
    let p = rt.ad_params;
    put(&rt, p.image_mode, CONTINUOUS);
    put(&rt, p.acquire, 1);
    wait_for("three frames", || int(&rt, p.base.array_counter) >= 3);
    put(&rt, p.acquire, 0);
    std::thread::sleep(Duration::from_millis(200));
    let stopped = int(&rt, p.base.array_counter);
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(int(&rt, p.base.array_counter), stopped);
}

#[test]
fn acquire_toggled_off_and_on_restarts_the_camera() {
    let (rt, _rx) = simulated("SIM_TOGGLE");
    let p = rt.ad_params;
    rt.port_handle()
        .write_float64_blocking(p.acquire_time, 0, 0.05)
        .unwrap();
    put(&rt, p.image_mode, FIXED);
    put(&rt, p.num_images, 5);
    put(&rt, p.acquire, 1);
    wait_for("the first frame", || int(&rt, p.base.array_counter) >= 1);
    // 1 -> 0 -> 1 with no frame in between: C's imageTask never sees the 0
    // and waits on the stopped camera. A run that carried on instead of
    // restarting would end short of its 5 images.
    put(&rt, p.acquire, 0);
    put(&rt, p.acquire, 1);
    wait_for("Acquire to return to 0", || int(&rt, p.acquire) == 0);
    assert_eq!(int(&rt, p.num_images_counter), 5);
}

#[test]
fn mono12_packed_frames_unpack_to_twelve_bits() {
    let (rt, mut rx) = simulated("SIM_PACKED");
    let p = rt.ad_params;
    put(&rt, rt.andor3_params.pixel_encoding, 1);
    assert_eq!(int(&rt, rt.andor3_params.pixel_encoding), 1);
    put(&rt, p.image_mode, FIXED);
    put(&rt, p.num_images, 1);
    put(&rt, p.base.array_callbacks, 1);
    put(&rt, p.acquire, 1);
    wait_for("Acquire to return to 0", || int(&rt, p.acquire) == 0);
    let arrays = drain(&mut rx, Duration::from_millis(300));
    assert_eq!(arrays.len(), 1);
    let pixels = arrays[0].data().as_slice::<u16>().expect("UInt16");
    assert_eq!(pixels.len(), 2560 * 2160);
    // The simulator's Mono12Packed frame is a ramp over every 12-bit value.
    assert_eq!(spread(&arrays[0]), (0xfff, 0x1000));
}
