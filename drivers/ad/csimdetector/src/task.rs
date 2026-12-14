//! Port of `ADCSimDetector::simTask` (ADCSimDetector.cpp:270-346).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use epics_rs::asyn::port_handle::PortHandle;

use epics_rs::ad_core::error::ADResult;
use epics_rs::ad_core::ndarray::{NDArray, NDDimension};
use epics_rs::ad_core::ndarray_pool::{DriverArray, DriverPool};
use epics_rs::ad_core::params::ndarray_driver::NDArrayDriverParams;
use epics_rs::ad_core::plugin::channel::ArrayPublisher;
use epics_rs::ad_core::runtime as rt;
use epics_rs::ad_core::timestamp::EpicsTimestamp;

use crate::params::CSimParams;
use crate::rng::Rng;
use crate::signals::compute_arrays;
use crate::types::{MAX_SIGNALS, Signal};

pub(crate) struct CSimTaskContext {
    pub start_rx: rt::CommandReceiver<Signal>,
    pub stop_rx: rt::CommandReceiver<Signal>,
    /// C `setAcquire(0)` from inside `computeArraysT`'s acquire-time break.
    pub stop_tx: rt::CommandSender<Signal>,
    pub acquiring: Arc<AtomicBool>,
    pub handle: PortHandle,
    /// Index 0 publishes the 2-D array; `1..=MAX_SIGNALS` the 1-D signals.
    pub publishers: Vec<ArrayPublisher>,
    pub pool: DriverPool,
    pub nd: NDArrayDriverParams,
    pub sim: CSimParams,
}

pub(crate) fn start_sim_task(ctx: CSimTaskContext) -> std::thread::JoinHandle<()> {
    // As C creates it (ADCSimDetector.cpp:112-116).
    rt::run_thread_named(
        "SimDetTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || sim_task(ctx),
    )
}

/// Why a frame's first lock stretch made no array.
enum Skip {
    NoPoints,
    Refused,
}

/// Slice signal `i` out of the `[MAX_SIGNALS, numTimePoints]` array and reshape
/// the `[1, numTimePoints]` result to `[numTimePoints]`
/// (ADCSimDetector.cpp:314-321).
fn extract_signal(pool: &DriverPool, image: &NDArray, i: usize) -> ADResult<DriverArray> {
    let dims_out = vec![
        NDDimension {
            size: 1,
            offset: i,
            binning: 1,
            reverse: false,
        },
        image.dims[1].clone(),
    ];
    let mut array = pool.convert(image, &dims_out, image.data().data_type())?;
    // `NDArrayPool::convert` copies the timestamps and attributes but not
    // `uniqueId`, which C's does (NDArrayPool.cpp:658-660).
    let mut frame = array.fill();
    frame.set_unique_id(image.unique_id);
    // `pArray->ndims = 1; pArray->dims[0] = pArray->dims[1];`
    frame.set_dims(vec![frame.dims[1].clone()]);
    Ok(array)
}

async fn sim_task(mut ctx: CSimTaskContext) {
    let mut rng = Rng::from_entropy();
    // C `uniqueId_`, `elapsedTime_`, `acquiring_`.
    let mut unique_id: i32 = 0;
    let mut elapsed_time = 0.0f64;
    let mut acquiring = false;

    loop {
        // "Has acquisition been stopped?"
        if ctx.stop_rx.try_recv().is_ok() {
            acquiring = false;
            ctx.acquiring.store(false, Ordering::Release);
        }

        if !acquiring {
            // Release the lock while we wait for the start event. `None` = the
            // driver has been dropped.
            if ctx.start_rx.recv().await.is_none() {
                return;
            }
            acquiring = true;
            ctx.acquiring.store(true, Ordering::Release);
            elapsed_time = 0.0;
        }

        // `computeArrays` and the stores before `getAttributes`, under one
        // lock as C's (ADCSimDetector.cpp:216-253, :300-317).
        let (sim, nd) = (ctx.sim, ctx.nd);
        let Ok(first) = ctx.handle.lent_driver_blocking(|driver| {
            let base = driver.base_mut();
            let cfg = sim.read_config(base, &nd);
            // DEVIATION: C would allocate a zero-length NDArray and then hand a
            // zero-size dimension to `NDArrayPool::convert`. `ad-core-rs` rejects a
            // zero-size dimension, so the frame is skipped instead.
            if cfg.num_time_points == 0 {
                return Err(Skip::NoPoints);
            }

            let result = compute_arrays(&cfg, elapsed_time, &mut rng);
            elapsed_time = result.elapsed_time;

            // `setAcquire(0)` in the acquire-time break, before the array callbacks.
            if result.acquire_finished {
                let _ = ctx.stop_tx.try_send(Signal);
            }

            let dims = vec![
                NDDimension::new(MAX_SIGNALS),
                NDDimension::new(cfg.num_time_points),
            ];
            // C releases pArrays[0] and allocates the frame into it under the
            // driver lock (ADCSimDetector.cpp:150-151).
            let image = ctx
                .pool
                .owner()
                .replace_array(0, || {
                    let mut image = ctx.pool.alloc(dims, cfg.data_type).ok()?;
                    image
                        .fill()
                        .data_mut()
                        .as_u8_slice_mut()
                        .copy_from_slice(result.data.as_u8_slice());
                    Some(image)
                })
                .ok_or(Skip::Refused)?;

            // C stores NDArrayCounter before getAttributes reads it and posts it
            // with callParamCallbacks(0) below (ADCSimDetector.cpp:309-317).
            let array_counter = base.get_int32_param(nd.array_counter, 0).unwrap_or(0) + 1;
            let _ = base.set_int32_param(nd.array_counter, 0, array_counter);
            let time_stamp = EpicsTimestamp::now().as_f64();
            let stamp = base.update_time_stamp();
            let attributes = {
                let mut set = ctx.pool.owner().attributes().lock();
                (!set.list.is_empty()).then(|| set.update(base))
            };
            Ok((result, image, time_stamp, stamp, attributes))
        }) else {
            return;
        };
        let (result, image, time_stamp, stamp, attributes) = match first {
            Ok(frame) => frame,
            Err(Skip::NoPoints) => {
                rt::sleep(Duration::from_secs_f64(0.001)).await;
                continue;
            }
            Err(Skip::Refused) => continue,
        };

        let id = unique_id;
        unique_id += 1;

        // Stamped in place in pArrays[0] (ADCSimDetector.cpp:307-317).
        let Ok(image) = ctx.pool.owner().refill(0, image, |image| {
            image.set_unique_id(id);
            image.set_time_stamp(time_stamp);
            image.set_timestamp(stamp.into());
            if let Some(attributes) = &attributes {
                image.attributes_mut().copy_from(attributes);
            }
        }) else {
            continue;
        };

        // `doCallbacksGenericPointer(pImage, NDArrayData, 0)` — unconditional:
        // ADCSimDetector never tests `NDArrayCallbacks`.
        ctx.publishers[0].publish(image.clone()).await;

        // Per-signal 1-D arrays.
        for i in 0..MAX_SIGNALS {
            if let Ok(array) = extract_signal(&ctx.pool, &image, i) {
                ctx.publishers[i + 1].publish(array).await;
            }
        }

        // `callParamCallbacks(i)` for list `i`, not `i+1`, and the period's
        // re-read, under one lock: C posts list `i` right after array `i+1`,
        // which here would take the lock eight times a frame.
        let Ok(delay) = ctx.handle.lent_driver_blocking(|driver| {
            let base = driver.base_mut();
            for (i, frequency) in result.frequencies.iter().enumerate() {
                let addr = i as i32;
                let _ = base.set_float64_param(sim.frequency, addr, *frequency);
                if i == 0 {
                    let _ = base.set_float64_param(sim.elapsed_time, 0, elapsed_time);
                    if result.acquire_finished {
                        // ADCSimDetector.cpp:208; the base rule drives ADAcquireBusy.
                        let _ = base.set_int32_param(nd.acquire, 0, 0);
                    }
                }
                let _ = base.call_param_callbacks(addr);
            }
            // "Sleep for the acquire period"; the parameters are re-read because
            // a client may have changed them during the frame.
            let num_time_points = base
                .get_int32_param(sim.num_time_points, 0)
                .unwrap_or(0)
                .max(0);
            num_time_points as f64 * base.get_float64_param(sim.time_step, 0).unwrap_or(0.0)
        }) else {
            return;
        };
        if delay > 0.0 {
            rt::sleep(Duration::from_secs_f64(delay)).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_rs::ad_core::ndarray::{NDDataType, NDDataView};

    /// A `[MAX_SIGNALS, n]` array whose element `(i, j)` is `100*i + j`, so a
    /// correct extraction of signal `j` is `[j, 100+j, 200+j, ...]`.
    fn fixture(pool: &DriverPool, n: usize) -> DriverArray {
        let mut image = pool
            .alloc(
                vec![NDDimension::new(MAX_SIGNALS), NDDimension::new(n)],
                NDDataType::Float64,
            )
            .unwrap();
        let data: Vec<f64> = (0..n)
            .flat_map(|i| (0..MAX_SIGNALS).map(move |j| (100 * i + j) as f64))
            .collect();
        let mut frame = image.fill();
        frame
            .data_mut()
            .as_mut_slice::<f64>()
            .unwrap()
            .copy_from_slice(&data);
        frame.set_unique_id(42);
        image
    }

    #[test]
    fn each_signal_is_taken_with_a_stride_of_max_signals() {
        let pool = DriverPool::standalone(0);
        let image = fixture(&pool, 5);
        for j in 0..MAX_SIGNALS {
            let array = extract_signal(&pool, &image, j).unwrap();
            let got = match array.data().view() {
                NDDataView::F64(v) => v.to_vec(),
                other => panic!("expected F64, got {:?}", other.data_type()),
            };
            let want: Vec<f64> = (0..5).map(|i| (100 * i + j) as f64).collect();
            assert_eq!(got, want, "signal {j}");
        }
    }

    #[test]
    fn the_extracted_signal_is_one_dimensional_with_the_time_point_count() {
        let pool = DriverPool::standalone(0);
        let image = fixture(&pool, 5);
        let array = extract_signal(&pool, &image, 3).unwrap();
        assert_eq!(array.dims.len(), 1);
        assert_eq!(array.dims[0].size, 5);
    }

    #[test]
    fn the_extracted_signal_carries_the_parent_unique_id() {
        // `NDArrayPool::convert` does not copy `unique_id`; `extract_signal`
        // restores C's behaviour.
        let pool = DriverPool::standalone(0);
        let image = fixture(&pool, 4);
        assert_eq!(extract_signal(&pool, &image, 0).unwrap().unique_id, 42);
    }

    #[test]
    fn the_extracted_signal_keeps_the_source_data_type() {
        let pool = DriverPool::standalone(0);
        let mut image = pool
            .alloc(
                vec![NDDimension::new(MAX_SIGNALS), NDDimension::new(3)],
                NDDataType::Int16,
            )
            .unwrap();
        image
            .fill()
            .data_mut()
            .as_mut_slice::<i16>()
            .unwrap()
            .fill(7);
        let array = extract_signal(&pool, &image, 2).unwrap();
        assert_eq!(array.data().data_type(), NDDataType::Int16);
    }
}
