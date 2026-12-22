use crate::exr_sensor::{ExrSensorControl, Options, Wiring};
use fujimod_emulator_devices::Device;
use fujimod_emulator_devices::test_host::*;
use fujimod_emulator_imaging::exposure::ExposureHandle;
use fujimod_emulator_imaging::scene::FramePhases;
use serde_json::json;

const BASE: u64 = 0xfff10000;
const RECORD: usize = 0x2660;

fn device() -> (ExrSensorControl, ExposureHandle, FramePhases) {
    let (exposure, edges) = (ExposureHandle::default(), FramePhases::default());
    let options: Options = serde_json::from_value(json!({
        "registers": {"base": BASE, "size": 0x1000, "rules": [{"offset": 0x7c, "clear": 1}]},
        "pixel_clock_hz": 54_000_000, "ticks_per_second": 24_000_000, "idle_frame_ticks": 800_000,
        "sync": [{"line": {"Core": {"core": 0, "line": 35}}, "per_mille": 0},
                 {"line": {"Core": {"core": 0, "line": 33}}, "per_mille": 250}],
        "sensor": {"address": 2, "shutter": 8, "gains": [0x1d, 0x1f, 0x21, 0x23], "gain_full": 4095},
    }))
    .unwrap();
    let wiring = Wiring {
        exposure: exposure.clone(),
        edges: edges.clone(),
        images: None,
    };
    (
        ExrSensorControl::new(options, wiring).unwrap(),
        exposure,
        edges,
    )
}

/// One record as the X100 2.11 firmware sends it.
fn send(d: &mut ExrSensorControl, h: &mut TestHost, record: [u8; 3]) {
    h.ram[RECORD..RECORD + 3].copy_from_slice(&record);
    for (o, v) in [
        (0x80, 2),
        (0x84, 2),
        (0x320, 0x8010_1000),
        (0x324, 0x4000_0000 | RECORD as u32),
        (0x328, 0),
        (0x304, 0x10001),
        (0x7c, 1),
    ] {
        write(d, h, BASE + o, v);
    }
    assert_eq!(read(d, h, BASE + 0x7c), 0);
    write(d, h, BASE + 0x304, 0);
}

fn program(d: &mut ExrSensorControl, h: &mut TestHost, lines: u32, shutter: u16, gain: u16) {
    write(d, h, BASE + 0x70, 11 << 16 | 899);
    write(d, h, BASE + 0x74, 1 << 16 | (lines - 1));
    let [low, high] = shutter.to_le_bytes();
    send(d, h, [2, 8, low]);
    send(d, h, [2, 9, high]);
    let [low, high] = gain.to_le_bytes();
    for register in [0x1d, 0x1f, 0x21, 0x23] {
        send(d, h, [2, register, low]);
        send(d, h, [2, register + 1, high]);
    }
}

#[test]
fn commands_and_frame_timing_set_the_next_frames_exposure() {
    let (mut d, exposure, edges) = device();
    let mut h = TestHost::new();
    advance(&mut d, &mut h, 0);
    // Values the firmware sent for 1/388 s at gain 2.09, 1200 lines a frame.
    program(&mut d, &mut h, 1200, 0x415, 0x855);
    advance(&mut d, &mut h, 800_000);
    assert_eq!(h.irqs, [(0, 35)]);
    assert_eq!(
        edges.lock().unwrap()[0].map(|e| (e.index, e.tick)),
        Some((1, 800_000))
    );
    // The frame that just ended was taken before the registers were set.
    assert_eq!(exposure.lock().unwrap().seconds, 0.);
    // 1200 lines of 900 clocks at 54 MHz are 20 ms, 480,000 ticks.
    advance(&mut d, &mut h, 800_000 + 119_999);
    assert_eq!(h.irqs, [(0, 35)]);
    advance_from_checkpoint(&mut d, &mut h, 800_000 + 120_000);
    assert_eq!(h.irqs, [(0, 35), (0, 33)]);
    program(&mut d, &mut h, 2100, 0x60a, 0);
    advance_from_checkpoint(&mut d, &mut h, 1_280_000);
    let taken = *exposure.lock().unwrap();
    assert!((taken.seconds - 155. * 900. / 54e6).abs() < 1e-12);
    assert!((taken.analog_gain - 4095. / (4095. - 2133.)).abs() < 1e-9);
    // The longer frame starts at this edge: 35 ms.
    assert_eq!(edges.lock().unwrap()[0].map(|e| e.tick), Some(1_280_000));
    advance(&mut d, &mut h, 1_280_000 + 210_000);
    advance(&mut d, &mut h, 1_280_000 + 840_000);
    let taken = *exposure.lock().unwrap();
    assert!((taken.seconds - 554. * 900. / 54e6).abs() < 1e-12);
    assert_eq!(taken.analog_gain, 1.);
    assert_eq!(
        edges.lock().unwrap()[0].map(|e| (e.index, e.tick)),
        Some((3, 2_120_000))
    );
}

#[test]
fn frames_start_from_the_deadlines_the_device_announces() {
    let (mut d, _, edges) = device();
    let mut h = TestHost::new();
    let mut now = 5;
    while now < 1_700_000 {
        // The machine asks again after other events, before the deadline.
        now = d.next_deadline(now).unwrap().min(now + 100_000);
        advance(&mut d, &mut h, now);
    }
    assert_eq!(
        edges.lock().unwrap()[0].map(|e| (e.index, e.tick)),
        Some((2, 1_600_005))
    );
    assert_eq!(h.irqs, [(0, 35), (0, 33), (0, 35)]);
}

#[test]
fn a_shutter_past_the_frame_exposes_nothing() {
    let (mut d, exposure, _) = device();
    let mut h = TestHost::new();
    advance(&mut d, &mut h, 0);
    program(&mut d, &mut h, 1200, 1300, 0);
    for tick in [800_000, 1_280_000] {
        advance(&mut d, &mut h, tick);
    }
    assert_eq!(exposure.lock().unwrap().seconds, 0.);
}

#[test]
fn transfers_outside_the_known_record_refuse() {
    let refusal = |setup: &[(u64, u32)], record: [u8; 3]| {
        let (mut d, ..) = device();
        let mut h = TestHost::new();
        h.ram[RECORD..RECORD + 3].copy_from_slice(&record);
        for &(o, v) in &[
            (0x84, 2),
            (0x320, 0x8010_1000),
            (0x324, RECORD as u32),
            (0x304, 0x10001),
        ] {
            write(&mut d, &mut h, BASE + o, v);
        }
        for &(o, v) in setup {
            write(&mut d, &mut h, BASE + o, v);
        }
        let mut cx = h.cx();
        d.write(&mut cx, BASE + 0x7c, 4, 1);
        cx.refusal().unwrap().to_string()
    };
    assert!(refusal(&[(0x304, 0)], [2, 8, 0]).contains("armed"));
    assert!(refusal(&[(0x84, 0x10002)], [2, 8, 0]).contains("three-byte"));
    assert!(refusal(&[], [0x81, 8, 0]).contains("unknown device 0x81"));
}
