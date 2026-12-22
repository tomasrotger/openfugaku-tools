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

#[test]
fn a_still_readout_writes_the_scene_as_packed_bayer_samples() {
    use fujimod_emulator_image_formation::{optics, radiometric::Renderer};
    use fujimod_emulator_imaging::exposure::{Calibration, Exposure};
    use fujimod_emulator_imaging::optics::{Illumination, Spec};
    use fujimod_emulator_imaging::scene::frames::Pixels;
    use fujimod_emulator_imaging::scene::{Frame, FramePixels, ImageFrames, SensorFrames};
    use std::sync::{Arc, Mutex};
    // Left half red, right half blue; the lower rows are black.
    let pixels: Vec<u8> = (0..8)
        .flat_map(|y| {
            (0..12).flat_map(move |x| match (y < 4, x < 6) {
                (true, true) => [255, 0, 0],
                (true, false) => [0, 0, 255],
                _ => [0; 3],
            })
        })
        .collect();
    let mut sensor =
        SensorFrames::new(Frame::new(12, 8, FramePixels::Rgb24(pixels.into())).unwrap());
    sensor.latch(10).unwrap();
    let projection = optics::Projection::new(
        Spec {
            focus: "focus".into(),
            focal_length_mm: 23.,
            subject_distance_mm: 1e9,
            sensor_width_mm: 23.6,
            relative_illumination: Illumination::Uniform,
        },
        Default::default(),
    )
    .unwrap();
    let image = Renderer::new(
        Calibration {
            full_scale: 16380,
            reference_white: [256; 3],
            saturation_lux_seconds: 1.,
            color_sample_weights: [1, 2, 1],
        },
        Arc::new(Mutex::new(sensor)),
        Arc::new(Mutex::new(Exposure {
            seconds: 0.01,
            analog_gain: 1.,
        })),
        Arc::new(Mutex::new(4.)),
        Arc::default(),
        Some(projection),
    )
    .unwrap()
    .capture()
    .unwrap()
    .unwrap();
    let images = ImageFrames::new(fujimod_emulator_imaging::analysis::ImageLayout {
        width: 12,
        height: 8,
        stride: 24,
    })
    .unwrap();
    images.0.lock().unwrap().pixels = Pixels::Sensor(image);
    let options: Options = serde_json::from_value(json!({
        "registers": {"base": BASE, "size": 0x1000},
        "pixel_clock_hz": 54_000_000, "ticks_per_second": 24_000_000, "idle_frame_ticks": 800_000,
        "sync": [],
        "sensor": {"address": 2, "shutter": 8, "gains": [0x1d, 0x1f, 0x21, 0x23], "gain_full": 4095},
        "still": {"width": 12, "height": 8, "cfa": [0, 1, 1, 2], "black": 256, "completion_ticks": 500, "closing_delay_seconds": 0.002,
                  "line": {"Core": {"core": 0, "line": 32}}},
    }))
    .unwrap();
    let mut d = ExrSensorControl::new(
        options,
        Wiring {
            exposure: Default::default(),
            edges: Default::default(),
            images: Some(images),
        },
    )
    .unwrap();
    let mut h = TestHost::new();
    for (o, v) in [(0x4a4, 0x4000_4000), (0x4ac, 24), (0x4, 1)] {
        write(&mut d, &mut h, BASE + o, v);
    }
    assert_eq!(h.ram[0x4000..0x4100], [0; 256]);
    write(&mut d, &mut h, BASE + 0x4a0, 0x1030_0000);
    // The readout's own frame: 2948 lines of 2254 clocks, set just before.
    write(&mut d, &mut h, BASE + 0x70, 11 << 16 | 2253);
    write(&mut d, &mut h, BASE + 0x74, 1 << 16 | 2947);
    write(&mut d, &mut h, BASE + 4, 0x10001);
    advance(&mut d, &mut h, 499);
    assert_eq!(h.irqs, []);
    advance_from_checkpoint(&mut d, &mut h, 500);
    assert_eq!(h.irqs, [(0, 32)]);
    // Not the 800,000 ticks of the frame before it.
    assert_eq!(d.next_deadline(500), Some(2948 * 2254 * 4 / 9));
    let sample = |x: usize, y: usize| {
        let p = &h.ram[0x4000 + y * 24 + x / 2 * 3..][..3];
        if x & 1 == 0 {
            u16::from(p[0]) | u16::from(p[1] & 15) << 8
        } else {
            u16::from(p[1] >> 4) | u16::from(p[2]) << 4
        }
    };
    // Away from the edges between colors.
    for (x, y, lit) in [
        (2, 0, true),
        (3, 1, false),
        (3, 0, false),
        (8, 0, false),
        (9, 1, true),
        (2, 6, false),
    ] {
        assert_eq!(sample(x, y) > 1000, lit, "{x},{y} = {}", sample(x, y));
    }
    assert_eq!(sample(2, 7), 256);
}

/// The lines the X100 2.11 firmware programs for four requested times: frame
/// lines, shutter line, frames between the two and comparator line.
#[test]
fn the_leaf_shutter_closes_the_requested_exposure() {
    const LINE: f64 = 2254. / 54e6;
    for (seconds, frame, shutter, extra, close) in [
        (0.087778, 598, 558, 4, 220),
        (0.021944, 598, 341, 1, 220),
        (0.005602, 464, 1, 0, 87),
        (0.001420, 424, 61, 0, 46),
    ] {
        let exposure = ExposureHandle::default();
        let options: Options = serde_json::from_value(json!({
            "registers": {"base": BASE, "size": 0x1000, "rules": [{"offset": 0x7c, "clear": 1}]},
            "pixel_clock_hz": 54_000_000, "ticks_per_second": 24_000_000,
            "idle_frame_ticks": 800_000,
            "sync": [{"line": {"Core": {"core": 0, "line": 35}}, "per_mille": 0}],
            "sensor": {"address": 2, "shutter": 8, "gains": [0x1d, 0x1f, 0x21, 0x23],
                       "gain_full": 4095},
            "still": {"width": 12, "height": 8, "cfa": [0, 1, 1, 2], "completion_ticks": 500,
                      "line": {"Core": {"core": 0, "line": 32}},
                      "closing_delay_seconds": 0.00203},
        }))
        .unwrap();
        let mut d = ExrSensorControl::new(
            options,
            Wiring {
                exposure: exposure.clone(),
                edges: Default::default(),
                images: Some(
                    fujimod_emulator_imaging::scene::ImageFrames::new(
                        fujimod_emulator_imaging::analysis::ImageLayout {
                            width: 12,
                            height: 8,
                            stride: 24,
                        },
                    )
                    .unwrap(),
                ),
            },
        )
        .unwrap();
        let mut h = TestHost::new();
        advance(&mut d, &mut h, 0);
        write(&mut d, &mut h, BASE + 0x58, 0);
        write(&mut d, &mut h, BASE + 0x70, 11 << 16 | 2253);
        write(&mut d, &mut h, BASE + 0x74, 1 << 16 | (frame - 1));
        let [low, high] = u16::to_le_bytes(shutter);
        send(&mut d, &mut h, [2, 8, low]);
        send(&mut d, &mut h, [2, 9, high]);
        write(&mut d, &mut h, BASE + 0xa0, 0x4003);
        write(&mut d, &mut h, BASE + 0xa4, 0x8cc << 16 | close);
        // Short times arm it before the frames restart, and some time passes.
        advance(&mut d, &mut h, 16_000);
        if extra == 0 {
            write(&mut d, &mut h, BASE + 0xa0, 0x14003);
        }
        advance(&mut d, &mut h, 32_000);
        write(&mut d, &mut h, BASE + 0x58, 1);
        // Long times arm the comparator at a later frame's interrupt.
        for _ in 0..extra {
            assert_eq!(h.irqs, []);
            let edge = d.next_deadline(h.now).unwrap();
            advance_from_checkpoint(&mut d, &mut h, edge);
            assert_eq!(h.irqs, [(0, 35)]);
            h.irqs.clear();
        }
        if extra != 0 {
            write(&mut d, &mut h, BASE + 0xa0, 0x14003);
        }
        while h.irqs.is_empty() {
            let next = d.next_deadline(h.now).unwrap();
            advance_from_checkpoint(&mut d, &mut h, next);
        }
        let taken = exposure.lock().unwrap().seconds;
        assert!((taken - seconds).abs() < 1.2 * LINE, "{seconds}: {taken}");
        // The next frame is an ordinary one again.
        h.irqs.clear();
        while h.irqs.is_empty() {
            let next = d.next_deadline(h.now).unwrap();
            advance(&mut d, &mut h, next);
        }
        let live = exposure.lock().unwrap().seconds;
        assert!((live - f64::from(frame - u32::from(shutter)) * LINE).abs() < 1e-9);
    }
}
