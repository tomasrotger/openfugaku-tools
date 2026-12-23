use crate::exr_still::{ExrStillEngine, Options};
use fujimod_emulator_devices::test_host::*;
use serde_json::json;

const BASE: u64 = 0xfff31000;
const PARAMETERS: u64 = 0xfff21000;

fn load(d: &mut ExrStillEngine, h: &mut TestHost, words: &[(u64, u32)]) {
    for &(offset, value) in words {
        write(d, h, PARAMETERS + offset, value);
    }
}

fn engine(kind: &str) -> ExrStillEngine {
    let options: Options = serde_json::from_value(json!({
        "engine": kind, "cfa": [0, 1, 1, 2], "parameters": PARAMETERS,
        "registers": {"base": BASE, "size": 0x1000, "rules": [{"offset": 0, "set": 0x10001}],
            "triggers": [{"offset": 4, "mask": 15, "line": {"Core": {"core": 0, "line": 45}},
                "delay_ticks": 100}]},
    }))
    .unwrap();
    ExrStillEngine::new(options).unwrap()
}

fn run(d: &mut ExrStillEngine, h: &mut TestHost, words: &[(u64, u32)]) {
    for &(offset, value) in words {
        write(d, h, BASE + offset, value);
    }
}

fn pack(samples: &[u16]) -> Vec<u8> {
    samples
        .as_chunks::<2>()
        .0
        .iter()
        .flat_map(|&[a, b]| [a as u8, (a >> 8) as u8 | (b as u8) << 4, (b >> 4) as u8])
        .collect()
}

/// A flat Bayer field of one linear color, `lines` of `pitch` samples.
fn field(h: &mut TestHost, at: usize, pitch: usize, lines: usize, rgb: [u16; 3]) {
    for y in 0..lines {
        let line: Vec<u16> = (0..pitch).map(|x| rgb[(x & 1) + (y & 1)]).collect();
        h.ram[at + y * pitch / 2 * 3..][..pitch / 2 * 3].copy_from_slice(&pack(&line));
    }
}

fn unpack(bytes: &[u8]) -> Vec<u16> {
    bytes
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|&[a, b, c]| {
            [
                u16::from(a) | u16::from(b & 15) << 8,
                u16::from(b >> 4) | u16::from(c) << 4,
            ]
        })
        .collect()
}

#[test]
fn raw_tiles_join_at_their_columns_and_skip_the_margin() {
    let (mut d, mut h) = (engine("raw"), TestHost::new());
    // 16 samples a line; the picture is 8 x 2 at column 4, row 1.
    for y in 0..4u16 {
        let line: Vec<u16> = (0..16).map(|x| y * 256 + x).collect();
        h.ram[0x1000 + usize::from(y) * 24..][..24].copy_from_slice(&pack(&line));
    }
    let common = [
        (0x3c, 0x4000_1000),
        (0x48, 0x4000_2000),
        (0x30, 16),
        (0x38, 10 << 16),
    ];
    run(&mut d, &mut h, &common);
    for (input, output, width) in [(2, 0, 6), (8, 6, 2)] {
        run(
            &mut d,
            &mut h,
            &[
                (0x18, input << 16),
                (0x1c, output << 16),
                (0x20, width << 16 | 2),
                (0x2c, 2 << 16 | 1),
                (4, 1),
            ],
        );
    }
    for y in 0..2 {
        let line: Vec<u16> = (4..12).map(|x| (y as u16 + 1) * 256 + x).collect();
        assert_eq!(h.ram[0x2000 + y * 15..][..12], pack(&line)[..]);
    }
    advance(&mut d, &mut h, 100);
    assert_eq!(h.irqs.len(), 2);
}

/// The matrix the X100 2.11 firmware loads for a neutral scene.
const MATRIX: [(u64, u32); 7] = [
    (0x100, 0x10),
    (0x118, 0x1ed2_050b),
    (0x11c, 0x23),
    (0x120, 0x0433_1fe9),
    (0x124, 0x1fe4),
    (0x128, 0x1f05_0019),
    (0x12c, 0x4e2),
];

#[test]
fn the_matrix_keeps_grays_and_mixes_colors_on_their_own_sites() {
    for (input, output) in [
        ([1000, 1000, 1000], [1000, 1000, 1000]),
        // 1291, -302, 35; -23, 1075, -28; 25, -251, 1250 over 1024.
        ([2000, 1000, 500], [2244, 991, 414]),
    ] {
        let (mut d, mut h) = (engine("raw"), TestHost::new());
        load(&mut d, &mut h, &MATRIX);
        field(&mut h, 0x1000, 16, 8, input);
        run(
            &mut d,
            &mut h,
            &[
                (0x3c, 0x1000),
                (0x48, 0x2000),
                (0x30, 16),
                (0x38, 8 << 16),
                (0x20, 8 << 16 | 4),
                (0x2c, 4 << 16 | 2),
                (4, 1),
            ],
        );
        let line = unpack(&h.ram[0x2000..0x200c]);
        assert_eq!(line, [output[0], output[1]].repeat(4));
        let line = unpack(&h.ram[0x200c..0x2018]);
        assert_eq!(line, [output[1], output[2]].repeat(4));
    }
}

/// The gains the X100 2.11 firmware loads under a warm light.
#[test]
fn white_balance_turns_a_tinted_gray_neutral_when_enabled() {
    let develop = |enable: u32| {
        let (mut d, mut h) = (engine("raw"), TestHost::new());
        let page = fujimod_emulator_imaging::exr2_isp::parameters::ParameterHandle::default();
        d.attach_white_balance(page.clone());
        for (offset, value) in [(0, enable), (0x48, 0x0166_012e), (0x4c, 0x03a4_012e)] {
            page.lock().unwrap().words[offset / 4] = value;
        }
        // A gray seen as 256 / (358, 302, 932) of its level, 1000.
        field(&mut h, 0x1000, 16, 8, [715, 848, 275]);
        run(
            &mut d,
            &mut h,
            &[
                (0x3c, 0x1000),
                (0x48, 0x2000),
                (0x30, 16),
                (0x38, 8 << 16),
                (0x20, 8 << 16 | 4),
                (0x2c, 4 << 16 | 2),
                (4, 1),
            ],
        );
        let lines = unpack(&h.ram[0x2000..0x2018]);
        [lines[0], lines[1], lines[9]]
    };
    assert_eq!(develop(0x1000_0001), [715, 848, 275]);
    assert_eq!(develop(0x1100_0001), [1000, 1000, 1001]);
}

#[test]
fn black_is_subtracted_before_the_white_balance_when_enabled() {
    let develop = |enable: u32| {
        let (mut d, mut h) = (engine("raw"), TestHost::new());
        let page = fujimod_emulator_imaging::exr2_isp::parameters::ParameterHandle::default();
        d.attach_white_balance(page.clone());
        for (offset, value) in [
            (0, enable),
            // Red and green, then blue and green.
            (4, 0x03e8_0400),
            (8, 0x03e8_0420),
            (0x48, 0x0200_0100),
            (0x4c, 0x0200_0100),
        ] {
            page.lock().unwrap().words[offset / 4] = value;
        }
        field(&mut h, 0x1000, 16, 8, [456, 656, 456]);
        run(
            &mut d,
            &mut h,
            &[
                (0x3c, 0x1000),
                (0x48, 0x2000),
                (0x30, 16),
                (0x38, 8 << 16),
                (0x20, 8 << 16 | 4),
                (0x2c, 4 << 16 | 2),
                (4, 1),
            ],
        );
        let lines = unpack(&h.ram[0x2000..0x2018]);
        [lines[0], lines[1], lines[9]]
    };
    assert_eq!(develop(0x1000_0000), [456, 656, 456]);
    assert_eq!(develop(0x1000_0001), [200, 406, 192]);
    assert_eq!(develop(0x1100_0001), [400, 406, 384]);
}

/// The correction the X100 2.11 firmware loads for a still at F2. A real
/// X100's picture is 1.06, 1.15 and 1.39 times brighter at these distances
/// than its RAW, over 1.01 at the center.
#[test]
fn lens_shading_grows_with_the_distance_from_the_programmed_center() {
    let develop = |column: u32, enable: u32| {
        let (mut d, mut h) = (engine("raw"), TestHost::new());
        let page = fujimod_emulator_imaging::exr2_isp::parameters::ParameterHandle::default();
        d.attach_white_balance(page.clone());
        for (offset, value) in [
            (0, enable),
            (0x24, column << 16 | 3),
            (0x2c, 0x0101_0098),
            (0x30, 0x0073_008d),
            (0x34, 0x0073_008d),
            (0x38, 0x0073_008d),
            (0x3c, 0x800),
            (0x40, 0x800),
            (0x44, 0x800),
        ] {
            page.lock().unwrap().words[offset / 4] = value;
        }
        field(&mut h, 0x1000, 16, 8, [1000; 3]);
        run(
            &mut d,
            &mut h,
            &[
                (0x3c, 0x1000),
                (0x48, 0x2000),
                (0x30, 16),
                (0x38, 8 << 16),
                (0x20, 8 << 16 | 4),
                (0x2c, 4 << 16 | 2),
                (4, 1),
            ],
        );
        unpack(&h.ram[0x2000..0x2018])[0]
    };
    assert_eq!(develop(4, 0x1001_0000), 1000);
    assert_eq!(develop(4 + 2432, 0x1000_0000), 1000);
    let seen = [1152, 1664, 2432].map(|distance| develop(4 + distance, 0x1001_0000));
    assert_eq!(seen, [1052, 1130, 1381]);
}

/// The scales the X100 2.11 firmware loads, with red up and blue down away from
/// the center, as in a real X100's map.
#[test]
fn the_color_map_is_centered_and_interpolated() {
    let develop = |column: u32, enable: u32| {
        let (mut d, mut h) = (engine("raw"), TestHost::new());
        let page = fujimod_emulator_imaging::exr2_isp::parameters::ParameterHandle::default();
        d.attach_white_balance(page.clone());
        for (offset, value) in [
            (0, enable),
            (0x24, column << 16 | 3),
            (0x28, 0x01da_02cc),
            (0x2c, 0x0101_0098),
        ] {
            page.lock().unwrap().words[offset / 4] = value;
        }
        for entry in 0..256 {
            let inner = (6..10).contains(&(entry % 16));
            let (red, blue) = if inner { (256, 256) } else { (268, 252) };
            let words = &mut page.lock().unwrap().words;
            words[(0x800 + entry * 8) / 4] = red << 16 | 256;
            words[(0x804 + entry * 8) / 4] = blue << 16 | 256;
        }
        field(&mut h, 0x1000, 16, 8, [2560; 3]);
        run(
            &mut d,
            &mut h,
            &[
                (0x3c, 0x1000),
                (0x48, 0x2000),
                (0x30, 16),
                (0x38, 8 << 16),
                (0x20, 8 << 16 | 4),
                (0x2c, 4 << 16 | 2),
                (4, 1),
            ],
        );
        let lines = unpack(&h.ram[0x2000..0x2018]);
        [lines[0], lines[1], lines[9]]
    };
    assert_eq!(develop(4, 0x1002_0000), [2560, 2560, 2560]);
    assert_eq!(develop(4 + 2000, 0x1000_0000), [2560, 2560, 2560]);
    // 1.5 entries out is the last neutral one, 2.5 the first other one.
    let entry = |halves: u32| (halves << 17) / 474;
    assert_eq!(develop(4 + entry(3), 0x1002_0000), [2560, 2560, 2560]);
    assert_eq!(develop(4 + entry(4), 0x1002_0000), [2620, 2560, 2540]);
    assert_eq!(develop(4 + entry(6), 0x1002_0000), [2680, 2560, 2520]);
}

/// The gain and tone curve the X100 2.11 firmware loads at its defaults.
const TONE: [(u64, u32); 27] = [
    (0x100, 1),
    (0x104, 0x0c0e_0600),
    (0x108, 0x037e_037e),
    (0x10c, 0x037e_037e),
    (0x110, 0x0372_037e),
    (0x114, 0x0356_036a),
    (0x118, 0x0340_034e),
    (0x11c, 0x0312_0324),
    (0x120, 0x02dc_0300),
    (0x124, 0x02c8_02d6),
    (0x128, 0x022e_02a0),
    (0x12c, 0x0200),
    (0x130, 0x6555_4322),
    (0x134, 6),
    (0x138, 0x0259_0000),
    (0x13c, 0x0495_0326),
    (0x140, 0x0709_05da),
    (0x144, 0x0a6f_082b),
    (0x148, 0x0e6a_0c7f),
    (0x14c, 0x157f_1241),
    (0x150, 0x1dfe_1858),
    (0x154, 0x2597_2212),
    (0x158, 0x2bc5_290d),
    (0x15c, 0x305f_2e0b),
    (0x160, 0x33bb_321c),
    (0x164, 0x390f_36de),
    (0x168, 0x3cf2_3b05),
];

#[test]
fn the_tone_curve_lifts_shadows_and_reaches_white() {
    let level = |value: u16| {
        let (mut d, mut h) = (engine("color"), TestHost::new());
        load(&mut d, &mut h, &TONE);
        load(&mut d, &mut h, &[(0x16c, 0x3fff_3ea5)]);
        field(&mut h, 0x1000, 16, 6, [value; 3]);
        run(
            &mut d,
            &mut h,
            &[
                (0x38, 0x1000),
                (0x40, 0x4000),
                (0x30, 16),
                (0x34, 8 << 16),
                (0x20, 8 << 16 | 2),
                (0x2c, 2 << 16 | 2),
                (4, 8),
            ],
        );
        assert!(h.ram[0x4000..0x4010].iter().all(|&v| v == h.ram[0x4000]));
        h.ram[0x4000]
    };
    let levels = [0, 64, 276, 737, 2048, 4095].map(level);
    assert_eq!((levels[0], levels[5]), (0, 255));
    assert!(levels.windows(2).all(|w| w[0] < w[1]), "{levels:?}");
    // 276 x 1.72 = 475, in the fourth segment (256..512): 0xe6a to 0x1858.
    assert!((88..=93).contains(&levels[2]), "{levels:?}");
}

#[test]
fn color_differences_follow_their_gains() {
    let picture = |words: &[(u64, u32)]| {
        let (mut d, mut h) = (engine("color"), TestHost::new());
        load(&mut d, &mut h, words);
        for y in 0..8usize {
            for x in 0..16 {
                h.ram[0x4000 + y * 16 + x] = [160, 100, 80][(x & 1) + (y & 1)];
            }
        }
        run(
            &mut d,
            &mut h,
            &[
                (0x38, 0x4000),
                (0x40, 0x6000),
                (0x30, 16),
                (0x34, 8 << 16),
                (0x20, 8 << 16 | 4),
                (0x2c, 3 << 16 | 2),
                (4, 1),
            ],
        );
        let pairs = h.ram[0x6000..0x6040].as_chunks::<4>().0;
        assert!(pairs.iter().all(|p| p == &pairs[0]));
        pairs[0]
    };
    // Luma 116: differences 44 and -36.
    assert_eq!(picture(&[]), [116, 116, 107, 159]);
    // 1390 and 31, 1304 and 58 over 1024: 58 and -44, then 41 and -25.
    let boosted = [(0x520, 1), (0x524, 0x001f_056e), (0x528, 0x003a_0518)];
    assert_eq!(picture(&boosted), [116, 116, 103, 169]);
    // The X100 2.11 firmware's lines: 224 + 64 * 116 / 256 = 253 of 256 here.
    let curve = [
        (0x560, 0xe6c0_8040),
        (0x564, 0x00d0_0080),
        (0x568, 0x00e0_0040),
        (0x56c, 0x0100_0000),
        (0x570, 0x0130_07c0),
        (0x574, 0x01dc_0700),
    ];
    let mut faded = boosted.to_vec();
    faded.extend(curve);
    assert_eq!(picture(&faded), [116, 116, 103, 168]);
    let (mut d, mut h) = (engine("color"), TestHost::new());
    load(&mut d, &mut h, &faded);
    let gain = d.color_gain();
    assert_eq!(
        [0, 63, 64, 127, 128, 191, 192, 229, 230, 255].map(|v| gain[v]),
        [208, 239, 240, 255, 256, 256, 256, 246, 246, 221]
    );
}

/// The filters the X100 2.11 firmware loads at ISO 200, across an edge from 80
/// to 180. The bright side stops at 45 quarters of a level, the dark side goes on.
#[test]
fn detail_filters_sharpen_an_edge_and_hold_back_its_bright_side() {
    let line = |words: &[(u64, u32)]| {
        let (mut d, mut h) = (engine("color"), TestHost::new());
        load(&mut d, &mut h, words);
        for y in 0..24usize {
            for x in 0..48 {
                h.ram[0x4000 + y * 48 + x] = if x < 24 { 80 } else { 180 };
            }
        }
        run(
            &mut d,
            &mut h,
            &[
                (0x38, 0x4000),
                (0x40, 0x6000),
                (0x30, 48),
                (0x34, 32 << 16),
                (0x20, 28 << 16 | 4),
                (0x2c, 10 << 16 | 9),
                (4, 1),
            ],
        );
        // Two luminances lead each group of four bytes.
        [18, 21, 22, 25, 26, 29].map(|x| h.ram[0x6000 + (x - 10) / 2 * 4 + (x & 1)])
    };
    let filter = [
        (0x500, 0x0111_1111),
        (0x504, 0x0094_0298),
        (0x508, 0x0799_0021),
        (0x50c, 0x0010_07e9),
        (0x510, 0x000c_0037),
        (0x514, 0x0005_07f7),
        (0x518, 0x07fc_07ed),
        (0x51c, 0x07fe_0003),
    ];
    let mut both = filter.to_vec();
    both.extend([
        (0x700, 0x101),
        (0x704, 0x000e_0100),
        (0x708, 0x03f0_03c5),
        (0x70c, 0x0011_03f5),
        (0x710, 2),
        (0x718, 0x0096_6432),
        (0x71c, 0x0404_0404),
        (0x720, 0x7d2d),
        (0x72c, 0x2a),
    ]);
    assert_eq!(line(&[]), [80, 80, 80, 180, 180, 180]);
    // The filter's terms sum to 1020 of 1024.
    assert_eq!(line(&filter), [80, 79, 79, 180, 180, 179]);
    // 17 darker, but only 11 brighter.
    assert_eq!(line(&both), [80, 79, 62, 191, 180, 179]);
}

/// At high ISO the X100 2.11 firmware moves the picture in the same buffer, in
/// two tiles, up by the margin's rows.
#[test]
fn a_finished_picture_moves_out_of_its_margin_in_place() {
    let (mut d, mut h) = (engine("color"), TestHost::new());
    let (pitch, lines) = (32usize, 12usize);
    let sample = |x: usize, y: usize| [(y * 16 + x / 2) as u8, x as u8];
    for y in 0..lines {
        for x in 0..pitch {
            h.ram[0x4040 + (y * pitch + x) * 2..][..2].copy_from_slice(&sample(x, y));
        }
    }
    for (first, last) in [(0u32, 16u32), (16, 24)] {
        run(
            &mut d,
            &mut h,
            &[
                (0x38, 0x4040),
                (0x40, 0x4000),
                (0x30, 32),
                (0x34, 32 << 16),
                (0x1c, first << 16),
                (0x20, last << 16 | 6),
                (0x2c, 4 << 16 | 3),
                (4, 32),
            ],
        );
    }
    for y in 0..6 {
        for x in 0..24 {
            let at = 0x4000 + (y * pitch + x) * 2;
            assert_eq!(h.ram[at..at + 2], sample(x + 4, y + 3), "{x},{y}");
        }
    }
}

#[test]
fn a_tile_past_its_line_refuses() {
    let (mut d, mut h) = (engine("raw"), TestHost::new());
    run(
        &mut d,
        &mut h,
        &[(0x30, 16), (0x38, 16 << 16), (0x20, 20 << 16 | 1)],
    );
    let mut cx = h.cx();
    fujimod_emulator_devices::Device::write(&mut d, &mut cx, BASE + 4, 4, 1);
    assert!(cx.refusal().unwrap().contains("leaves its line"));
}
