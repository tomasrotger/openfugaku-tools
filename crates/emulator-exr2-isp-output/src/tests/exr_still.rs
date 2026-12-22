use crate::exr_still::{ExrStillEngine, Options};
use fujimod_emulator_devices::test_host::*;
use serde_json::json;

const BASE: u64 = 0xfff31000;

fn engine(kind: &str) -> ExrStillEngine {
    let options: Options = serde_json::from_value(json!({
        "engine": kind, "cfa": [0, 1, 1, 2],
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

#[test]
fn raw_tiles_join_at_their_columns_and_skip_the_margin() {
    let (mut d, mut h) = (engine("raw"), TestHost::new());
    // 16 samples a line; the picture is 8 x 2 at column 4, row 1.
    for y in 0..3u16 {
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

#[test]
fn a_flat_bayer_color_comes_out_as_that_color() {
    let (mut d, mut h) = (engine("color"), TestHost::new());
    // Linear RAW: red full, green a half, blue empty.
    for y in 0..8usize {
        let line: Vec<u16> = (0..16)
            .map(|x| match (y & 1, x & 1) {
                (0, 0) => 4095,
                (1, 1) => 0,
                _ => 2048,
            })
            .collect();
        h.ram[0x1000 + y * 24..][..24].copy_from_slice(&pack(&line));
    }
    run(
        &mut d,
        &mut h,
        &[
            (0x38, 0x1000),
            (0x40, 0x4000),
            (0x30, 16),
            (0x34, 16 << 16),
            (0x1c, 0),
            (0x20, 16 << 16 | 8),
            (0x2c, 0),
            (4, 8),
        ],
    );
    assert_eq!(h.ram[0x4000..0x4004], [255, 188, 255, 188]);
    assert_eq!(h.ram[0x4010..0x4014], [188, 0, 188, 0]);
    run(
        &mut d,
        &mut h,
        &[
            (0x38, 0x4000),
            (0x40, 0x6000),
            (0x34, 8 << 16),
            (0x20, 8 << 16 | 4),
            (0x2c, 3 << 16 | 2),
            (4, 1),
        ],
    );
    // sRGB (255, 188, 0) in full-range BT.601.
    for pair in h.ram[0x6000..0x6040].as_chunks::<4>().0 {
        assert_eq!(*pair, [187, 187, 23, 177]);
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
