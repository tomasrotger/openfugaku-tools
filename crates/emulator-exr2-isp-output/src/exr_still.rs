//! The two EXR image engines of a still (original X100 2.11).
//!
//! `raw`: +0x3c/+0x30 bits 15:0 are the packed 12-bit RAW and its pitch in
//! samples, +0x48/+0x38 bits 31:16 the output's. A job copies a tile: +0x1c is
//! its output column and row, +0x20 its width and height and +0x18 its input
//! column and row, before the filter margin in +0x2c.
//!
//! `color`: +0x38/+0x30 bits 15:0 are the input and its pitch in samples,
//! +0x40/+0x34 bits 31:16 the output's. +0x1c is the tile's first output
//! column and row, +0x20 the column and row after its last, and +0x2c the
//! filter margin. Start bit 3 turns packed 12-bit RAW into 8-bit samples; bit
//! 0 turns those into packed 4:2:2 pictures (Y0 Y1 Cb Cr).
//!
//! The register layout and the picture sizes come from one observed still. The
//! 8-bit form of the intermediate samples is inferred from its margins and
//! buffer spacing. Declared, not measured: no RAW correction, an sRGB tone
//! curve, nearest-neighbor averages for the missing colors and full-range
//! BT.601. The parameter tables are not read. Data moves when a job starts;
//! completion and every other start belong to the declared register stand-in.
use fujimod_emulator_devices::checkpoint::Checkpoint;
use fujimod_emulator_devices::exr::register_stub::{self, RegisterStub};
use fujimod_emulator_devices::{Cx, Device};
use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Engine {
    Raw,
    Color,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Options {
    pub registers: register_stub::Options,
    pub engine: Engine,
    /// Color (0 red, 1 green, 2 blue) of the 2 x 2 samples at the input address.
    pub cfa: [u8; 4],
}

const WORDS: usize = 0x60 / 4;

pub struct ExrStillEngine {
    engine: Engine,
    cfa: [u8; 4],
    base: u64,
    registers: RegisterStub,
    words: Vec<u32>,
    jobs: u64,
}

/// Eight-bit sRGB code of each 12-bit linear sample.
fn tone_curve() -> Vec<u8> {
    (0..4096)
        .map(|v| {
            let linear = f64::from(v) / 4095.;
            let code = if linear <= 0.003_130_8 {
                linear * 12.92
            } else {
                1.055 * libm::pow(linear, 1. / 2.4) - 0.055
            };
            libm::rint(code * 255.) as u8
        })
        .collect()
}

fn unpack12(bytes: &[u8]) -> impl Iterator<Item = u16> {
    bytes.as_chunks::<3>().0.iter().flat_map(|&[a, b, c]| {
        [
            u16::from(a) | u16::from(b & 15) << 8,
            u16::from(b >> 4) | u16::from(c) << 4,
        ]
    })
}

impl ExrStillEngine {
    pub fn new(options: Options) -> Result<Self, String> {
        if options.registers.size < 0x60 || options.cfa.iter().any(|&c| c > 2) {
            return Err("EXR still engine requires its registers and a Bayer layout".into());
        }
        if !(0..3).all(|c| options.cfa.contains(&c)) {
            return Err("EXR still engine layout lacks a color".into());
        }
        Ok(Self {
            engine: options.engine,
            cfa: options.cfa,
            base: options.registers.base,
            registers: RegisterStub::new(options.registers)?,
            words: vec![0; WORDS],
            jobs: 0,
        })
    }

    fn word(&self, offset: usize) -> u32 {
        self.words[offset / 4]
    }

    /// The high and low halves of a word.
    fn pair(&self, offset: usize) -> (usize, usize) {
        let word = self.word(offset);
        ((word >> 16) as usize, (word & 0xffff) as usize)
    }

    fn address(&self, offset: usize) -> u64 {
        u64::from(self.word(offset) & 0x0fff_ffff)
    }

    /// Tile column, row, width and height, and the input sample of its corner.
    fn tile(&self) -> Result<([usize; 4], [usize; 2]), String> {
        let ((x, y), (right, bottom)) = (self.pair(0x1c), self.pair(0x20));
        let margin = self.pair(0x2c);
        let (size, corner) = match self.engine {
            Engine::Raw => {
                let input = self.pair(0x18);
                (Some((right, bottom)), input)
            }
            Engine::Color => (right.checked_sub(x).zip(bottom.checked_sub(y)), (x, y)),
        };
        size.filter(|&(w, h)| w != 0 && h != 0 && w <= 0x2000 && h <= 0x2000)
            .map(|(w, h)| ([x, y, w, h], [corner.0 + margin.0, corner.1 + margin.1]))
            .ok_or_else(|| "EXR still engine tile is empty".into())
    }

    fn copy_raw(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], [from_x, from_y]) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x38).0);
        if (x | from_x | width | input | output) & 1 != 0
            || from_x + width > input
            || x + width > output
        {
            return Err("EXR RAW job splits a sample pair or leaves its line".into());
        }
        let mut line = vec![0; width / 2 * 3];
        for row in 0..height {
            let at = (from_y + row) * input / 2 * 3 + from_x / 2 * 3;
            cx.ram_read(self.address(0x3c) + at as u64, &mut line)?;
            let at = (y + row) * output / 2 * 3 + x / 2 * 3;
            cx.ram_write(self.address(0x48) + at as u64, &line)?;
        }
        Ok(())
    }

    fn tone(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], [from_x, from_y]) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x34).0);
        if (from_x | width | input) & 1 != 0 || from_x + width > input || x + width > output {
            return Err("EXR tone job splits a sample pair or leaves its line".into());
        }
        let curve = tone_curve();
        let mut line = vec![0; width / 2 * 3];
        for row in 0..height {
            let at = (from_y + row) * input / 2 * 3 + from_x / 2 * 3;
            cx.ram_read(self.address(0x38) + at as u64, &mut line)?;
            let samples: Vec<u8> = unpack12(&line).map(|v| curve[usize::from(v)]).collect();
            let at = (y + row) * output + x;
            cx.ram_write(self.address(0x40) + at as u64, &samples)?;
        }
        Ok(())
    }

    fn picture(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], [from_x, from_y]) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x34).0);
        if (x | width) & 1 != 0
            || from_x == 0
            || from_y == 0
            || from_x + width >= input
            || x + width > output
        {
            return Err("EXR color job splits a chroma pair or leaves its line".into());
        }
        // One sample around the tile completes every pixel's colors.
        let columns = width + 2;
        let mut lines = vec![0; columns * 3];
        let read = |cx: &Cx<'_>, row: usize, line: &mut [u8]| {
            cx.ram_read(self.address(0x38) + (row * input + from_x - 1) as u64, line)
        };
        read(cx, from_y - 1, &mut lines[columns..columns * 2])?;
        read(cx, from_y, &mut lines[columns * 2..])?;
        let mut picture = vec![0; width * 2];
        for row in 0..height {
            lines.copy_within(columns.., 0);
            read(cx, from_y + row + 1, &mut lines[columns * 2..])?;
            let pixel = |column: usize| {
                let (mut sums, mut counts) = ([0i32; 3], [0i32; 3]);
                let own = self.color(from_x + column, from_y + row);
                for dy in 0..3 {
                    for dx in 0..3 {
                        let color = self.color(from_x + column + dx + 1, from_y + row + dy + 1);
                        if color != own || (dx, dy) == (1, 1) {
                            sums[color] += i32::from(lines[dy * columns + column + dx]);
                            counts[color] += 1;
                        }
                    }
                }
                std::array::from_fn::<i32, 3, _>(|c| (sums[c] + counts[c] / 2) / counts[c].max(1))
            };
            for (pair, out) in picture.as_chunks_mut::<4>().0.iter_mut().enumerate() {
                let (a, b) = (pixel(pair * 2), pixel(pair * 2 + 1));
                let luma = |p: [i32; 3]| (p[0] * 19595 + p[1] * 38470 + p[2] * 7471 + 32768) >> 16;
                let chroma = |weights: [i32; 3]| {
                    let sum: i32 = (0..3).map(|c| (a[c] + b[c]) * weights[c]).sum();
                    ((sum + (257 << 16)) >> 17).clamp(0, 255) as u8
                };
                *out = [
                    luma(a) as u8,
                    luma(b) as u8,
                    chroma([-11059, -21709, 32768]),
                    chroma([32768, -27439, -5329]),
                ];
            }
            let at = ((y + row) * output + x) * 2;
            cx.ram_write(self.address(0x40) + at as u64, &picture)?;
        }
        Ok(())
    }

    fn color(&self, x: usize, y: usize) -> usize {
        usize::from(self.cfa[(y & 1) * 2 + (x & 1)])
    }
}

impl Device for ExrStillEngine {
    fn checkpoint(&self) -> Result<Checkpoint, String> {
        Ok(Checkpoint::encode(self.name(), &(&self.words, self.jobs))?
            .with_children(vec![self.registers.checkpoint()?]))
    }

    fn validate_checkpoint(&self, saved: &Checkpoint) -> Result<(), String> {
        let (words, _): (Vec<u32>, u64) = saved.decode(self.name())?;
        let [registers] = saved.children() else {
            return Err("EXR still engine checkpoint lacks its registers".into());
        };
        if words.len() != WORDS || !saved.blobs().is_empty() {
            return Err("EXR still engine checkpoint differs".into());
        }
        self.registers.validate_checkpoint(registers)
    }

    fn restore_checkpoint(&mut self, saved: &Checkpoint) -> Result<(), String> {
        self.validate_checkpoint(saved)?;
        self.registers.restore_checkpoint(&saved.children()[0])?;
        (self.words, self.jobs) = saved.decode(self.name())?;
        Ok(())
    }

    fn fingerprint(&self) -> Result<Value, String> {
        Ok(json!({"cfa": self.cfa, "state": self.save()}))
    }

    fn name(&self) -> &'static str {
        match self.engine {
            Engine::Raw => "exr-raw-engine",
            Engine::Color => "exr-color-engine",
        }
    }

    fn read(&mut self, cx: &mut Cx<'_>, address: u64, size: u8) -> u64 {
        self.registers.read(cx, address, size)
    }

    fn write(&mut self, cx: &mut Cx<'_>, address: u64, size: u8, value: u64) {
        self.registers.write(cx, address, size, value);
        let offset = address.wrapping_sub(self.base);
        if offset >= (WORDS * 4) as u64 {
            return;
        }
        if size != 4 {
            cx.unsupported("EXR still engine registers require whole words");
            return;
        }
        self.words[offset as usize / 4] = value as u32;
        if offset != 4 {
            return;
        }
        let result = match (self.engine, value) {
            (Engine::Raw, 1) => self.copy_raw(cx),
            (Engine::Color, 8) => self.tone(cx),
            (Engine::Color, 1) => self.picture(cx),
            _ => return,
        };
        match result {
            Ok(()) => self.jobs += 1,
            Err(error) => cx.unsupported(error),
        }
    }

    fn next_deadline(&self, now: u64) -> Option<u64> {
        self.registers.next_deadline(now)
    }

    fn advance(&mut self, cx: &mut Cx<'_>) {
        self.registers.advance(cx);
    }

    fn save(&self) -> Value {
        json!({"words": self.words, "jobs": self.jobs, "registers": self.registers.save()})
    }

    fn restore(&mut self, value: &Value) -> Result<(), String> {
        self.registers.restore(&value["registers"])?;
        self.words = serde_json::from_value(value["words"].clone())
            .map_err(|error| format!("invalid EXR still engine state: {error}"))?;
        self.jobs = value["jobs"].as_u64().unwrap_or(0);
        Ok(())
    }
}
