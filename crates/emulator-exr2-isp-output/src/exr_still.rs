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
//! 0 turns those into packed 4:2:2 pictures (Y0 Y1 Cb Cr). Start bit 5 takes
//! such a picture to its place, without its margin.
//!
//! Each engine reads the parameter page its driver loads before a job:
//!
//! - `raw`: a page shared with the statistics block holds the white balance:
//!   +0x00 bit 24 enables it, +0x48 has red and green and +0x4c blue and green,
//!   high half first, 256 for one. Bit 0 enables the black levels before it, in
//!   14 bits: red and green at +0x04, blue and green at +0x08, low half first.
//!   Bit 16 enables the lens shading correction between them and bit 17 its color map,
//!   see [`Shading`]. Its own page's +0x100 bit 4 enables the color matrix in
//!   +0x118..+0x12c, three rows of signed 13-bit terms with 1024 for one.
//! - `color`, start bit 3: +0x100 bit 0 enables a gain that depends on luminance
//!   and the tone curve. +0x104 holds the luminance weights (red in bits 15:8,
//!   then green and blue, 32 in all) and +0x108..+0x12c the gain's 19 control
//!   points, 512 for one. +0x130 and +0x134 hold the tone curve's nine segment
//!   widths, 16 << n, and +0x138..+0x16c its 28 control points, 14 bits.
//! - `color`, start bit 0: +0x520 bit 0 enables the color difference gains in
//!   +0x524 and +0x528, 1024 for one, with their cross terms in the high halves.
//!
//! The arithmetic is the EXR II film stage's, whose tables have the same form.
//! Inferred: the gain curve's segment widths, a neutral color gain in the five
//! luma bands, and the intermediate forms: finished colors stay on their Bayer
//! sites, in 12 bits after `raw` and 8 after start bit 3. Missing colors are
//! nearest-neighbor averages. The picture's luminance also gets the detail of
//! [`Detail`]. Noise reduction is not modeled, neither in the first engine nor in
//! start bit 5. The X100 2.11 firmware adds that pass at ISO 800, 3200 and 6400,
//! not at 200. Data moves when a job starts; completion and every other start
//! belong to the declared register stand-in.
use fujimod_emulator_devices::checkpoint::Checkpoint;
use fujimod_emulator_devices::exr::register_stub::{self, RegisterStub};
use fujimod_emulator_devices::{Cx, Device};
use fujimod_emulator_imaging::exr2_isp::parameters::ParameterHandle;
use fujimod_emulator_imaging::film::bezier;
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
    /// Page of the engine's image parameters.
    pub parameters: u64,
    /// Color (0 red, 1 green, 2 blue) of the 2 x 2 samples at the input address.
    pub cfa: [u8; 4],
}

const WORDS: usize = 0x60 / 4;
const PARAMETERS: usize = 0x1000 / 4;

pub struct ExrStillEngine {
    engine: Engine,
    cfa: [u8; 4],
    base: u64,
    registers: RegisterStub,
    words: Vec<u32>,
    parameters: Vec<u32>,
    parameter_base: u64,
    white_balance: Option<ParameterHandle>,
    jobs: u64,
}

fn signed13(value: u32) -> i32 {
    ((value << 19) as i32) >> 19
}

fn pack12(samples: &[u16]) -> impl Iterator<Item = u8> {
    samples
        .as_chunks::<2>()
        .0
        .iter()
        .flat_map(|&[a, b]| [a as u8, (a >> 8) as u8 | (b as u8) << 4, (b >> 4) as u8])
}

fn unpack12(bytes: &[u8]) -> impl Iterator<Item = u16> {
    bytes.as_chunks::<3>().0.iter().flat_map(|&[a, b, c]| {
        [
            u16::from(a) | u16::from(b & 15) << 8,
            u16::from(b >> 4) | u16::from(c) << 4,
        ]
    })
}

/// What the finished picture's luminance has beyond the average of its colors.
/// +0x500 bit 0 enables a symmetric 9 x 9 filter of 14 terms at +0x504 that takes
/// luminance from the Bayer samples, 1024 for one. A 1-2-1 smoothing follows it.
/// +0x700 bit 0 adds a symmetric 7 x 7 sharpening filter of 7 terms at +0x704,
/// 256 for one: less a threshold (+0x71c, in eighths), times +0x72c in 1/32,
/// within the limits at +0x720 (brighter, then darker, in quarters).
///
/// The smoothing, the order of the terms and the units are inferred. With the
/// X100 2.11 firmware's values they fit a real X100's RAW to its JPEG: over 108
/// areas the error of the detail falls from 1.5 to 1.1 of 255. The thresholds of
/// brighter bands are not applied.
struct Detail {
    luminance: [[i32; 9]; 9],
    sharpening: Option<Sharpening>,
}

struct Sharpening {
    filter: [[i32; 7]; 7],
    threshold: i32,
    gain: i32,
    limits: [i32; 2],
}

/// Spread terms in the order (0,0), (1,0), (1,1), (2,0) ... over a square.
fn symmetric<const N: usize>(terms: &[i32]) -> [[i32; N]; N] {
    let center = N / 2;
    std::array::from_fn(|y| {
        std::array::from_fn(|x| {
            let (a, b) = (y.abs_diff(center), x.abs_diff(center));
            let (far, near) = (a.max(b), a.min(b));
            terms.get(far * (far + 1) / 2 + near).copied().unwrap_or(0)
        })
    })
}

impl Detail {
    /// Samples the filters need on every side: 4, 1 and 3.
    const MARGIN: usize = 8;

    fn new(word: impl Fn(usize) -> u32) -> Option<Self> {
        if word(0x500) & 1 == 0 {
            return None;
        }
        let terms = |base: usize, count: usize, bits: u32| -> Vec<i32> {
            (0..count)
                .map(|i| {
                    let term = word(base + i / 2 * 4) >> (i % 2 * 16);
                    ((term << (32 - bits)) as i32) >> (32 - bits)
                })
                .collect()
        };
        Some(Self {
            luminance: symmetric(&terms(0x504, 14, 11)),
            sharpening: (word(0x700) & 1 != 0).then(|| Sharpening {
                filter: symmetric(&terms(0x704, 7, 10)),
                threshold: (word(0x71c) & 0xff) as i32,
                gain: (word(0x72c) & 0xff) as i32,
                limits: [word(0x720), word(0x720) >> 8].map(|v| (v & 0xff) as i32),
            }),
        })
    }

    /// The luminance to add at each sample inside the margin of a mosaic.
    fn apply(&self, mosaic: &[u8], [width, height]: [usize; 2]) -> Vec<i16> {
        fn filter<const N: usize, T: Copy + Into<i32>>(
            image: &[T],
            width: usize,
            at: usize,
            terms: &[[i32; N]; N],
        ) -> i32 {
            let first = at - (width + 1) * (N / 2);
            terms
                .iter()
                .enumerate()
                .map(|(y, line)| {
                    let row = &image[first + y * width..][..N];
                    line.iter()
                        .zip(row)
                        .map(|(&term, &v)| term * v.into())
                        .sum::<i32>()
                })
                .sum()
        }
        const SMOOTH: [[i32; 3]; 3] = [[1, 2, 1], [2, 4, 2], [1, 2, 1]];
        // Both in 1/16 of a level.
        let mut luminance = vec![0i16; mosaic.len()];
        for y in 4..height - 4 {
            for at in y * width + 4..(y + 1) * width - 4 {
                luminance[at] = ((filter(mosaic, width, at, &self.luminance) + 32) >> 6) as i16;
            }
        }
        let mut smooth = vec![0i16; mosaic.len()];
        for y in 5..height - 5 {
            for at in y * width + 5..(y + 1) * width - 5 {
                smooth[at] = ((filter(&luminance, width, at, &SMOOTH) + 8) >> 4) as i16;
            }
        }
        let inside = Self::MARGIN..width - Self::MARGIN;
        let mut out = Vec::with_capacity(inside.len() * (height - 2 * Self::MARGIN));
        for y in Self::MARGIN..height - Self::MARGIN {
            for at in y * width + inside.start..y * width + inside.end {
                let mut sum = i32::from(smooth[at]) - filter(mosaic, width, at, &SMOOTH);
                if let Some(s) = &self.sharpening {
                    let edge = filter(&smooth, width, at, &s.filter) >> 8;
                    let kept = edge.signum() * (edge.abs() - s.threshold * 2).max(0);
                    let [brighter, darker] = s.limits;
                    sum += ((kept * s.gain) >> 5).clamp(-darker * 4, brighter * 4);
                }
                out.push(((sum + 8) >> 4) as i16);
            }
        }
        out
    }
}

/// The radial gain at the shared page's +0x24: the center, high half across.
/// +0x2c has two doublings plus one, across and down, and a scale, which make
/// the squared distance t reach 1 near the corner. Each color's gain is
/// constant + (first * t + second * t * t) * 4 in 1/2048, from +0x30 (first
/// high, second low) and +0x3c. The form of the sum is inferred: with the X100
/// 2.11 firmware's F2 values it gives the corner gain of a real X100's JPEG.
struct Shading {
    center: [i64; 2],
    doublings: [u32; 2],
    scale: i64,
    first: [i64; 3],
    second: [i64; 3],
    constant: [i64; 3],
    map: Option<ColorMap>,
}

/// The unit's own 16 x 16 gains at +0x800, two words an entry: green and red,
/// then green and blue, low half first, 256 for one. +0x28 scales the distance
/// from the center, across in the high half; 2^18 is one entry, and the center
/// lies in the middle of the map. The firmware fills the inner 8 x 8 entries and
/// a border around them. With a real X100's map, taken
/// from its RAF, the mean difference from that file's JPEG is 0.5 of 255.
/// That red is the first color is inferred.
struct ColorMap {
    scale: [i64; 2],
    gains: Vec<[i64; 3]>,
}

impl ColorMap {
    fn new(word: impl Fn(usize) -> u32) -> Self {
        let scale = word(0x28);
        Self {
            scale: [scale >> 16, scale].map(|v| i64::from(v & 0x7ff)),
            gains: (0..256)
                .map(|i| {
                    let [a, b] = [0x800, 0x804].map(|base| word(base + i * 8));
                    let green = ((a & 0x3ff) + (b & 0x3ff) + 1) / 2;
                    [a >> 16 & 0x3ff, green, b >> 16 & 0x3ff].map(i64::from)
                })
                .collect(),
        }
    }

    /// Interpolated gains at a distance from the center, 256 for one.
    fn gains(&self, distance: [i64; 2]) -> [i64; 3] {
        let [(x, right), (y, down)] = std::array::from_fn(|axis| {
            let at = (distance[axis] * self.scale[axis] + (15 << 17)).clamp(0, (15 << 18) - 1);
            ((at >> 18) as usize, at >> 8 & 0x3ff)
        });
        std::array::from_fn(|c| {
            let row = |y: usize| {
                let line = &self.gains[y * 16 + x..];
                line[0][c] * (1024 - right) + line[1][c] * right
            };
            (row(y) * (1024 - down) + row(y + 1) * down + (1 << 19)) >> 20
        })
    }
}

impl Shading {
    fn new(word: impl Fn(usize) -> u32) -> Self {
        let color = |base: usize, shift: u32| {
            std::array::from_fn(|c| i64::from(word(base + c * 4) >> shift & 0xfff))
        };
        let (center, control) = (word(0x24), word(0x2c));
        Self {
            center: [center >> 16, center].map(|v| i64::from(v & 0x1fff)),
            doublings: [control >> 24, control >> 16].map(|v| (v & 0x3f).saturating_sub(1).min(8)),
            scale: i64::from(control & 0x1fff),
            first: color(0x30, 16),
            second: color(0x30, 0),
            constant: color(0x3c, 0),
            map: Some(ColorMap::new(&word)),
        }
    }

    /// Red, green and blue gains at an input sample, 2048 for one.
    fn gains(&self, x: usize, y: usize) -> [i32; 3] {
        let dx = (x as i64 - self.center[0]) << self.doublings[0];
        let dy = (y as i64 - self.center[1]) << self.doublings[1];
        let t = ((dx * dx + dy * dy) * self.scale).min((1 << 32) - 1);
        let square = (t >> 15) * (t >> 15);
        let map = self
            .map
            .as_ref()
            .map_or([256; 3], |map| map.gains([dx, dy]));
        std::array::from_fn(|c| {
            let radial = self.constant[c] + ((self.first[c] * t + self.second[c] * square) >> 28);
            ((radial * map[c]) >> 8) as i32
        })
    }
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
            parameters: vec![0; PARAMETERS],
            parameter_base: options.parameters,
            white_balance: None,
            registers: RegisterStub::new(options.registers)?,
            words: vec![0; WORDS],
            jobs: 0,
        })
    }

    pub fn attach_white_balance(&mut self, page: ParameterHandle) {
        self.white_balance = Some(page);
    }

    /// Red, green and blue black levels in 14 bits.
    fn black(&self) -> Result<[i32; 3], String> {
        let Some(page) = &self.white_balance else {
            return Ok([0; 3]);
        };
        let page = page.lock().map_err(|_| "white balance page poisoned")?;
        if page.words[0] & 1 == 0 {
            return Ok([0; 3]);
        }
        let [red, green, blue, other] = [
            page.words[1],
            page.words[1] >> 16,
            page.words[2],
            page.words[2] >> 16,
        ]
        .map(|level| (level & 0x1fff) as i32);
        Ok([red, (green + other + 1) / 2, blue])
    }

    fn shading(&self) -> Result<Option<Shading>, String> {
        let Some(page) = &self.white_balance else {
            return Ok(None);
        };
        let page = page.lock().map_err(|_| "white balance page poisoned")?;
        let enable = page.words[0];
        Ok((enable & 3 << 16 != 0).then(|| {
            let mut shading = Shading::new(|offset| page.words[offset / 4]);
            if enable & 1 << 16 == 0 {
                (shading.first, shading.second) = ([0; 3], [0; 3]);
                shading.constant = [2048; 3];
            }
            if enable & 1 << 17 == 0 {
                shading.map = None;
            }
            shading
        }))
    }

    /// Red, green and blue gains, 256 for one.
    fn white_balance(&self) -> Result<[i32; 3], String> {
        let Some(page) = &self.white_balance else {
            return Ok([256; 3]);
        };
        let page = page.lock().map_err(|_| "white balance page poisoned")?;
        if page.words[0] & 1 << 24 == 0 {
            return Ok([256; 3]);
        }
        let (red, blue) = (page.words[0x48 / 4], page.words[0x4c / 4]);
        if (red ^ blue) & 0x7fff != 0 {
            return Err("EXR white balance has two green gains".into());
        }
        Ok([red >> 16, red, blue >> 16].map(|gain| (gain & 0x7fff) as i32))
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

    fn parameter(&self, offset: usize) -> u32 {
        self.parameters[offset / 4]
    }

    /// Halfword `index` of a table of packed pairs.
    fn point(&self, offset: usize, index: usize) -> u32 {
        self.parameter(offset + index / 2 * 4) >> (index % 2 * 16) & 0xffff
    }

    /// Hand every line of the tile to `line` with all three colors at each
    /// sample. `read` fetches input samples from an even column.
    fn each_line(
        &self,
        cx: &mut Cx<'_>,
        [width, height]: [usize; 2],
        [from_x, from_y]: [usize; 2],
        read: impl Fn(&Cx<'_>, usize, usize, &mut [u16]) -> Result<(), String>,
        mut line: impl FnMut(&mut Cx<'_>, usize, &[[i32; 3]]) -> Result<(), String>,
    ) -> Result<(), String> {
        if from_x < 2 || from_y == 0 {
            return Err("EXR still engine job has no filter margin".into());
        }
        // Whole sample pairs with at least one neighbor on each side.
        let first = (from_x - 1) & !1;
        let columns = (from_x + width + 2 - first) & !1;
        let skip = from_x - first;
        let mut rows = vec![0u16; columns * 3];
        read(cx, from_y - 1, first, &mut rows[columns..columns * 2])?;
        read(cx, from_y, first, &mut rows[columns * 2..])?;
        let mut colors = vec![[0; 3]; width];
        for row in 0..height {
            rows.copy_within(columns.., 0);
            read(cx, from_y + row + 1, first, &mut rows[columns * 2..])?;
            for (column, out) in colors.iter_mut().enumerate() {
                let (mut sums, mut counts) = ([0i32; 3], [0i32; 3]);
                let own = self.color(from_x + column, from_y + row);
                for dy in 0..3 {
                    for dx in 0..3 {
                        let color = self.color(from_x + column + dx + 1, from_y + row + dy + 1);
                        if color != own || (dx, dy) == (1, 1) {
                            sums[color] += i32::from(rows[dy * columns + skip + column + dx - 1]);
                            counts[color] += 1;
                        }
                    }
                }
                *out = std::array::from_fn(|c| (sums[c] + counts[c] / 2) / counts[c].max(1));
            }
            line(cx, row, &colors)?;
        }
        Ok(())
    }

    /// Packed 12-bit input samples at a register's address.
    fn read_raw(
        &self,
        address: usize,
        pitch: usize,
    ) -> impl Fn(&Cx<'_>, usize, usize, &mut [u16]) -> Result<(), String> + '_ {
        move |cx, row, column, samples| {
            let mut bytes = vec![0; samples.len() / 2 * 3];
            let at = row * pitch / 2 * 3 + column / 2 * 3;
            cx.ram_read(self.address(address) + at as u64, &mut bytes)?;
            samples
                .iter_mut()
                .zip(unpack12(&bytes))
                .for_each(|(sample, value)| *sample = value);
            Ok(())
        }
    }

    fn correct_raw(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], from) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x38).0);
        if (x | from[0] | width | input | output) & 1 != 0
            || from[0] + width + 2 > input
            || x + width > output
        {
            return Err("EXR RAW job splits a sample pair or leaves its line".into());
        }
        let matrix: [[i32; 3]; 3] = if self.parameter(0x100) & 0x10 == 0 {
            [[1024, 0, 0], [0, 1024, 0], [0, 0, 1024]]
        } else {
            std::array::from_fn(|row| {
                let words = [
                    self.parameter(0x118 + row * 8),
                    self.parameter(0x11c + row * 8),
                ];
                [words[0], words[0] >> 16, words[1]].map(signed13)
            })
        };
        let (black, gains) = (self.black()?, self.white_balance()?);
        let shading = self.shading()?;
        let mut samples = vec![0u16; width];
        self.each_line(
            cx,
            [width, height],
            from,
            self.read_raw(0x3c, input),
            |cx, row, colors| {
                for (column, (sample, rgb)) in samples.iter_mut().zip(colors).enumerate() {
                    let mut rgb: [i32; 3] = std::array::from_fn(|c| rgb[c] * 4 - black[c]);
                    if let Some(shading) = &shading {
                        let shade = shading.gains(from[0] + column, from[1] + row);
                        rgb = std::array::from_fn(|c| (rgb[c] * shade[c]) >> 11);
                    }
                    let terms = matrix[self.color(from[0] + column, from[1] + row)];
                    let sum: i32 = (0..3)
                        .map(|c| terms[c] * ((rgb[c] * gains[c] + 512) >> 10))
                        .sum();
                    *sample = ((sum + 512) >> 10).clamp(0, 4095) as u16;
                }
                let at = (y + row) * output / 2 * 3 + x / 2 * 3;
                let bytes: Vec<u8> = pack12(&samples).collect();
                cx.ram_write(self.address(0x48) + at as u64, &bytes)
            },
        )
    }

    /// The gain of each 12-bit luminance and the 8-bit tone of each 12-bit level.
    fn tone_tables(&self) -> (Vec<i32>, Vec<u8>) {
        if self.parameter(0x100) & 1 == 0 {
            return (vec![512; 4096], (0..4096).map(|v| (v >> 4) as u8).collect());
        }
        let gains: [i64; 19] = std::array::from_fn(|i| i64::from(self.point(0x108, i) & 0x1fff));
        let points: [i64; 28] = std::array::from_fn(|i| i64::from(self.point(0x138, i) & 0x3fff));
        let widths: [usize; 9] =
            std::array::from_fn(|i| 16 << (self.parameter(0x130 + i / 8 * 4) >> (i % 8 * 4) & 7));
        (
            (0..4096)
                .map(|x| bezier(&gains, &[128, 128, 256, 512, 1024, 2048], x) as i32)
                .collect(),
            (0..4096)
                .map(|x| (bezier(&points, &widths, x) >> 6).clamp(0, 255) as u8)
                .collect(),
        )
    }

    fn tone(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], from) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x34).0);
        if (from[0] | width | input) & 1 != 0 || from[0] + width + 2 > input || x + width > output {
            return Err("EXR tone job splits a sample pair or leaves its line".into());
        }
        let (gains, curve) = self.tone_tables();
        let weights = [8, 16, 24].map(|shift| (self.parameter(0x104) >> shift & 0x3f) as i32);
        let mut samples = vec![0u8; width];
        self.each_line(
            cx,
            [width, height],
            from,
            self.read_raw(0x38, input),
            |cx, row, colors| {
                for (column, (sample, rgb)) in samples.iter_mut().zip(colors).enumerate() {
                    let sum: i32 = (0..3).map(|c| weights[c] * rgb[c]).sum();
                    let gain = gains[(sum >> 5).min(4095) as usize];
                    let own = rgb[self.color(from[0] + column, from[1] + row)];
                    *sample = curve[(own * gain >> 9).min(4095) as usize];
                }
                let at = (y + row) * output + x;
                cx.ram_write(self.address(0x40) + at as u64, &samples)
            },
        )
    }

    fn picture(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], from) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x34).0);
        if (x | width) & 1 != 0 || from[0] + width + 2 > input || x + width > output {
            return Err("EXR color job splits a chroma pair or leaves its line".into());
        }
        // Red difference, its cross term, blue difference, its cross term.
        let gains = if self.parameter(0x520) & 1 == 0 {
            [1024, 0, 1024, 0]
        } else {
            let (cr, cb) = (self.parameter(0x524), self.parameter(0x528));
            [cr, cr >> 16, cb, cb >> 16].map(signed13)
        };
        let color_gain = self.color_gain();
        let detail = Detail::new(|offset| self.parameter(offset))
            .map(|detail| {
                let size = [width, height].map(|v| v + 2 * Detail::MARGIN);
                let corner = from.map(|v| v.checked_sub(Detail::MARGIN));
                let [Some(left), Some(top)] = corner else {
                    return Err("EXR color job has no margin for its detail filters".to_string());
                };
                if left + size[0] > input {
                    return Err("EXR color job's detail filters leave its line".into());
                }
                let mut mosaic = vec![0; size[0] * size[1]];
                for (row, line) in mosaic.chunks_exact_mut(size[0]).enumerate() {
                    let at = (top + row) * input + left;
                    cx.ram_read(self.address(0x38) + at as u64, line)?;
                }
                Ok(detail.apply(&mosaic, size))
            })
            .transpose()?;
        let mut picture = vec![0; width * 2];
        self.each_line(
            cx,
            [width, height],
            from,
            |cx, row, column, samples| {
                let mut bytes = vec![0; samples.len()];
                let at = row * input + column;
                cx.ram_read(self.address(0x38) + at as u64, &mut bytes)?;
                samples
                    .iter_mut()
                    .zip(bytes)
                    .for_each(|(sample, value)| *sample = value.into());
                Ok(())
            },
            |cx, row, colors| {
                for (index, (pair, out)) in colors
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .zip(picture.as_chunks_mut::<4>().0)
                    .enumerate()
                {
                    let [a, b] = pair.map(|[r, g, b]| {
                        let luma = (306 * r + 601 * g + 117 * b + 512) >> 10;
                        let (red, blue) = (r - luma, b - luma);
                        let difference = |own: i32, cross: i32, scale: i32| {
                            let sum = (own + cross) >> 10;
                            (sum * scale * color_gain[luma.clamp(0, 255) as usize]) >> 18
                        };
                        [
                            luma,
                            difference(gains[2] * blue, gains[3] * red, 578),
                            difference(gains[0] * red, gains[1] * blue, 730),
                        ]
                    });
                    let chroma = |c: usize| (128 + ((a[c] + b[c]) >> 1)).clamp(0, 255) as u8;
                    let luma = |own: i32, column: usize| {
                        let extra = detail
                            .as_ref()
                            .map_or(0, |detail| i32::from(detail[row * width + column]));
                        (own + extra).clamp(0, 255) as u8
                    };
                    *out = [
                        luma(a[0], index * 2),
                        luma(b[0], index * 2 + 1),
                        chroma(1),
                        chroma(2),
                    ];
                }
                let at = ((y + row) * output + x) * 2;
                cx.ram_write(self.address(0x40) + at as u64, &picture)
            },
        )
    }

    /// Copy a tile of a picture from inside its margin.
    fn place(&self, cx: &mut Cx<'_>) -> Result<(), String> {
        let ([x, y, width, height], from) = self.tile()?;
        let (input, output) = (self.pair(0x30).1, self.pair(0x34).0);
        if (x | from[0] | width) & 1 != 0 || from[0] + width > input || x + width > output {
            return Err("EXR picture copy splits a chroma pair or leaves its line".into());
        }
        let mut line = vec![0; width * 2];
        for row in 0..height {
            let at = ((from[1] + row) * input + from[0]) * 2;
            cx.ram_read(self.address(0x38) + at as u64, &mut line)?;
            let at = ((y + row) * output + x) * 2;
            cx.ram_write(self.address(0x40) + at as u64, &line)?;
        }
        Ok(())
    }

    /// The gain of the color differences for each luminance, 256 for one: five
    /// lines that meet at the four bytes of +0x560. Each word from +0x564 has its
    /// offset in the high half and its slope, over 256, in the low half. That the
    /// lines belong to the color is inferred from a real X100's JPEG, whose
    /// colors fade in the shadows and highlights as they do.
    pub(crate) fn color_gain(&self) -> [i32; 256] {
        let bounds = self.parameter(0x560).to_le_bytes();
        if self.parameter(0x520) & 1 == 0 || bounds == [0; 4] {
            return [256; 256];
        }
        std::array::from_fn(|luma| {
            let line = bounds.iter().filter(|&&b| luma >= usize::from(b)).count();
            let word = self.parameter(0x564 + line * 4);
            let slope = ((word << 21) as i32) >> 21;
            ((word >> 16 & 0x7ff) as i32 + ((slope * luma as i32) >> 8)).max(0)
        })
    }

    /// The parameter word an access names. Others fall to the engine's page.
    fn parameter_index(&self, address: u64, size: u8) -> Option<usize> {
        address
            .checked_sub(self.parameter_base)
            .filter(|&o| o < 0x1000 && size == 4 && o & 3 == 0)
            .map(|o| o as usize / 4)
    }

    fn color(&self, x: usize, y: usize) -> usize {
        usize::from(self.cfa[(y & 1) * 2 + (x & 1)])
    }
}

impl Device for ExrStillEngine {
    fn checkpoint(&self) -> Result<Checkpoint, String> {
        Ok(
            Checkpoint::encode(self.name(), &(&self.words, &self.parameters, self.jobs))?
                .with_children(vec![self.registers.checkpoint()?]),
        )
    }

    fn validate_checkpoint(&self, saved: &Checkpoint) -> Result<(), String> {
        let (words, parameters, _): (Vec<u32>, Vec<u32>, u64) = saved.decode(self.name())?;
        let [registers] = saved.children() else {
            return Err("EXR still engine checkpoint lacks its registers".into());
        };
        if words.len() != WORDS || parameters.len() != PARAMETERS || !saved.blobs().is_empty() {
            return Err("EXR still engine checkpoint differs".into());
        }
        self.registers.validate_checkpoint(registers)
    }

    fn restore_checkpoint(&mut self, saved: &Checkpoint) -> Result<(), String> {
        self.validate_checkpoint(saved)?;
        self.registers.restore_checkpoint(&saved.children()[0])?;
        (self.words, self.parameters, self.jobs) = saved.decode(self.name())?;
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
        if let Some(index) = self.parameter_index(address, size) {
            return self.parameters[index].into();
        }
        self.registers.read(cx, address, size)
    }

    fn write(&mut self, cx: &mut Cx<'_>, address: u64, size: u8, value: u64) {
        if let Some(index) = self.parameter_index(address, size) {
            self.parameters[index] = value as u32;
            return;
        }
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
            (Engine::Raw, 1) => self.correct_raw(cx),
            (Engine::Color, 8) => self.tone(cx),
            (Engine::Color, 1) => self.picture(cx),
            (Engine::Color, 32) => self.place(cx),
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
        json!({"words": self.words, "parameters": self.parameters, "jobs": self.jobs, "registers": self.registers.save()})
    }

    fn restore(&mut self, value: &Value) -> Result<(), String> {
        self.registers.restore(&value["registers"])?;
        self.words = serde_json::from_value(value["words"].clone())
            .map_err(|error| format!("invalid EXR still engine state: {error}"))?;
        self.parameters = serde_json::from_value(value["parameters"].clone())
            .map_err(|error| format!("invalid EXR still engine parameters: {error}"))?;
        self.jobs = value["jobs"].as_u64().unwrap_or(0);
        Ok(())
    }
}
