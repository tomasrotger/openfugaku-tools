//! EXR II combination, output channels, still processor, scaler, warp and AVC codec,
//! and the EXR still engines and image resizer.
pub mod avc;
pub mod combination;
pub mod construct;
pub mod exr_resizer;
pub mod exr_still;
pub mod output;
pub mod scaler;
mod shading;
pub mod still;
pub mod warp;
pub use avc::AvcCodec;
pub use exr_resizer::ExrResizer;
pub use exr_still::ExrStillEngine;
pub use output::OutputChannel;
pub use scaler::Scaler;
pub use still::StillProcessor;
pub use warp::Warp;

#[cfg(test)]
mod tests;
