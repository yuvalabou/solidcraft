//! Pure-Rust 3D nesting core (`Class::Shared`, zero UI/GPU dependencies).

#![deny(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unimplemented,
    clippy::todo,
    clippy::unreachable
)]

pub mod boolean;
pub mod cleaning_sheet;
pub mod collision;
pub mod compact;
pub mod compare;
pub mod compensate;
pub mod cut;
pub mod firewall;
pub mod formula;
pub mod hanger;
pub mod interlock;
pub mod io;
pub mod label;
pub mod manifold;
pub mod measure;
pub mod mesh_edit;
pub mod model;
pub mod move_face;
pub mod nest2d;
pub mod nest3d;
pub mod primitives;
pub mod recovery;
pub mod report;
pub mod report_pdf;
pub mod shell;
pub mod sinterbox;
pub mod sla_analysis;
pub mod slice;
pub mod sprue;
pub mod stair;
pub mod studio;
pub mod text_mesh;
pub mod thermal;
pub mod time_model;
pub mod voxel;

/// Top-level error type for `nestcraft-core`.
#[derive(Debug)]
pub enum NestCraftError {
    /// Input mesh or job data is invalid or malformed.
    InvalidInput(String),
}

impl std::fmt::Display for NestCraftError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidInput(msg) => write!(f, "invalid NestCraft input: {msg}"),
        }
    }
}

impl std::error::Error for NestCraftError {}

/// Convenience result alias for `nestcraft-core`.
pub type Result<T> = std::result::Result<T, NestCraftError>;

#[cfg(test)]
#[path = "tests/lib.rs"]
mod tests;
