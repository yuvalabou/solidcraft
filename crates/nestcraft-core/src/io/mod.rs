//! Pure-mesh STL, 3MF, and `.nestc` project I/O for NestCraft build jobs.

use std::io::Read;

use crate::{NestCraftError, Result};

pub mod nestc;
pub mod stl;
pub mod threemf;

/// Read a ZIP entry up to `max_bytes`, failing with `InvalidInput` if it exceeds the cap.
pub(crate) fn read_zip_entry_capped<R: Read>(
    reader: R,
    max_bytes: u64,
    label: &str,
) -> Result<Vec<u8>> {
    let mut buf = Vec::new();
    reader
        .take(max_bytes.saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| NestCraftError::InvalidInput(format!("failed to read {label}: {e}")))?;
    if (buf.len() as u64) > max_bytes {
        return Err(NestCraftError::InvalidInput(format!(
            "{label} exceeds size limit ({max_bytes} bytes)"
        )));
    }
    Ok(buf)
}
