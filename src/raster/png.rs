//! PNG encode/decode and alpha overlay (test tooling).

use crate::diag;

/// Encode an RGBA buffer as PNG.
pub fn write_png(path: &std::path::Path, w: usize, h: usize, rgba: &[u8]) -> Result<(), String> {
    let Some(expected) = w.checked_mul(h).and_then(|n| n.checked_mul(4)) else {
        return Err(format!(
            "write_png {}: dimensions {w}x{h} overflow usize",
            path.display()
        ));
    };
    if rgba.len() != expected {
        return Err(format!(
            "write_png {}: buffer is {} bytes, expected {expected} ({w}x{h} RGBA)",
            path.display(),
            rgba.len()
        ));
    }
    let (Ok(w32), Ok(h32)) = (u32::try_from(w), u32::try_from(h)) else {
        return Err(format!(
            "write_png {}: dimensions {w}x{h} exceed the PNG u32 limit",
            path.display()
        ));
    };
    let f = std::fs::File::create(path)
        .map_err(|e| format!("write_png {}: cannot create file: {e}", path.display()))?;
    let mut enc = png::Encoder::new(f, w32, h32);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc
        .write_header()
        .map_err(|e| format!("write_png {}: cannot write header: {e}", path.display()))?;
    writer
        .write_image_data(rgba)
        .map_err(|e| format!("write_png {}: cannot write image data: {e}", path.display()))?;
    Ok(())
}

/// Read a PNG into RGBA.
pub fn read_png(path: &std::path::Path) -> Result<(usize, usize, Vec<u8>), String> {
    let f = std::fs::File::open(path)
        .map_err(|e| format!("read_png {}: cannot open file: {e}", path.display()))?;
    let decoder = png::Decoder::new(std::io::BufReader::new(f));
    let mut reader = decoder
        .read_info()
        .map_err(|e| format!("read_png {}: cannot read header: {e}", path.display()))?;
    let size = reader
        .output_buffer_size()
        .ok_or_else(|| format!("read_png {}: decoder produced no output buffer size", path.display()))?;
    let mut buf = vec![0u8; size];
    let info = reader
        .next_frame(&mut buf)
        .map_err(|e| format!("read_png {}: cannot read frame: {e}", path.display()))?;
    if info.bit_depth != png::BitDepth::Eight {
        return Err(format!(
            "read_png {}: unsupported bit depth {:?} (only 8-bit is supported)",
            path.display(),
            info.bit_depth
        ));
    }
    let Some(npix) = (info.width as usize).checked_mul(info.height as usize) else {
        return Err(format!(
            "read_png {}: dimensions {}x{} overflow usize",
            path.display(),
            info.width,
            info.height
        ));
    };
    let Some(rgba_len) = npix.checked_mul(4) else {
        return Err(format!("read_png {}: image too large", path.display()));
    };
    // bytes actually decoded into buf (<= buf.len()); bytes beyond this must
    // be ignored per the png crate's contract
    let decoded = info.buffer_size();
    let mut rgba = vec![0u8; rgba_len];
    match info.color_type {
        png::ColorType::Rgba => {
            if decoded < rgba_len {
                return Err(format!(
                    "read_png {}: decoded frame too small ({decoded} < {rgba_len})",
                    path.display()
                ));
            }
            rgba.copy_from_slice(&buf[..rgba_len]);
        }
        png::ColorType::Rgb => {
            let Some(rgb_len) = npix.checked_mul(3) else {
                return Err(format!("read_png {}: image too large", path.display()));
            };
            if decoded < rgb_len {
                return Err(format!(
                    "read_png {}: decoded frame too small ({decoded} < {rgb_len})",
                    path.display()
                ));
            }
            for i in 0..npix {
                rgba[i * 4..i * 4 + 3].copy_from_slice(&buf[i * 3..i * 3 + 3]);
                rgba[i * 4 + 3] = 255;
            }
        }
        other => {
            return Err(format!(
                "read_png {}: unsupported color type {other:?} (only RGB/RGBA are supported)",
                path.display()
            ))
        }
    }
    Ok((info.width as usize, info.height as usize, rgba))
}

/// Alpha-blend `top` over `bottom` (both RGBA, same size).
///
/// On a size mismatch (a caller bug) the mismatch is reported to the console
/// and `bottom` is returned unchanged instead of panicking on the slice
/// indexing.
pub fn blend_overlay(bottom: &[u8], top: &[u8], alpha: f32) -> Vec<u8> {
    if bottom.len() != top.len() || bottom.len() % 4 != 0 {
        diag::error(&format!(
            "blend_overlay: buffer size mismatch (bottom {} bytes, top {} bytes, both must be a multiple of 4); returning the bottom buffer unchanged",
            bottom.len(),
            top.len()
        ));
        return bottom.to_vec();
    }
    let n = bottom.len() / 4;
    let mut out = vec![0u8; bottom.len()];
    for i in 0..n {
        for c in 0..3 {
            out[i * 4 + c] = (top[i * 4 + c] as f32 * alpha + bottom[i * 4 + c] as f32 * (1.0 - alpha)) as u8;
        }
        out[i * 4 + 3] = 255;
    }
    out
}
