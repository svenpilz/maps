//! PNG encode/decode and alpha overlay (test tooling).

/// Encode an RGBA buffer as PNG.
pub fn write_png(path: &std::path::Path, w: usize, h: usize, rgba: &[u8]) {
    let f = std::fs::File::create(path).unwrap();
    let mut enc = png::Encoder::new(f, w as u32, h as u32);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().unwrap();
    writer.write_image_data(rgba).unwrap();
}

/// Read a PNG into RGBA.
pub fn read_png(path: &std::path::Path) -> (usize, usize, Vec<u8>) {
    let f = std::fs::File::open(path).unwrap();
    let decoder = png::Decoder::new(std::io::BufReader::new(f));
    let mut reader = decoder.read_info().unwrap();
    let mut buf = vec![0u8; reader.output_buffer_size().unwrap_or(0)];
    let info = reader.next_frame(&mut buf).unwrap();
    let mut rgba = vec![0u8; info.width as usize * info.height as usize * 4];
    match info.color_type {
        png::ColorType::Rgba => {
            rgba.copy_from_slice(&buf[..info.width as usize * info.height as usize * 4]);
        }
        png::ColorType::Rgb => {
            let n = info.width as usize * info.height as usize;
            for i in 0..n {
                rgba[i * 4..i * 4 + 3].copy_from_slice(&buf[i * 3..i * 3 + 3]);
                rgba[i * 4 + 3] = 255;
            }
        }
        other => panic!("unsupported png color type {other:?}"),
    }
    (info.width as usize, info.height as usize, rgba)
}

/// Alpha-blend `top` over `bottom` (both RGBA, same size).
pub fn blend_overlay(bottom: &[u8], top: &[u8], alpha: f32) -> Vec<u8> {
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
