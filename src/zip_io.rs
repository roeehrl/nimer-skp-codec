//! Clean-room ZIP container reader and writer per the public APPNOTE.TXT
//! specification using `flate2` (DEFLATE) and `crc32fast` (CRC-32).
//!
//! Supports STORED (method 0) and DEFLATE (method 8) entries with full CRC-32
//! verification, path traversal rejection, and safe extraction bounds (64 MiB
//! per entry / 256 MiB total by default).

use std::collections::BTreeMap;
use std::io::{Read, Write};

use crc32fast::Hasher;
use flate2::read::DeflateDecoder;
use flate2::write::DeflateEncoder;
use flate2::Compression;

use crate::error::{ErrorCode, Result, SkpError};

const SIG_LOCAL_HEADER: u32 = 0x0403_4B50;
const SIG_CENTRAL_HEADER: u32 = 0x0201_4B50;
const SIG_END_CENTRAL: u32 = 0x0605_4B50;

const METHOD_STORED: u16 = 0;
const METHOD_DEFLATE: u16 = 8;

/// Default maximum decompressed size per ZIP entry (64 MiB).
pub const MAX_ENTRY_BYTES: usize = 64 * 1024 * 1024;
/// Default maximum cumulative decompressed size across all entries (256 MiB).
pub const MAX_TOTAL_BYTES: usize = 256 * 1024 * 1024;
/// Default maximum number of entries in a ZIP archive.
pub const MAX_ENTRIES: usize = 16_384;

fn zip_err(detail: impl Into<String>) -> SkpError {
    SkpError::new(
        ErrorCode::ZipError,
        "מבנה ארכיון ZIP פגום או לא נתמך",
        "Corrupt or unsupported ZIP archive structure",
    )
    .with_detail(detail)
}

fn read_u16(data: &[u8], off: usize) -> Result<u16> {
    let s = data
        .get(off..off + 2)
        .ok_or_else(|| SkpError::truncated(format!("ZIP u16 at offset {off}")))?;
    Ok(u16::from_le_bytes([s[0], s[1]]))
}

fn read_u32(data: &[u8], off: usize) -> Result<u32> {
    let s = data
        .get(off..off + 4)
        .ok_or_else(|| SkpError::truncated(format!("ZIP u32 at offset {off}")))?;
    Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// Locate the first `PK\x03\x04` local file header signature in a byte slice.
pub fn find_zip_offset(data: &[u8]) -> Option<usize> {
    let sig = [0x50u8, 0x4B, 0x03, 0x04];
    data.windows(4).position(|w| w == sig)
}

fn sanitize_entry_name(raw: &str) -> Result<String> {
    let normalized = raw.replace('\\', "/");
    if normalized.starts_with('/') || normalized.contains('\0') {
        return Err(zip_err(format!("unsafe ZIP entry path '{raw}'")));
    }
    for part in normalized.split('/') {
        if part == ".." {
            return Err(zip_err(format!("path traversal in ZIP entry '{raw}'")));
        }
    }
    Ok(normalized)
}

/// Extract all entries from a ZIP buffer (which may start at offset 0 of a
/// sliced embedded ZIP past a container header).
pub fn read_zip_entries(zip_bytes: &[u8]) -> Result<BTreeMap<String, Vec<u8>>> {
    read_zip_entries_with_limits(zip_bytes, MAX_ENTRY_BYTES, MAX_TOTAL_BYTES)
}

/// Extract ZIP entries with explicit per-entry and cumulative byte limits.
pub fn read_zip_entries_with_limits(
    zip_bytes: &[u8],
    max_entry_bytes: usize,
    max_total_bytes: usize,
) -> Result<BTreeMap<String, Vec<u8>>> {
    if zip_bytes.len() < 22 {
        return Err(SkpError::truncated("ZIP shorter than EOCD record"));
    }

    // Locate End of Central Directory (EOCD) scanning backwards up to 65 KiB + 22 bytes.
    let search_start = zip_bytes.len().saturating_sub(22 + 65_535);
    let mut eocd_off = None;
    for i in (search_start..=zip_bytes.len() - 22).rev() {
        if read_u32(zip_bytes, i)? == SIG_END_CENTRAL {
            let comment_len = read_u16(zip_bytes, i + 20)? as usize;
            if i + 22 + comment_len == zip_bytes.len() {
                eocd_off = Some(i);
                break;
            }
        }
    }
    let eocd_off = eocd_off.ok_or_else(|| zip_err("End of Central Directory record not found"))?;
    let entry_count = read_u16(zip_bytes, eocd_off + 10)? as usize;
    let cd_size = read_u32(zip_bytes, eocd_off + 12)? as usize;
    let cd_offset = read_u32(zip_bytes, eocd_off + 16)? as usize;

    if entry_count > MAX_ENTRIES {
        return Err(SkpError::size_limit(format!(
            "ZIP entry count {entry_count} exceeds limit {MAX_ENTRIES}"
        )));
    }
    let cd_end = cd_offset
        .checked_add(cd_size)
        .ok_or_else(|| zip_err("central directory overflow"))?;
    if cd_end > eocd_off {
        return Err(zip_err("central directory extends past EOCD"));
    }

    let mut out = BTreeMap::new();
    let mut pos = cd_offset;
    let mut total_bytes = 0usize;

    for _ in 0..entry_count {
        if read_u32(zip_bytes, pos)? != SIG_CENTRAL_HEADER {
            return Err(zip_err(format!(
                "invalid central directory signature at {pos}"
            )));
        }
        let flags = read_u16(zip_bytes, pos + 8)?;
        if flags & 0x0001 != 0 {
            return Err(SkpError::encrypted("ZIP entry has encryption bit set"));
        }
        let method = read_u16(zip_bytes, pos + 10)?;
        let expected_crc = read_u32(zip_bytes, pos + 16)?;
        let comp_size = read_u32(zip_bytes, pos + 20)? as usize;
        let uncomp_size = read_u32(zip_bytes, pos + 24)? as usize;
        let name_len = read_u16(zip_bytes, pos + 28)? as usize;
        let extra_len = read_u16(zip_bytes, pos + 30)? as usize;
        let comment_len = read_u16(zip_bytes, pos + 32)? as usize;
        let local_off = read_u32(zip_bytes, pos + 42)? as usize;

        let name_bytes = zip_bytes
            .get(pos + 46..pos + 46 + name_len)
            .ok_or_else(|| SkpError::truncated("ZIP central header filename"))?;
        let raw_name = if flags & 0x0800 != 0 {
            String::from_utf8_lossy(name_bytes).to_string()
        } else {
            crate::decode_skp_8bit_text(name_bytes)
        };
        let name = sanitize_entry_name(&raw_name)?;
        pos = pos + 46 + name_len + extra_len + comment_len;

        if name.ends_with('/') {
            continue;
        }
        if uncomp_size > max_entry_bytes {
            return Err(SkpError::size_limit(format!(
                "ZIP entry '{name}' uncompressed size {uncomp_size} exceeds {max_entry_bytes}"
            )));
        }

        // Parse local header to locate compressed payload bytes.
        if read_u32(zip_bytes, local_off)? != SIG_LOCAL_HEADER {
            return Err(zip_err(format!(
                "invalid local header signature for '{name}' at {local_off}"
            )));
        }
        let lflags = read_u16(zip_bytes, local_off + 6)?;
        if lflags & 0x0001 != 0 {
            return Err(SkpError::encrypted(format!(
                "ZIP entry '{name}' is encrypted"
            )));
        }
        let lname_len = read_u16(zip_bytes, local_off + 26)? as usize;
        let lextra_len = read_u16(zip_bytes, local_off + 28)? as usize;
        let data_start = local_off
            .checked_add(30 + lname_len + lextra_len)
            .ok_or_else(|| zip_err("local header offset overflow"))?;
        let data_end = data_start
            .checked_add(comp_size)
            .ok_or_else(|| zip_err("compressed payload overflow"))?;
        let compressed = zip_bytes
            .get(data_start..data_end)
            .ok_or_else(|| SkpError::truncated(format!("ZIP payload for '{name}'")))?;

        let payload = match method {
            METHOD_STORED => {
                if compressed.len() > max_entry_bytes {
                    return Err(SkpError::size_limit(format!(
                        "ZIP stored entry '{name}' exceeds limit"
                    )));
                }
                compressed.to_vec()
            }
            METHOD_DEFLATE => {
                let decoder = DeflateDecoder::new(compressed);
                let mut limited = decoder.take((max_entry_bytes as u64) + 1);
                let mut buf = Vec::with_capacity(uncomp_size.min(1024 * 1024));
                limited
                    .read_to_end(&mut buf)
                    .map_err(|e| zip_err(format!("deflate failed for '{name}': {e}")))?;
                if buf.len() > max_entry_bytes {
                    return Err(SkpError::size_limit(format!(
                        "ZIP entry '{name}' decompressed past limit {max_entry_bytes}"
                    )));
                }
                buf
            }
            other => {
                return Err(zip_err(format!(
                    "unsupported compression method {other} for '{name}'"
                )));
            }
        };

        total_bytes = total_bytes
            .checked_add(payload.len())
            .ok_or_else(|| SkpError::size_limit("ZIP cumulative size overflow"))?;
        if total_bytes > max_total_bytes {
            return Err(SkpError::size_limit(format!(
                "ZIP total uncompressed size exceeds {max_total_bytes}"
            )));
        }

        let mut hasher = Hasher::new();
        hasher.update(&payload);
        let actual_crc = hasher.finalize();
        if actual_crc != expected_crc {
            return Err(SkpError::crc_mismatch(format!(
                "{name}: expected 0x{expected_crc:08X}, got 0x{actual_crc:08X}"
            )));
        }

        out.insert(name, payload);
    }

    Ok(out)
}

/// Write a deterministic ZIP archive with DEFLATE compression (level 6) and
/// UTF-8 filenames (`flags = 0x0800`).
pub fn write_zip_entries(entries: &[(&str, &[u8])]) -> Result<Vec<u8>> {
    struct CdRecord {
        name: Vec<u8>,
        crc: u32,
        comp_size: u32,
        uncomp_size: u32,
        local_offset: u32,
        method: u16,
    }

    let mut out = Vec::new();
    let mut records = Vec::with_capacity(entries.len());

    for (raw_name, payload) in entries {
        let name_str = sanitize_entry_name(raw_name)?;
        let name = name_str.into_bytes();
        let mut hasher = Hasher::new();
        hasher.update(payload);
        let crc = hasher.finalize();

        let (method, body) = if payload.len() <= 64 {
            (METHOD_STORED, payload.to_vec())
        } else {
            let mut enc = DeflateEncoder::new(Vec::new(), Compression::default());
            enc.write_all(payload)?;
            let deflated = enc.finish()?;
            if deflated.len() < payload.len() {
                (METHOD_DEFLATE, deflated)
            } else {
                (METHOD_STORED, payload.to_vec())
            }
        };

        let local_offset = u32::try_from(out.len())
            .map_err(|_| SkpError::size_limit("ZIP archive exceeds 4 GiB limit"))?;
        let comp_size = u32::try_from(body.len())
            .map_err(|_| SkpError::size_limit("ZIP entry exceeds 4 GiB limit"))?;
        let uncomp_size = u32::try_from(payload.len())
            .map_err(|_| SkpError::size_limit("ZIP entry exceeds 4 GiB limit"))?;
        let name_len = u16::try_from(name.len())
            .map_err(|_| zip_err("ZIP entry filename exceeds 65535 bytes"))?;

        // Local file header
        out.extend_from_slice(&SIG_LOCAL_HEADER.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 flag
        out.extend_from_slice(&method.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x0021u16.to_le_bytes()); // mod date (1980-01-01)
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&comp_size.to_le_bytes());
        out.extend_from_slice(&uncomp_size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(&name);
        out.extend_from_slice(&body);

        records.push(CdRecord {
            name,
            crc,
            comp_size,
            uncomp_size,
            local_offset,
            method,
        });
    }

    let cd_offset = u32::try_from(out.len())
        .map_err(|_| SkpError::size_limit("ZIP central directory offset exceeds 4 GiB"))?;

    for rec in &records {
        let name_len = rec.name.len() as u16;
        out.extend_from_slice(&SIG_CENTRAL_HEADER.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version made by
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 flag
        out.extend_from_slice(&rec.method.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0x0021u16.to_le_bytes());
        out.extend_from_slice(&rec.crc.to_le_bytes());
        out.extend_from_slice(&rec.comp_size.to_le_bytes());
        out.extend_from_slice(&rec.uncomp_size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(&0u16.to_le_bytes()); // comment len
        out.extend_from_slice(&0u16.to_le_bytes()); // disk number
        out.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        out.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        out.extend_from_slice(&rec.local_offset.to_le_bytes());
        out.extend_from_slice(&rec.name);
    }

    let cd_size = u32::try_from(out.len() - cd_offset as usize)
        .map_err(|_| SkpError::size_limit("ZIP central directory exceeds 4 GiB"))?;
    let count = u16::try_from(records.len())
        .map_err(|_| SkpError::size_limit("ZIP entry count exceeds 65535"))?;

    // End of central directory
    out.extend_from_slice(&SIG_END_CENTRAL.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment len

    Ok(out)
}
