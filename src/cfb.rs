//! Clean-room Microsoft Compound File Binary (`[MS-CFB]`) v3/v4 reader.
//!
//! Reference: public Microsoft `[MS-CFB]` specification (Sections 2.2-2.7).
//! Handles 512-byte (v3) and 4096-byte (v4) sectors, DIFAT, FAT, MiniFAT,
//! mini-stream extraction, directory entry traversal, and cycle/bounds checks.

use crate::error::{ErrorCode, Result, SkpError};

/// `[MS-CFB]` header signature bytes (`D0 CF 11 E0 A1 B1 1A E1`).
pub const CFB_SIGNATURE: [u8; 8] = [0xD0, 0xCF, 0x11, 0xE0, 0xA1, 0xB1, 0x1A, 0xE1];

const MAX_REG_SECT: u32 = 0xFFFF_FFFA;
const END_OF_CHAIN: u32 = 0xFFFF_FFFE;
const FREE_SECT: u32 = 0xFFFF_FFFF;
const NO_STREAM: u32 = 0xFFFF_FFFF;

const OBJ_STORAGE: u8 = 1;
const OBJ_STREAM: u8 = 2;
const OBJ_ROOT: u8 = 5;

const MAX_CFB_STREAM_BYTES: usize = 128 * 1024 * 1024;
const MAX_CHAIN_STEPS: usize = 1_048_576;

/// Parsed directory entry inside a `[MS-CFB]` file.
#[derive(Debug, Clone)]
pub struct CfbEntry {
    pub id: usize,
    pub name: String,
    pub object_type: u8,
    pub start_sector: u32,
    pub stream_size: u64,
    pub child_id: u32,
    pub left_sibling_id: u32,
    pub right_sibling_id: u32,
}

/// Read-only view of a `[MS-CFB]` compound file.
pub struct CfbFile<'a> {
    data: &'a [u8],
    major_version: u16,
    sector_size: usize,
    mini_sector_size: usize,
    mini_stream_cutoff: u64,
    fat: Vec<u32>,
    mini_fat: Vec<u32>,
    entries: Vec<CfbEntry>,
    mini_stream: Vec<u8>,
}

fn read_u16(data: &[u8], off: usize) -> Result<u16> {
    let slice = data
        .get(off..off + 2)
        .ok_or_else(|| SkpError::truncated(format!("CFB u16 at offset {off}")))?;
    Ok(u16::from_le_bytes([slice[0], slice[1]]))
}

fn read_u32(data: &[u8], off: usize) -> Result<u32> {
    let slice = data
        .get(off..off + 4)
        .ok_or_else(|| SkpError::truncated(format!("CFB u32 at offset {off}")))?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn read_u64(data: &[u8], off: usize) -> Result<u64> {
    let slice = data
        .get(off..off + 8)
        .ok_or_else(|| SkpError::truncated(format!("CFB u64 at offset {off}")))?;
    Ok(u64::from_le_bytes([
        slice[0], slice[1], slice[2], slice[3], slice[4], slice[5], slice[6], slice[7],
    ]))
}

fn cfb_err(detail: impl Into<String>) -> SkpError {
    SkpError::new(
        ErrorCode::CfbError,
        "מבנה קובץ [MS-CFB] פגום או לא תקין",
        "Invalid or corrupt [MS-CFB] compound file structure",
    )
    .with_detail(detail)
}

pub fn is_cfb(data: &[u8]) -> bool {
    data.len() >= 8 && data[..8] == CFB_SIGNATURE
}

impl<'a> CfbFile<'a> {
    /// Open and validate a `[MS-CFB]` container from raw bytes.
    pub fn open(data: &'a [u8]) -> Result<Self> {
        if data.len() < 512 {
            return Err(SkpError::truncated(
                "CFB header requires at least 512 bytes",
            ));
        }
        if data[..8] != CFB_SIGNATURE {
            return Err(cfb_err("missing [MS-CFB] signature"));
        }

        let minor_version = read_u16(data, 0x18)?;
        let major_version = read_u16(data, 0x1A)?;
        let byte_order = read_u16(data, 0x1C)?;
        if byte_order != 0xFFFE {
            return Err(cfb_err(format!("unexpected byte order 0x{byte_order:04X}")));
        }
        let sector_shift = read_u16(data, 0x1E)?;
        let mini_sector_shift = read_u16(data, 0x20)?;
        let sector_size = match (major_version, sector_shift) {
            (3, 9) => 512usize,
            (4, 12) => 4096usize,
            _ => {
                return Err(cfb_err(format!(
                    "unsupported CFB version {major_version}.{minor_version} with sector shift {sector_shift}"
                )));
            }
        };
        if mini_sector_shift != 6 {
            return Err(cfb_err(format!(
                "unsupported mini-sector shift {mini_sector_shift}"
            )));
        }
        let mini_sector_size = 1usize << mini_sector_shift; // 64 bytes

        let num_fat_sectors = read_u32(data, 0x2C)? as usize;
        let first_dir_sector = read_u32(data, 0x30)?;
        let mini_stream_cutoff = read_u32(data, 0x38)? as u64;
        let first_minifat_sector = read_u32(data, 0x3C)?;
        let num_minifat_sectors = read_u32(data, 0x40)? as usize;
        let first_difat_sector = read_u32(data, 0x44)?;
        let num_difat_sectors = read_u32(data, 0x48)? as usize;

        // 1. Collect FAT sector indices from header DIFAT[0..109] and extra DIFAT sectors.
        let mut fat_sector_ids = Vec::with_capacity(num_fat_sectors.min(4096));
        for i in 0..109 {
            let sid = read_u32(data, 0x4C + i * 4)?;
            if sid == FREE_SECT || sid == END_OF_CHAIN {
                break;
            }
            if sid <= MAX_REG_SECT {
                fat_sector_ids.push(sid);
            }
        }
        let mut difat_sid = first_difat_sector;
        let mut difat_seen = 0usize;
        while difat_sid <= MAX_REG_SECT && difat_seen < num_difat_sectors {
            if difat_seen > MAX_CHAIN_STEPS {
                return Err(cfb_err("DIFAT chain exceeded safety limit"));
            }
            let sec = Self::sector_slice(data, sector_size, difat_sid)?;
            let entries_per_sec = (sector_size / 4).saturating_sub(1);
            for i in 0..entries_per_sec {
                let sid = read_u32(sec, i * 4)?;
                if sid == FREE_SECT || sid == END_OF_CHAIN {
                    break;
                }
                if sid <= MAX_REG_SECT {
                    fat_sector_ids.push(sid);
                }
            }
            difat_sid = read_u32(sec, entries_per_sec * 4)?;
            difat_seen += 1;
        }

        // 2. Build FAT array.
        let mut fat = Vec::with_capacity(fat_sector_ids.len() * (sector_size / 4));
        for sid in fat_sector_ids {
            let sec = Self::sector_slice(data, sector_size, sid)?;
            for chunk in sec.chunks_exact(4) {
                fat.push(u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
            }
        }

        // 3. Read directory stream and parse 128-byte entries.
        let dir_bytes = Self::read_fat_chain(data, sector_size, &fat, first_dir_sector, None)?;
        let mut entries = Vec::with_capacity(dir_bytes.len() / 128);
        for (id, raw) in dir_bytes.chunks_exact(128).enumerate() {
            let name_byte_len = read_u16(raw, 0x40)? as usize;
            let object_type = raw[0x42];
            let left_sibling_id = read_u32(raw, 0x44)?;
            let right_sibling_id = read_u32(raw, 0x48)?;
            let child_id = read_u32(raw, 0x4C)?;
            let start_sector = read_u32(raw, 0x74)?;
            let raw_size = read_u64(raw, 0x78)?;
            // Per [MS-CFB] §2.6.1, v3 uses only the low 32 bits of stream size.
            let stream_size = if major_version == 3 {
                raw_size & 0xFFFF_FFFF
            } else {
                raw_size
            };
            let clamped_len = name_byte_len.min(64);
            let utf16_units: Vec<u16> = raw[..clamped_len]
                .chunks_exact(2)
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .take_while(|&u| u != 0)
                .collect();
            let name = String::from_utf16_lossy(&utf16_units);
            entries.push(CfbEntry {
                id,
                name,
                object_type,
                start_sector,
                stream_size,
                child_id,
                left_sibling_id,
                right_sibling_id,
            });
        }

        // 4. Read MiniFAT if present.
        let mut mini_fat = Vec::new();
        if first_minifat_sector <= MAX_REG_SECT && num_minifat_sectors > 0 {
            let mf_bytes =
                Self::read_fat_chain(data, sector_size, &fat, first_minifat_sector, None)?;
            mini_fat.reserve(mf_bytes.len() / 4);
            for chunk in mf_bytes.chunks_exact(4) {
                mini_fat.push(u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
            }
        }

        // 5. Read root mini-stream container if Root Entry has one.
        let mini_stream = if let Some(root) = entries.first() {
            if root.object_type == OBJ_ROOT
                && root.start_sector <= MAX_REG_SECT
                && root.stream_size > 0
            {
                Self::read_fat_chain(
                    data,
                    sector_size,
                    &fat,
                    root.start_sector,
                    Some(root.stream_size as usize),
                )?
            } else {
                Vec::new()
            }
        } else {
            Vec::new()
        };

        Ok(Self {
            data,
            major_version,
            sector_size,
            mini_sector_size,
            mini_stream_cutoff,
            fat,
            mini_fat,
            entries,
            mini_stream,
        })
    }

    pub fn major_version(&self) -> u16 {
        self.major_version
    }

    pub fn entries(&self) -> &[CfbEntry] {
        &self.entries
    }

    /// List all stream paths (slash-separated from the root storage).
    pub fn list_streams(&self) -> Vec<(String, u64)> {
        let mut out = Vec::new();
        if let Some(root) = self.entries.first() {
            if root.child_id != NO_STREAM {
                let mut visited = vec![false; self.entries.len()];
                self.walk_dir(root.child_id as usize, "", &mut visited, &mut out);
            }
        }
        out
    }

    fn walk_dir_entries(
        &self,
        idx: usize,
        prefix: &str,
        visited: &mut [bool],
        out: &mut Vec<(String, usize)>,
    ) {
        if idx >= self.entries.len() || visited[idx] {
            return;
        }
        visited[idx] = true;
        let entry = &self.entries[idx];
        if entry.left_sibling_id != NO_STREAM {
            self.walk_dir_entries(entry.left_sibling_id as usize, prefix, visited, out);
        }
        let path = if prefix.is_empty() {
            entry.name.clone()
        } else {
            format!("{prefix}/{}", entry.name)
        };
        if entry.object_type == OBJ_STREAM {
            out.push((path, idx));
        } else if entry.object_type == OBJ_STORAGE && entry.child_id != NO_STREAM {
            self.walk_dir_entries(entry.child_id as usize, &path, visited, out);
        }
        if entry.right_sibling_id != NO_STREAM {
            self.walk_dir_entries(entry.right_sibling_id as usize, prefix, visited, out);
        }
    }

    fn walk_dir(
        &self,
        idx: usize,
        prefix: &str,
        visited: &mut [bool],
        out: &mut Vec<(String, u64)>,
    ) {
        let mut entries = Vec::new();
        self.walk_dir_entries(idx, prefix, visited, &mut entries);
        for (path, entry_idx) in entries {
            out.push((path, self.entries[entry_idx].stream_size));
        }
    }

    /// Read a stream by its exact full path (case-insensitive) before falling
    /// back to a bare leaf-name match.
    pub fn read_stream(&self, target: &str) -> Result<Vec<u8>> {
        let norm = target.trim_start_matches('/').to_lowercase();
        let mut indexed = Vec::new();
        if let Some(root) = self.entries.first() {
            if root.child_id != NO_STREAM {
                let mut visited = vec![false; self.entries.len()];
                self.walk_dir_entries(root.child_id as usize, "", &mut visited, &mut indexed);
            }
        }
        let entry = indexed
            .iter()
            .find(|(p, _)| p.to_lowercase() == norm)
            .map(|&(_, idx)| &self.entries[idx])
            .or_else(|| {
                let base = norm.rsplit('/').next().unwrap_or(&norm);
                self.entries
                    .iter()
                    .find(|e| e.object_type == OBJ_STREAM && e.name.to_lowercase() == base)
            })
            .ok_or_else(|| SkpError::not_found(format!("CFB stream '{target}'")))?;

        self.read_entry(entry)
    }

    /// Read a specific stream directory entry.
    pub fn read_entry(&self, entry: &CfbEntry) -> Result<Vec<u8>> {
        if entry.stream_size == 0 {
            return Ok(Vec::new());
        }
        if entry.stream_size as usize > MAX_CFB_STREAM_BYTES {
            return Err(SkpError::size_limit(format!(
                "CFB stream '{}' size {} exceeds limit",
                entry.name, entry.stream_size
            )));
        }
        if entry.stream_size < self.mini_stream_cutoff {
            self.read_mini_chain(entry.start_sector, entry.stream_size as usize)
        } else {
            Self::read_fat_chain(
                self.data,
                self.sector_size,
                &self.fat,
                entry.start_sector,
                Some(entry.stream_size as usize),
            )
        }
    }

    fn sector_slice(data: &'a [u8], sector_size: usize, sid: u32) -> Result<&'a [u8]> {
        let start = (sid as usize + 1)
            .checked_mul(sector_size)
            .ok_or_else(|| cfb_err("sector offset overflow"))?;
        let end = start
            .checked_add(sector_size)
            .ok_or_else(|| cfb_err("sector end overflow"))?;
        data.get(start..end)
            .ok_or_else(|| SkpError::truncated(format!("CFB sector {sid} beyond EOF")))
    }

    fn read_fat_chain(
        data: &'a [u8],
        sector_size: usize,
        fat: &[u32],
        start: u32,
        expected_len: Option<usize>,
    ) -> Result<Vec<u8>> {
        let mut out = match expected_len {
            Some(n) => {
                if n > MAX_CFB_STREAM_BYTES {
                    return Err(SkpError::size_limit("CFB FAT chain exceeds limit"));
                }
                Vec::with_capacity(n)
            }
            None => Vec::new(),
        };
        let mut sid = start;
        let mut steps = 0usize;
        while sid <= MAX_REG_SECT {
            if steps > MAX_CHAIN_STEPS {
                return Err(cfb_err("FAT chain cycle detected"));
            }
            let sec = Self::sector_slice(data, sector_size, sid)?;
            if let Some(exp) = expected_len {
                let rem = exp.saturating_sub(out.len());
                if rem == 0 {
                    break;
                }
                out.extend_from_slice(&sec[..rem.min(sec.len())]);
                if out.len() >= exp {
                    break;
                }
            } else {
                if out.len() + sec.len() > MAX_CFB_STREAM_BYTES {
                    return Err(SkpError::size_limit("CFB stream exceeds limit"));
                }
                out.extend_from_slice(sec);
            }
            sid = *fat
                .get(sid as usize)
                .ok_or_else(|| cfb_err(format!("FAT index {sid} out of range")))?;
            steps += 1;
        }
        Ok(out)
    }

    fn read_mini_chain(&self, start: u32, expected_len: usize) -> Result<Vec<u8>> {
        let mut out = Vec::with_capacity(expected_len);
        let mut sid = start;
        let mut steps = 0usize;
        while sid <= MAX_REG_SECT {
            if steps > MAX_CHAIN_STEPS {
                return Err(cfb_err("MiniFAT chain cycle detected"));
            }
            let off = (sid as usize)
                .checked_mul(self.mini_sector_size)
                .ok_or_else(|| cfb_err("mini-sector offset overflow"))?;
            let end = off
                .checked_add(self.mini_sector_size)
                .ok_or_else(|| cfb_err("mini-sector end overflow"))?;
            let sec = self
                .mini_stream
                .get(off..end)
                .ok_or_else(|| SkpError::truncated(format!("CFB mini-sector {sid} beyond EOF")))?;
            let rem = expected_len.saturating_sub(out.len());
            if rem == 0 {
                break;
            }
            out.extend_from_slice(&sec[..rem.min(sec.len())]);
            if out.len() >= expected_len {
                break;
            }
            sid = *self
                .mini_fat
                .get(sid as usize)
                .ok_or_else(|| cfb_err(format!("MiniFAT index {sid} out of range")))?;
            steps += 1;
        }
        Ok(out)
    }
}
