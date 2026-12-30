//! Clean-room Microsoft MFC `CArchive` binary object-graph deserializer (and
//! synthetic test encoder).
//!
//! Reference: public Microsoft MFC Technical Note 2 (Object Model / Archive
//! Serialization Format):
//! - `wNullTag = 0x0000`
//! - `wNewClassTag = 0xFFFF` (followed by `u16 schema`, `u16 name_len`, ASCII name)
//! - `wClassTag = 0x8000` (bit flag; low 15 bits = 1-based class/object index)
//! - `wBigObjectTag = 0x7FFF` (followed by `u32` tag with `dwBigClassTag = 0x8000_0000`)
//! - `ReadCount` / `WriteCount`: `u16` (`< 0xFFFF`), or `0xFFFF` + `u32` (`< 0xFFFF_FFFF`),
//!   or `0xFFFF` + `0xFFFF_FFFF` + `u64`
//! - UTF-16LE strings: prefix `0xFF 0xFE 0xFF <len>` (`< 0xFF`), or `0xFF` + `u16 len`,
//!   or `0xFF 0xFF 0xFF` + `u32 len`
//! - 1-based shared object table where new class entries AND new object entries
//!   are registered *before* member deserialization.

use crate::error::{ErrorCode, Result, SkpError};

pub const W_NULL_TAG: u16 = 0x0000;
pub const W_BIG_OBJECT_TAG: u16 = 0x7FFF;
pub const W_CLASS_TAG: u16 = 0x8000;
pub const W_NEW_CLASS_TAG: u16 = 0xFFFF;
pub const DW_BIG_CLASS_TAG: u32 = 0x8000_0000;

const MAX_OBJECT_TABLE: usize = 4_000_000;
const MAX_STRING_CHARS: usize = 16 * 1024 * 1024;

/// Class descriptor stored in the 1-based `CArchive` map table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ArchiveClass {
    pub name: String,
    pub schema: u16,
}

/// Entry stored in the 1-based `CArchive` map table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MapSlot {
    Class(ArchiveClass),
    Object {
        class_index: usize,
        object_id: usize,
    },
}

/// Result of reading an object header tag from a `CArchive` stream.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ObjectTag {
    /// `wNullTag (0x0000)`: null pointer / empty reference.
    Null,
    /// Reference to a previously deserialized object (1-based slot index).
    BackRef {
        slot_index: usize,
        class_name: String,
        object_id: usize,
    },
    /// Newly declared object instance (already registered in the 1-based map table).
    NewObject {
        slot_index: usize,
        class_name: String,
        schema: u16,
        object_id: usize,
    },
}

fn arch_err(detail: impl Into<String>) -> SkpError {
    SkpError::new(
        ErrorCode::ArchiveError,
        "שגיאה בקריאת זרם אובייקטים CArchive",
        "Error reading CArchive object stream",
    )
    .with_detail(detail)
}

/// Stateful reader for MFC `CArchive` binary streams.
pub struct CArchiveReader<'a> {
    data: &'a [u8],
    pos: usize,
    /// Index 0 is reserved (1-based indexing per Technical Note 2).
    map: Vec<MapSlot>,
    next_object_id: usize,
}

impl<'a> CArchiveReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            map: vec![MapSlot::Class(ArchiveClass {
                name: String::new(),
                schema: 0,
            })],
            next_object_id: 1,
        }
    }

    pub fn position(&self) -> usize {
        self.pos
    }

    pub fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.pos)
    }

    pub fn is_eof(&self) -> bool {
        self.pos >= self.data.len()
    }

    pub fn set_position(&mut self, pos: usize) -> Result<()> {
        if pos > self.data.len() {
            return Err(SkpError::truncated(format!(
                "seek {pos} past end {}",
                self.data.len()
            )));
        }
        self.pos = pos;
        Ok(())
    }

    pub fn read_bytes(&mut self, len: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(len)
            .ok_or_else(|| arch_err("offset overflow"))?;
        let slice = self.data.get(self.pos..end).ok_or_else(|| {
            SkpError::truncated(format!(
                "CArchive read {len} bytes at {} (len {})",
                self.pos,
                self.data.len()
            ))
        })?;
        self.pos = end;
        Ok(slice)
    }

    pub fn read_u8(&mut self) -> Result<u8> {
        Ok(self.read_bytes(1)?[0])
    }

    pub fn read_u16(&mut self) -> Result<u16> {
        let b = self.read_bytes(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    pub fn read_u32(&mut self) -> Result<u32> {
        let b = self.read_bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    pub fn read_u64(&mut self) -> Result<u64> {
        let b = self.read_bytes(8)?;
        Ok(u64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }

    pub fn read_f64(&mut self) -> Result<f64> {
        let b = self.read_bytes(8)?;
        Ok(f64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }

    pub fn read_bool(&mut self) -> Result<bool> {
        Ok(self.read_u8()? != 0)
    }

    /// `CArchive::ReadCount` (16-bit, 32-bit, or 64-bit count encoding).
    pub fn read_count(&mut self) -> Result<u64> {
        let w = self.read_u16()?;
        if w != 0xFFFF {
            return Ok(w as u64);
        }
        let dw = self.read_u32()?;
        if dw != 0xFFFF_FFFF {
            return Ok(dw as u64);
        }
        self.read_u64()
    }

    /// Read a `CArchive` string (supports `0xFF 0xFE 0xFF` UTF-16LE prefix and
    /// compact 8/16/32-bit length prefixes).
    pub fn read_carchive_string(&mut self) -> Result<String> {
        if self.remaining() == 0 {
            return Err(SkpError::truncated("expected CArchive string length"));
        }
        // Check UTF-16LE marker: 0xFF 0xFE 0xFF
        if self.remaining() >= 3
            && self.data[self.pos] == 0xFF
            && self.data[self.pos + 1] == 0xFE
            && self.data[self.pos + 2] == 0xFF
        {
            self.pos += 3;
            let char_len = self.read_string_length()?;
            if char_len > MAX_STRING_CHARS {
                return Err(SkpError::size_limit("UTF-16LE string length exceeds limit"));
            }
            let byte_len = char_len
                .checked_mul(2)
                .ok_or_else(|| arch_err("UTF-16LE byte length overflow"))?;
            let raw = self.read_bytes(byte_len)?;
            let units: Vec<u16> = raw
                .chunks_exact(2)
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .collect();
            return Ok(crate::normalize_hebrew_skp_text(&String::from_utf16_lossy(
                &units,
            )));
        }
        // ANSI/UTF-8/Windows-1255/DOS-862 fallback length-prefixed string.
        let byte_len = self.read_string_length()?;
        if byte_len > MAX_STRING_CHARS {
            return Err(SkpError::size_limit("string length exceeds limit"));
        }
        let raw = self.read_bytes(byte_len)?;
        Ok(crate::decode_skp_8bit_text(raw))
    }

    fn read_string_length(&mut self) -> Result<usize> {
        let b0 = self.read_u8()?;
        if b0 < 0xFF {
            return Ok(b0 as usize);
        }
        let w = self.read_u16()?;
        if w < 0xFFFF {
            return Ok(w as usize);
        }
        let dw = self.read_u32()?;
        Ok(dw as usize)
    }

    /// Read a runtime class descriptor (`wNewClassTag`, `wClassTag`, or `wBigObjectTag`).
    fn read_class_index(&mut self, tag: u32) -> Result<usize> {
        if tag == W_NEW_CLASS_TAG as u32 {
            let schema = self.read_u16()?;
            let name_len = self.read_u16()? as usize;
            if name_len > 256 {
                return Err(arch_err(format!("implausible class name len {name_len}")));
            }
            let name_bytes = self.read_bytes(name_len)?;
            let name = crate::decode_skp_8bit_text(name_bytes);
            if self.map.len() >= MAX_OBJECT_TABLE {
                return Err(SkpError::size_limit("CArchive class table full"));
            }
            let idx = self.map.len();
            self.map.push(MapSlot::Class(ArchiveClass { name, schema }));
            Ok(idx)
        } else {
            let idx = (tag & !DW_BIG_CLASS_TAG) as usize;
            match self.map.get(idx) {
                Some(MapSlot::Class(_)) => Ok(idx),
                _ => Err(arch_err(format!("invalid class tag index {idx}"))),
            }
        }
    }

    /// Read an object tag per Technical Note 2.
    ///
    /// Both newly introduced classes and newly allocated object instances are
    /// inserted into the 1-based `map` *before* member fields are read.
    pub fn read_object_tag(&mut self) -> Result<ObjectTag> {
        let w = self.read_u16()?;
        if w == W_NULL_TAG {
            return Ok(ObjectTag::Null);
        }
        if w == W_BIG_OBJECT_TAG {
            let dw = self.read_u32()?;
            if dw & DW_BIG_CLASS_TAG != 0 {
                let class_idx = self.read_class_index(dw)?;
                return self.register_object(class_idx);
            }
            return self.resolve_backref(dw as usize);
        }
        if w == W_NEW_CLASS_TAG {
            let class_idx = self.read_class_index(W_NEW_CLASS_TAG as u32)?;
            return self.register_object(class_idx);
        }
        if w & W_CLASS_TAG != 0 {
            let class_idx = (w & !W_CLASS_TAG) as usize;
            match self.map.get(class_idx) {
                Some(MapSlot::Class(_)) => return self.register_object(class_idx),
                _ => return Err(arch_err(format!("unknown class tag 0x{w:04X}"))),
            }
        }
        self.resolve_backref(w as usize)
    }

    fn register_object(&mut self, class_index: usize) -> Result<ObjectTag> {
        if self.map.len() >= MAX_OBJECT_TABLE {
            return Err(SkpError::size_limit("CArchive object table full"));
        }
        let (class_name, schema) = match self.map.get(class_index) {
            Some(MapSlot::Class(c)) => (c.name.clone(), c.schema),
            _ => return Err(arch_err("class slot mismatch")),
        };
        let slot_index = self.map.len();
        let object_id = self.next_object_id;
        self.next_object_id += 1;
        self.map.push(MapSlot::Object {
            class_index,
            object_id,
        });
        Ok(ObjectTag::NewObject {
            slot_index,
            class_name,
            schema,
            object_id,
        })
    }

    fn resolve_backref(&self, slot_index: usize) -> Result<ObjectTag> {
        match self.map.get(slot_index) {
            Some(MapSlot::Object {
                class_index,
                object_id,
            }) => {
                let class_name = match self.map.get(*class_index) {
                    Some(MapSlot::Class(c)) => c.name.clone(),
                    _ => String::new(),
                };
                Ok(ObjectTag::BackRef {
                    slot_index,
                    class_name,
                    object_id: *object_id,
                })
            }
            _ => Err(arch_err(format!("invalid object back-ref {slot_index}"))),
        }
    }

    pub fn map_len(&self) -> usize {
        self.map.len()
    }
}

/// Stateful writer for generating valid MFC `CArchive` binary streams
/// (used for synthetic fixture tests).
pub struct CArchiveWriter {
    buf: Vec<u8>,
    classes: std::collections::HashMap<String, usize>,
    next_slot: usize,
}

impl Default for CArchiveWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl CArchiveWriter {
    pub fn new() -> Self {
        Self {
            buf: Vec::new(),
            classes: std::collections::HashMap::new(),
            next_slot: 1, // 1-based table
        }
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    pub fn write_u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    pub fn write_u16(&mut self, v: u16) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn write_u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn write_u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn write_f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn write_bool(&mut self, v: bool) {
        self.write_u8(u8::from(v));
    }

    pub fn write_count(&mut self, count: u64) {
        if count < 0xFFFF {
            self.write_u16(count as u16);
        } else if count < 0xFFFF_FFFF {
            self.write_u16(0xFFFF);
            self.write_u32(count as u32);
        } else {
            self.write_u16(0xFFFF);
            self.write_u32(0xFFFF_FFFF);
            self.write_u64(count);
        }
    }

    pub fn write_utf16_string(&mut self, s: &str) {
        let units: Vec<u16> = s.encode_utf16().collect();
        self.buf.extend_from_slice(&[0xFF, 0xFE, 0xFF]);
        let len = units.len();
        if len < 0xFF {
            self.write_u8(len as u8);
        } else if len < 0xFFFF {
            self.write_u8(0xFF);
            self.write_u16(len as u16);
        } else {
            self.write_u8(0xFF);
            self.write_u16(0xFFFF);
            self.write_u32(len as u32);
        }
        for u in units {
            self.write_u16(u);
        }
    }

    pub fn write_null_tag(&mut self) {
        self.write_u16(W_NULL_TAG);
    }

    /// Write a new object tag (emitting `wNewClassTag` on first occurrence,
    /// `wClassTag | idx` or `wBigObjectTag` + `dwBigClassTag | idx` afterwards).
    /// Returns the 1-based slot index assigned to the new object.
    pub fn write_new_object(&mut self, class_name: &str, schema: u16) -> usize {
        if let Some(&class_idx) = self.classes.get(class_name) {
            if class_idx < W_BIG_OBJECT_TAG as usize {
                self.write_u16(W_CLASS_TAG | class_idx as u16);
            } else {
                self.write_u16(W_BIG_OBJECT_TAG);
                self.write_u32(DW_BIG_CLASS_TAG | class_idx as u32);
            }
        } else {
            self.write_u16(W_NEW_CLASS_TAG);
            self.write_u16(schema);
            self.write_u16(class_name.len() as u16);
            self.buf.extend_from_slice(class_name.as_bytes());
            let class_idx = self.next_slot;
            self.next_slot += 1;
            self.classes.insert(class_name.to_string(), class_idx);
        }
        let obj_slot = self.next_slot;
        self.next_slot += 1;
        obj_slot
    }

    pub fn write_backref(&mut self, slot_index: usize) {
        if slot_index < W_BIG_OBJECT_TAG as usize {
            self.write_u16(slot_index as u16);
        } else {
            self.write_u16(W_BIG_OBJECT_TAG);
            self.write_u32(slot_index as u32);
        }
    }
}
