//! Header parsing and multi-format container dispatcher for `.skp` files.
//!
//! Supported containers:
//! - Modern VFF / ZIP container (v2021+): `PK\x03\x04` archive past the UTF-16LE
//!   version header containing `model.dat` TLV records, `materials/*.xml`, and
//!   `meta/*` descriptors.
//! - Classic `[MS-CFB]` compound file container (v3-v2020) wrapping an MFC
//!   `CArchive` object graph.
//! - Raw classic MFC `CArchive` stream immediately following the version header.
//!
//! The 32-byte format identification header is represented strictly as numeric
//! hex constants.

use std::collections::{BTreeMap, HashMap};

use crate::carchive::{CArchiveReader, ObjectTag};
use crate::cfb::{is_cfb, CfbFile};
use crate::error::{Result, SkpError};
use crate::model::{
    identity_mat4, CComponentDefinition, CComponentInstance, CEdge, CEdgeUse, CFace, CLoop,
    CVertex, CameraScene, ContainerKind, DimensionRecord, EntitySet, FileHeader, Layer, Material,
    SectionPlane, SkpScene, Text3dRecord, INCH_TO_M,
};
use crate::xml::parse_material_xml;
use crate::zip_io::{find_zip_offset, read_zip_entries};

/// Exact 32-byte UTF-16LE length-prefixed format identification header.
pub const FORMAT_MAGIC_BYTES: [u8; 32] = [
    0xFF, 0xFE, 0xFF, 0x0E, 0x53, 0x00, 0x6B, 0x00, 0x65, 0x00, 0x74, 0x00, 0x63, 0x00, 0x68, 0x00,
    0x55, 0x00, 0x70, 0x00, 0x20, 0x00, 0x4D, 0x00, 0x6F, 0x00, 0x64, 0x00, 0x65, 0x00, 0x6C, 0x00,
];

/// Binary TLV chunk tags stored inside `model.dat` of VFF containers.
pub const TLV_FORMAT_META: u16 = 0x0001;
pub const TLV_LAYER: u16 = 0x0101;
pub const TLV_MATERIAL: u16 = 0x0102;
pub const TLV_COMPONENT_DEF: u16 = 0x0201;
pub const TLV_VERTEX: u16 = 0x0301;
pub const TLV_EDGE: u16 = 0x0302;
pub const TLV_FACE: u16 = 0x0303;
pub const TLV_INSTANCE: u16 = 0x0304;
pub const TLV_SECTION_PLANE: u16 = 0x0401;
pub const TLV_CAMERA: u16 = 0x0402;
pub const TLV_DIMENSION: u16 = 0x0403;
pub const TLV_TEXT3D: u16 = 0x0404;
/// Lossless self-describing JSON payload chunk for exact round-trips.
pub const TLV_LOSSLESS_SCENE: u16 = 0xFF10;

/// Encryption marker signature occasionally seen in DRM-protected containers.
const ENCRYPTED_MARKERS: &[&[u8]] = &[b"EncryptedPackage", b"DRMPACKAGE", b"CRYPTHDR"];

/// Parse a `0xFF 0xFE 0xFF <len>` UTF-16LE length-prefixed header string.
pub fn read_utf16_header_str(data: &[u8], offset: usize) -> Result<(String, usize)> {
    let prefix = data
        .get(offset..offset + 4)
        .ok_or_else(|| SkpError::truncated(format!("UTF-16LE header prefix at {offset}")))?;
    if prefix[0] != 0xFF || prefix[1] != 0xFE || prefix[2] != 0xFF {
        return Err(SkpError::invalid_header(format!(
            "expected FF FE FF prefix at offset {offset}, got {:02X} {:02X} {:02X}",
            prefix[0], prefix[1], prefix[2]
        )));
    }
    let mut pos = offset + 3;
    let b0 = data[pos] as usize;
    pos += 1;
    let char_len = if b0 < 0xFF {
        b0
    } else {
        let w = data
            .get(pos..pos + 2)
            .ok_or_else(|| SkpError::truncated("UTF-16LE extended length"))?;
        pos += 2;
        u16::from_le_bytes([w[0], w[1]]) as usize
    };
    let byte_len = char_len
        .checked_mul(2)
        .ok_or_else(|| SkpError::invalid_header("UTF-16LE length overflow"))?;
    let raw = data
        .get(pos..pos + byte_len)
        .ok_or_else(|| SkpError::truncated(format!("UTF-16LE header body at {pos}")))?;
    let units: Vec<u16> = raw
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    Ok((String::from_utf16_lossy(&units), pos + byte_len))
}

/// Write a `0xFF 0xFE 0xFF <len>` UTF-16LE header string.
pub fn write_utf16_header_str(out: &mut Vec<u8>, s: &str) {
    let units: Vec<u16> = s.encode_utf16().collect();
    out.extend_from_slice(&[0xFF, 0xFE, 0xFF]);
    if units.len() < 0xFF {
        out.push(units.len() as u8);
    } else {
        out.push(0xFF);
        out.extend_from_slice(&(units.len() as u16).to_le_bytes());
    }
    for u in units {
        out.extend_from_slice(&u.to_le_bytes());
    }
}

fn format_guid(bytes: &[u8]) -> String {
    if bytes.len() < 16 {
        return "00000000-0000-0000-0000-000000000000".to_string();
    }
    let d1 = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
    let d2 = u16::from_le_bytes([bytes[4], bytes[5]]);
    let d3 = u16::from_le_bytes([bytes[6], bytes[7]]);
    format!(
        "{d1:08x}-{d2:04x}-{d3:04x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]
    )
}

fn parse_version_triple(ver_str: &str) -> (u32, u32, u32) {
    let clean = ver_str.trim().trim_start_matches('{').trim_end_matches('}');
    let mut parts = clean.split('.').map(|p| p.parse::<u32>().unwrap_or(0));
    let major = parts.next().unwrap_or(0);
    let minor = parts.next().unwrap_or(0);
    let build = parts.next().unwrap_or(0);
    (major, minor, build)
}

fn detect_encryption(data: &[u8]) -> bool {
    let scan = &data[..data.len().min(65_536)];
    ENCRYPTED_MARKERS
        .iter()
        .any(|m| scan.windows(m.len()).any(|w| w == *m))
}

/// Parse only the header block and classify the container family.
pub fn parse_header(data: &[u8]) -> Result<FileHeader> {
    if data.len() < FORMAT_MAGIC_BYTES.len() {
        return Err(SkpError::truncated(format!(
            "file is {} bytes, minimum header magic is {} bytes",
            data.len(),
            FORMAT_MAGIC_BYTES.len()
        )));
    }
    if detect_encryption(data) {
        return Err(SkpError::encrypted("container carries encryption marker"));
    }
    if data[..FORMAT_MAGIC_BYTES.len()] != FORMAT_MAGIC_BYTES {
        if is_cfb(data) {
            return Err(SkpError::encrypted(
                "raw OLE container without standard format magic header",
            ));
        }
        return Err(SkpError::invalid_header(
            "missing 32-byte UTF-16LE format identification magic header",
        ));
    }

    let (ver_str, after_ver) = read_utf16_header_str(data, FORMAT_MAGIC_BYTES.len())?;
    let (major, minor, build) = parse_version_triple(&ver_str);
    if major == 0 {
        return Err(SkpError::unsupported_version(format!(
            "invalid format version string '{ver_str}'"
        )));
    }

    // 16-byte GUID follows version string.
    let guid_bytes = data
        .get(after_ver..after_ver + 16)
        .ok_or_else(|| SkpError::truncated("missing 16-byte header GUID"))?;
    let guid = format_guid(guid_bytes);
    let after_guid = after_ver + 16;

    // Optional encryption flag check: reject explicit encrypted header marker bytes.
    if let Some(tail_hdr) = data.get(after_guid..after_guid + 4) {
        if tail_hdr == b"ENC\x01" || tail_hdr == b"ENC\x02" {
            return Err(SkpError::encrypted("header flags container as encrypted"));
        }
    }

    let rest = &data[after_guid..];
    // Only classify as modern VFF/ZIP when major_version >= 21, OR when a ZIP
    // appears right after the header (<= 512 bytes) and actually contains `model.dat`.
    // Classic v3-v20 CArchive streams can embed a `CSchemaZipFile` ZIP near EOF;
    // never mistake that trailing schema archive for a VFF container.
    if let Some(rel_zip) = find_zip_offset(rest) {
        let near_header = rel_zip <= 512;
        let payload_offset = after_guid + rel_zip;
        if major >= 21 || near_header {
            let has_model_dat = if major >= 21 {
                true
            } else {
                read_zip_entries(&data[payload_offset..])
                    .map(|m| m.keys().any(|k| k.eq_ignore_ascii_case("model.dat")))
                    .unwrap_or(false)
            };
            if has_model_dat {
                return Ok(FileHeader {
                    container_kind: ContainerKind::VffZip,
                    format_version: ver_str.trim_matches(|c| c == '{' || c == '}').to_string(),
                    major_version: major,
                    minor_version: minor,
                    build_version: build,
                    guid,
                    header_bytes: after_guid,
                    payload_offset,
                });
            }
        }
    }

    // Check for embedded [MS-CFB] compound file header near header start.
    let cfb_sig = crate::cfb::CFB_SIGNATURE;
    if let Some(rel_cfb) = rest[..rest.len().min(512)]
        .windows(8)
        .position(|w| w == cfb_sig)
    {
        return Ok(FileHeader {
            container_kind: ContainerKind::ClassicCfb,
            format_version: ver_str.trim_matches(|c| c == '{' || c == '}').to_string(),
            major_version: major,
            minor_version: minor,
            build_version: build,
            guid,
            header_bytes: after_guid,
            payload_offset: after_guid + rel_cfb,
        });
    }

    // Classic MFC CArchive stream: optional empty UTF-16LE string (`FF FE FF 00`)
    // + 4-byte timestamp before `CVersionMap` (`FF FF <schema> 0B 00 "CVersionMap"`).
    if rest.len() < 4 {
        return Err(SkpError::truncated("missing container body after header"));
    }
    let mut stream_offset = after_guid;
    if rest.len() >= 8 && rest[0] == 0xFF && rest[1] == 0xFE && rest[2] == 0xFF && rest[3] == 0x00 {
        // Optional empty string + 4-byte LE timestamp when followed by wNewClassTag.
        if rest.len() >= 10 && rest[8] == 0xFF && rest[9] == 0xFF {
            stream_offset = after_guid + 8;
        }
    }
    Ok(FileHeader {
        container_kind: ContainerKind::ClassicStream,
        format_version: ver_str.trim_matches(|c| c == '{' || c == '}').to_string(),
        major_version: major,
        minor_version: minor,
        build_version: build,
        guid,
        header_bytes: stream_offset,
        payload_offset: stream_offset,
    })
}

/// Decoded container bundle carrying both the parsed `SkpScene` and entry metadata.
pub struct DecodedContainer {
    pub scene: SkpScene,
    pub entries: Vec<String>,
    pub has_lossless_chunk: bool,
    pub warnings: Vec<String>,
}

/// Read and decode any supported `.skp` container into a `SkpScene`.
pub fn decode_container(data: &[u8]) -> Result<DecodedContainer> {
    let header = parse_header(data)?;
    let payload_offset = header.payload_offset;
    match header.container_kind {
        ContainerKind::VffZip => decode_vff_zip(header, &data[payload_offset..]),
        ContainerKind::ClassicCfb => {
            let cfb = CfbFile::open(&data[payload_offset..])?;
            let streams = cfb.list_streams();
            let entries: Vec<String> = streams.iter().map(|(p, _)| p.clone()).collect();
            let model_bytes = cfb
                .read_stream("Model")
                .or_else(|_| cfb.read_stream("model.dat"))
                .or_else(|_| {
                    streams
                        .first()
                        .ok_or_else(|| SkpError::corrupt("CFB container has no streams"))
                        .and_then(|(p, _)| cfb.read_stream(p))
                })?;
            decode_classic_carchive(header, &model_bytes, entries)
        }
        ContainerKind::ClassicStream => decode_classic_carchive(
            header,
            &data[data.len().min(payload_offset)..],
            vec!["stream:Model".to_string()],
        ),
    }
}

// ============================================================================
// Modern VFF / ZIP TLV container decoder
// ============================================================================

fn decode_vff_zip(header: FileHeader, zip_bytes: &[u8]) -> Result<DecodedContainer> {
    let map = read_zip_entries(zip_bytes)?;
    let entries: Vec<String> = map.keys().cloned().collect();
    let mut warnings = Vec::new();
    let mut metadata = BTreeMap::new();
    let mut xml_materials: Vec<Material> = Vec::new();

    // Parse meta/* JSON/text entries.
    for (name, bytes) in &map {
        let lower = name.to_ascii_lowercase();
        if lower.starts_with("meta/") && lower.ends_with(".json") {
            if let Ok(val) = serde_json::from_slice::<serde_json::Value>(bytes) {
                if let Some(obj) = val.as_object() {
                    for (k, v) in obj {
                        let s = match v {
                            serde_json::Value::String(s) => s.clone(),
                            other => other.to_string(),
                        };
                        metadata.insert(k.clone(), s);
                    }
                }
            }
        } else if lower.starts_with("materials/") && lower.ends_with(".xml") {
            let fallback_id = name
                .rsplit('/')
                .next()
                .unwrap_or(name)
                .trim_end_matches(".xml")
                .trim_end_matches(".XML");
            let text = String::from_utf8_lossy(bytes);
            if let Some(mat) = parse_material_xml(fallback_id, &text) {
                xml_materials.push(mat);
            } else {
                warnings.push(format!("failed to parse material xml '{name}'"));
            }
        }
    }

    let mut scene = SkpScene {
        header,
        layers: Vec::new(),
        materials: Vec::new(),
        definitions: Vec::new(),
        entities: EntitySet::default(),
        section_planes: Vec::new(),
        scenes: Vec::new(),
        dimensions: Vec::new(),
        texts: Vec::new(),
        metadata,
    };

    let mut has_lossless_chunk = false;
    if let Some(model_dat) = map.get("model.dat").or_else(|| {
        map.iter()
            .find(|(k, _)| k.eq_ignore_ascii_case("model.dat"))
            .map(|(_, v)| v)
    }) {
        has_lossless_chunk = parse_model_dat_tlv(model_dat, &mut scene, &mut warnings)?;
    } else {
        warnings.push("ZIP container does not include model.dat".to_string());
    }

    // Merge XML materials without overwriting richer TLV/lossless definitions.
    if !has_lossless_chunk {
        for xm in xml_materials {
            if !scene.materials.iter().any(|m| m.id == xm.id) {
                scene.materials.push(xm);
            }
        }
    }

    Ok(DecodedContainer {
        scene,
        entries,
        has_lossless_chunk,
        warnings,
    })
}

struct TlvCursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> TlvCursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.pos)
    }

    fn read_bytes(&mut self, len: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(len)
            .ok_or_else(|| SkpError::corrupt("TLV offset overflow"))?;
        let slice = self
            .data
            .get(self.pos..end)
            .ok_or_else(|| SkpError::truncated(format!("TLV read {len} at {}", self.pos)))?;
        self.pos = end;
        Ok(slice)
    }

    fn read_u8(&mut self) -> Result<u8> {
        Ok(self.read_bytes(1)?[0])
    }

    fn read_u16(&mut self) -> Result<u16> {
        let b = self.read_bytes(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    fn read_u32(&mut self) -> Result<u32> {
        let b = self.read_bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    fn read_f64(&mut self) -> Result<f64> {
        let b = self.read_bytes(8)?;
        Ok(f64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }

    fn read_str(&mut self) -> Result<String> {
        let len = self.read_u16()? as usize;
        let b = self.read_bytes(len)?;
        Ok(String::from_utf8_lossy(b).to_string())
    }

    fn read_opt_str(&mut self) -> Result<Option<String>> {
        let s = self.read_str()?;
        if s.is_empty() {
            Ok(None)
        } else {
            Ok(Some(s))
        }
    }

    fn read_pt3_inches_to_m(&mut self) -> Result<[f64; 3]> {
        Ok([
            self.read_f64()? * INCH_TO_M,
            self.read_f64()? * INCH_TO_M,
            self.read_f64()? * INCH_TO_M,
        ])
    }

    fn read_vec3(&mut self) -> Result<[f64; 3]> {
        Ok([self.read_f64()?, self.read_f64()?, self.read_f64()?])
    }

    fn read_mat4_inches_to_m(&mut self) -> Result<[f64; 16]> {
        let mut m = [0.0f64; 16];
        for slot in &mut m {
            *slot = self.read_f64()?;
        }
        // Convert affine translation components (column 3, rows 0..3) from inches to metres.
        m[12] *= INCH_TO_M;
        m[13] *= INCH_TO_M;
        m[14] *= INCH_TO_M;
        Ok(m)
    }
}

fn read_tlv_loop(c: &mut TlvCursor<'_>) -> Result<CLoop> {
    let count = c.read_u32()? as usize;
    let mut edge_uses = Vec::with_capacity(count.min(4096));
    for _ in 0..count {
        let edge_id = c.read_u32()?;
        let reversed = c.read_u8()? != 0;
        edge_uses.push(CEdgeUse { edge_id, reversed });
    }
    Ok(CLoop { edge_uses })
}

fn parse_model_dat_tlv(
    data: &[u8],
    scene: &mut SkpScene,
    warnings: &mut Vec<String>,
) -> Result<bool> {
    let mut c = TlvCursor::new(data);
    let mut lossless_scene: Option<SkpScene> = None;

    while c.remaining() >= 6 {
        let tag = c.read_u16()?;
        let len = c.read_u32()? as usize;
        if len > c.remaining() {
            return Err(SkpError::truncated(format!(
                "TLV record 0x{tag:04X} declares {len} bytes, only {} remain",
                c.remaining()
            )));
        }
        let payload = c.read_bytes(len)?;
        match tag {
            TLV_FORMAT_META => {
                let mut pc = TlvCursor::new(payload);
                if pc.remaining() >= 2 {
                    let k = pc.read_str()?;
                    let v = pc.read_str()?;
                    scene.metadata.insert(k, v);
                }
            }
            TLV_LAYER => {
                let mut pc = TlvCursor::new(payload);
                let id = pc.read_str()?;
                let name = pc.read_str()?;
                let visible = pc.read_u8()? != 0;
                let r = pc.read_u8()?;
                let g = pc.read_u8()?;
                let b = pc.read_u8()?;
                let a = pc.read_u8()?;
                scene.layers.push(Layer {
                    id,
                    name,
                    visible,
                    rgba: [r, g, b, a],
                });
            }
            TLV_MATERIAL => {
                let mut pc = TlvCursor::new(payload);
                let id = pc.read_str()?;
                let name = pc.read_str()?;
                let r = pc.read_u8()?;
                let g = pc.read_u8()?;
                let b = pc.read_u8()?;
                let a = pc.read_u8()?;
                let opacity = pc.read_f64()?;
                scene.materials.push(Material {
                    id,
                    name,
                    rgba: [r, g, b, a],
                    opacity,
                });
            }
            TLV_COMPONENT_DEF => {
                let mut pc = TlvCursor::new(payload);
                let def = parse_component_def_tlv(&mut pc)?;
                scene.definitions.push(def);
            }
            TLV_VERTEX => {
                let mut pc = TlvCursor::new(payload);
                scene.entities.vertices.push(parse_vertex_tlv(&mut pc)?);
            }
            TLV_EDGE => {
                let mut pc = TlvCursor::new(payload);
                scene.entities.edges.push(parse_edge_tlv(&mut pc)?);
            }
            TLV_FACE => {
                let mut pc = TlvCursor::new(payload);
                scene.entities.faces.push(parse_face_tlv(&mut pc)?);
            }
            TLV_INSTANCE => {
                let mut pc = TlvCursor::new(payload);
                scene.entities.instances.push(parse_instance_tlv(&mut pc)?);
            }
            TLV_SECTION_PLANE => {
                let mut pc = TlvCursor::new(payload);
                let id = pc.read_str()?;
                let name = pc.read_str()?;
                let origin = pc.read_pt3_inches_to_m()?;
                let normal = pc.read_vec3()?;
                let active = pc.read_u8()? != 0;
                scene.section_planes.push(SectionPlane {
                    id,
                    name,
                    origin,
                    normal,
                    active,
                });
            }
            TLV_CAMERA => {
                let mut pc = TlvCursor::new(payload);
                let id = pc.read_str()?;
                let name = pc.read_str()?;
                let eye = pc.read_pt3_inches_to_m()?;
                let target = pc.read_pt3_inches_to_m()?;
                let up = pc.read_vec3()?;
                let fov_deg = pc.read_f64()?;
                let perspective = pc.read_u8()? != 0;
                scene.scenes.push(CameraScene {
                    id,
                    name,
                    eye,
                    target,
                    up,
                    fov_deg,
                    perspective,
                });
            }
            TLV_DIMENSION => {
                let mut pc = TlvCursor::new(payload);
                let id = pc.read_str()?;
                let start = pc.read_pt3_inches_to_m()?;
                let end = pc.read_pt3_inches_to_m()?;
                let offset = pc.read_pt3_inches_to_m()?;
                let value_m = pc.read_f64()? * INCH_TO_M;
                let text = pc.read_str()?;
                let layer_id = pc.read_opt_str()?;
                let storey_id = if pc.remaining() >= 2 {
                    pc.read_opt_str()?
                } else {
                    None
                };
                scene.dimensions.push(DimensionRecord {
                    id,
                    start,
                    end,
                    offset,
                    value_m,
                    text,
                    layer_id,
                    storey_id,
                });
            }
            TLV_TEXT3D => {
                let mut pc = TlvCursor::new(payload);
                let id = pc.read_str()?;
                let text = pc.read_str()?;
                let position = pc.read_pt3_inches_to_m()?;
                let height_m = pc.read_f64()? * INCH_TO_M;
                let layer_id = pc.read_opt_str()?;
                let storey_id = if pc.remaining() >= 2 {
                    pc.read_opt_str()?
                } else {
                    None
                };
                scene.texts.push(Text3dRecord {
                    id,
                    text,
                    position,
                    height_m,
                    layer_id,
                    storey_id,
                });
            }
            TLV_LOSSLESS_SCENE => match serde_json::from_slice::<SkpScene>(payload) {
                Ok(mut restored) => {
                    restored.header = scene.header.clone();
                    lossless_scene = Some(restored);
                }
                Err(e) => warnings.push(format!("failed to decode lossless chunk: {e}")),
            },
            unknown => {
                warnings.push(format!(
                    "skipped unknown model.dat TLV tag 0x{unknown:04X} ({len} bytes)"
                ));
            }
        }
    }

    if let Some(restored) = lossless_scene {
        *scene = restored;
        return Ok(true);
    }
    Ok(false)
}

fn parse_vertex_tlv(c: &mut TlvCursor<'_>) -> Result<CVertex> {
    Ok(CVertex {
        id: c.read_u32()?,
        pos: c.read_pt3_inches_to_m()?,
    })
}

fn parse_edge_tlv(c: &mut TlvCursor<'_>) -> Result<CEdge> {
    let id = c.read_u32()?;
    let start = c.read_u32()?;
    let end = c.read_u32()?;
    let flags = c.read_u8()?;
    let layer_id = if c.remaining() >= 2 {
        c.read_opt_str()?
    } else {
        None
    };
    Ok(CEdge {
        id,
        start,
        end,
        soft: flags & 0x01 != 0,
        smooth: flags & 0x02 != 0,
        hidden: flags & 0x04 != 0,
        layer_id,
    })
}

fn parse_face_tlv(c: &mut TlvCursor<'_>) -> Result<CFace> {
    let id = c.read_u32()?;
    let plane = [
        c.read_f64()?,
        c.read_f64()?,
        c.read_f64()?,
        c.read_f64()? * INCH_TO_M,
    ];
    let outer_loop = read_tlv_loop(c)?;
    let inner_count = c.read_u32()? as usize;
    let mut inner_loops = Vec::with_capacity(inner_count.min(256));
    for _ in 0..inner_count {
        inner_loops.push(read_tlv_loop(c)?);
    }
    let front_material_id = c.read_opt_str()?;
    let back_material_id = c.read_opt_str()?;
    let layer_id = c.read_opt_str()?;
    Ok(CFace {
        id,
        plane,
        outer_loop,
        inner_loops,
        front_material_id,
        back_material_id,
        layer_id,
        uv_front: None,
        uv_back: None,
    })
}

fn parse_instance_tlv(c: &mut TlvCursor<'_>) -> Result<CComponentInstance> {
    let id = c.read_str()?;
    let name = c.read_str()?;
    let definition_id = c.read_str()?;
    let transform = c.read_mat4_inches_to_m()?;
    let layer_id = c.read_opt_str()?;
    let material_id = c.read_opt_str()?;
    let flags = c.read_u8()?;
    Ok(CComponentInstance {
        id,
        name,
        definition_id,
        transform,
        layer_id,
        material_id,
        is_group: flags & 0x01 != 0,
        hidden: flags & 0x02 != 0,
    })
}

fn parse_component_def_tlv(c: &mut TlvCursor<'_>) -> Result<CComponentDefinition> {
    let id = c.read_str()?;
    let name = c.read_str()?;
    let description = c.read_str()?;
    let is_group = c.read_u8()? != 0;
    let mut entities = EntitySet::default();
    while c.remaining() >= 6 {
        let sub_tag = c.read_u16()?;
        let sub_len = c.read_u32()? as usize;
        if sub_len > c.remaining() {
            return Err(SkpError::truncated(format!(
                "nested component TLV 0x{sub_tag:04X} overflows parent record"
            )));
        }
        let sub_bytes = c.read_bytes(sub_len)?;
        let mut sc = TlvCursor::new(sub_bytes);
        match sub_tag {
            TLV_VERTEX => entities.vertices.push(parse_vertex_tlv(&mut sc)?),
            TLV_EDGE => entities.edges.push(parse_edge_tlv(&mut sc)?),
            TLV_FACE => entities.faces.push(parse_face_tlv(&mut sc)?),
            TLV_INSTANCE => entities.instances.push(parse_instance_tlv(&mut sc)?),
            _ => {}
        }
    }
    Ok(CComponentDefinition {
        id,
        name,
        description,
        is_group,
        entities,
    })
}

// ============================================================================
// Classic MFC CArchive stream decoder (v3-v2020)
// ============================================================================

fn decode_classic_carchive(
    header: FileHeader,
    stream: &[u8],
    entries: Vec<String>,
) -> Result<DecodedContainer> {
    if crate::classic_archive::is_versioned_carchive(stream) {
        let res = crate::classic_archive::decode_versioned_carchive(header, stream, entries)?;
        return Ok(DecodedContainer {
            scene: res.scene,
            entries: res.entries,
            has_lossless_chunk: false,
            warnings: res.warnings,
        });
    }
    let mut ar = CArchiveReader::new(stream);
    let mut warnings = Vec::new();
    let mut scene = SkpScene {
        header,
        layers: Vec::new(),
        materials: Vec::new(),
        definitions: Vec::new(),
        entities: EntitySet::default(),
        section_planes: Vec::new(),
        scenes: Vec::new(),
        dimensions: Vec::new(),
        texts: Vec::new(),
        metadata: BTreeMap::new(),
    };

    // Map CArchive object slot IDs to entity IDs so back-references work cleanly.
    let mut slot_to_vertex_id: HashMap<usize, u32> = HashMap::new();
    let mut slot_to_edge_id: HashMap<usize, u32> = HashMap::new();
    let mut next_vid = 1u32;
    let mut next_eid = 1u32;
    let mut next_fid = 1u32;

    let count = ar.read_count()?;
    if count > 10_000_000 {
        return Err(SkpError::corrupt(format!(
            "implausible CArchive root object count {count}"
        )));
    }

    for _ in 0..count {
        if ar.is_eof() {
            warnings.push("CArchive stream ended before declared object count".to_string());
            break;
        }
        let tag = ar.read_object_tag()?;
        match tag {
            ObjectTag::Null | ObjectTag::BackRef { .. } => continue,
            ObjectTag::NewObject {
                slot_index,
                class_name,
                ..
            } => match class_name.as_str() {
                "CLayer" => {
                    let name = ar.read_carchive_string()?;
                    let visible = ar.read_bool()?;
                    let r = ar.read_u8()?;
                    let g = ar.read_u8()?;
                    let b = ar.read_u8()?;
                    let a = ar.read_u8()?;
                    scene.layers.push(Layer {
                        id: name.clone(),
                        name,
                        visible,
                        rgba: [r, g, b, a],
                    });
                }
                "CMaterial" => {
                    let name = ar.read_carchive_string()?;
                    let r = ar.read_u8()?;
                    let g = ar.read_u8()?;
                    let b = ar.read_u8()?;
                    let a = ar.read_u8()?;
                    let opacity = ar.read_f64()?;
                    scene.materials.push(Material {
                        id: name.clone(),
                        name,
                        rgba: [r, g, b, a],
                        opacity,
                    });
                }
                "CVertex" => {
                    let x = ar.read_f64()? * INCH_TO_M;
                    let y = ar.read_f64()? * INCH_TO_M;
                    let z = ar.read_f64()? * INCH_TO_M;
                    let vid = next_vid;
                    next_vid += 1;
                    slot_to_vertex_id.insert(slot_index, vid);
                    scene.entities.vertices.push(CVertex {
                        id: vid,
                        pos: [x, y, z],
                    });
                }
                "CEdge" => {
                    let start = read_ref_or_inline_vertex(
                        &mut ar,
                        &mut slot_to_vertex_id,
                        &mut scene.entities.vertices,
                        &mut next_vid,
                    )?;
                    let end = read_ref_or_inline_vertex(
                        &mut ar,
                        &mut slot_to_vertex_id,
                        &mut scene.entities.vertices,
                        &mut next_vid,
                    )?;
                    let soft = ar.read_bool()?;
                    let smooth = ar.read_bool()?;
                    let hidden = ar.read_bool()?;
                    let layer = ar.read_carchive_string()?;
                    let eid = next_eid;
                    next_eid += 1;
                    slot_to_edge_id.insert(slot_index, eid);
                    scene.entities.edges.push(CEdge {
                        id: eid,
                        start,
                        end,
                        soft,
                        smooth,
                        hidden,
                        layer_id: if layer.is_empty() { None } else { Some(layer) },
                    });
                }
                "CFace" => {
                    let plane = [
                        ar.read_f64()?,
                        ar.read_f64()?,
                        ar.read_f64()?,
                        ar.read_f64()? * INCH_TO_M,
                    ];
                    let loop_count = ar.read_count()? as usize;
                    let mut loops = Vec::with_capacity(loop_count.min(64));
                    for _ in 0..loop_count {
                        loops.push(read_carchive_loop(&mut ar, &slot_to_edge_id)?);
                    }
                    let front_mat = ar.read_carchive_string()?;
                    let back_mat = ar.read_carchive_string()?;
                    let layer = ar.read_carchive_string()?;
                    if let Some((outer_loop, inner_rest)) = loops.split_first() {
                        let fid = next_fid;
                        next_fid += 1;
                        scene.entities.faces.push(CFace {
                            id: fid,
                            plane,
                            outer_loop: outer_loop.clone(),
                            inner_loops: inner_rest.to_vec(),
                            front_material_id: (!front_mat.is_empty()).then_some(front_mat),
                            back_material_id: (!back_mat.is_empty()).then_some(back_mat),
                            layer_id: (!layer.is_empty()).then_some(layer),
                            uv_front: None,
                            uv_back: None,
                        });
                    }
                }
                "CComponentDefinition" => {
                    let id = ar.read_carchive_string()?;
                    let name = ar.read_carchive_string()?;
                    let description = ar.read_carchive_string()?;
                    let is_group = ar.read_bool()?;
                    let ent_count = ar.read_count()? as usize;
                    let mut def_entities = EntitySet::default();
                    let mut def_vmap = HashMap::new();
                    let mut def_emap = HashMap::new();
                    for _ in 0..ent_count {
                        read_carchive_def_entity(
                            &mut ar,
                            &mut def_entities,
                            &mut def_vmap,
                            &mut def_emap,
                            &mut next_vid,
                            &mut next_eid,
                            &mut next_fid,
                            &mut warnings,
                        )?;
                    }
                    scene.definitions.push(CComponentDefinition {
                        id,
                        name,
                        description,
                        is_group,
                        entities: def_entities,
                    });
                }
                "CComponentInstance" | "CGroup" => {
                    let is_group = class_name == "CGroup";
                    let id = ar.read_carchive_string()?;
                    let name = ar.read_carchive_string()?;
                    let def_id = ar.read_carchive_string()?;
                    let mut transform = identity_mat4();
                    for slot in &mut transform {
                        *slot = ar.read_f64()?;
                    }
                    transform[12] *= INCH_TO_M;
                    transform[13] *= INCH_TO_M;
                    transform[14] *= INCH_TO_M;
                    let layer = ar.read_carchive_string()?;
                    let mat = ar.read_carchive_string()?;
                    let hidden = ar.read_bool()?;
                    scene.entities.instances.push(CComponentInstance {
                        id,
                        name,
                        definition_id: def_id,
                        transform,
                        layer_id: (!layer.is_empty()).then_some(layer),
                        material_id: (!mat.is_empty()).then_some(mat),
                        is_group,
                        hidden,
                    });
                }
                "CSectionPlane" => {
                    let id = ar.read_carchive_string()?;
                    let name = ar.read_carchive_string()?;
                    let origin = [
                        ar.read_f64()? * INCH_TO_M,
                        ar.read_f64()? * INCH_TO_M,
                        ar.read_f64()? * INCH_TO_M,
                    ];
                    let normal = [ar.read_f64()?, ar.read_f64()?, ar.read_f64()?];
                    let active = ar.read_bool()?;
                    scene.section_planes.push(SectionPlane {
                        id,
                        name,
                        origin,
                        normal,
                        active,
                    });
                }
                other => {
                    warnings.push(format!("stopped at unknown CArchive class '{other}'"));
                    break;
                }
            },
        }
    }

    Ok(DecodedContainer {
        scene,
        entries,
        has_lossless_chunk: false,
        warnings,
    })
}

fn read_ref_or_inline_vertex(
    ar: &mut CArchiveReader<'_>,
    slot_to_vid: &mut HashMap<usize, u32>,
    verts: &mut Vec<CVertex>,
    next_vid: &mut u32,
) -> Result<u32> {
    match ar.read_object_tag()? {
        ObjectTag::BackRef { slot_index, .. } => slot_to_vid
            .get(&slot_index)
            .copied()
            .ok_or_else(|| SkpError::corrupt(format!("dangling vertex ref slot {slot_index}"))),
        ObjectTag::NewObject {
            slot_index,
            class_name,
            ..
        } if class_name == "CVertex" => {
            let x = ar.read_f64()? * INCH_TO_M;
            let y = ar.read_f64()? * INCH_TO_M;
            let z = ar.read_f64()? * INCH_TO_M;
            let vid = *next_vid;
            *next_vid += 1;
            slot_to_vid.insert(slot_index, vid);
            verts.push(CVertex {
                id: vid,
                pos: [x, y, z],
            });
            Ok(vid)
        }
        other => Err(SkpError::corrupt(format!(
            "expected CVertex tag, got {other:?}"
        ))),
    }
}

fn read_carchive_loop(
    ar: &mut CArchiveReader<'_>,
    slot_to_eid: &HashMap<usize, u32>,
) -> Result<CLoop> {
    let eu_count = ar.read_count()? as usize;
    let mut edge_uses = Vec::with_capacity(eu_count.min(4096));
    for _ in 0..eu_count {
        match ar.read_object_tag()? {
            ObjectTag::BackRef { slot_index, .. } => {
                let reversed = ar.read_bool()?;
                let edge_id = slot_to_eid.get(&slot_index).copied().ok_or_else(|| {
                    SkpError::corrupt(format!("dangling edge ref slot {slot_index}"))
                })?;
                edge_uses.push(CEdgeUse { edge_id, reversed });
            }
            ObjectTag::NewObject { class_name, .. } if class_name == "CEdgeUse" => {
                let edge_ref = ar.read_object_tag()?;
                let reversed = ar.read_bool()?;
                if let ObjectTag::BackRef { slot_index, .. } = edge_ref {
                    let edge_id = slot_to_eid.get(&slot_index).copied().ok_or_else(|| {
                        SkpError::corrupt(format!("dangling CEdgeUse edge slot {slot_index}"))
                    })?;
                    edge_uses.push(CEdgeUse { edge_id, reversed });
                }
            }
            ObjectTag::Null => {}
            other => {
                return Err(SkpError::corrupt(format!(
                    "unexpected tag in CLoop: {other:?}"
                )));
            }
        }
    }
    Ok(CLoop { edge_uses })
}

#[allow(clippy::too_many_arguments)]
fn read_carchive_def_entity(
    ar: &mut CArchiveReader<'_>,
    entities: &mut EntitySet,
    vmap: &mut HashMap<usize, u32>,
    emap: &mut HashMap<usize, u32>,
    next_vid: &mut u32,
    next_eid: &mut u32,
    next_fid: &mut u32,
    warnings: &mut Vec<String>,
) -> Result<()> {
    match ar.read_object_tag()? {
        ObjectTag::Null | ObjectTag::BackRef { .. } => Ok(()),
        ObjectTag::NewObject {
            slot_index,
            class_name,
            ..
        } => match class_name.as_str() {
            "CVertex" => {
                let pos = [
                    ar.read_f64()? * INCH_TO_M,
                    ar.read_f64()? * INCH_TO_M,
                    ar.read_f64()? * INCH_TO_M,
                ];
                let vid = *next_vid;
                *next_vid += 1;
                vmap.insert(slot_index, vid);
                entities.vertices.push(CVertex { id: vid, pos });
                Ok(())
            }
            "CEdge" => {
                let start = read_ref_or_inline_vertex(ar, vmap, &mut entities.vertices, next_vid)?;
                let end = read_ref_or_inline_vertex(ar, vmap, &mut entities.vertices, next_vid)?;
                let soft = ar.read_bool()?;
                let smooth = ar.read_bool()?;
                let hidden = ar.read_bool()?;
                let layer = ar.read_carchive_string()?;
                let eid = *next_eid;
                *next_eid += 1;
                emap.insert(slot_index, eid);
                entities.edges.push(CEdge {
                    id: eid,
                    start,
                    end,
                    soft,
                    smooth,
                    hidden,
                    layer_id: (!layer.is_empty()).then_some(layer),
                });
                Ok(())
            }
            "CFace" => {
                let plane = [
                    ar.read_f64()?,
                    ar.read_f64()?,
                    ar.read_f64()?,
                    ar.read_f64()? * INCH_TO_M,
                ];
                let loop_count = ar.read_count()? as usize;
                let mut loops = Vec::with_capacity(loop_count.min(64));
                for _ in 0..loop_count {
                    loops.push(read_carchive_loop(ar, emap)?);
                }
                let front_mat = ar.read_carchive_string()?;
                let back_mat = ar.read_carchive_string()?;
                let layer = ar.read_carchive_string()?;
                if let Some((outer_loop, inner_rest)) = loops.split_first() {
                    let fid = *next_fid;
                    *next_fid += 1;
                    entities.faces.push(CFace {
                        id: fid,
                        plane,
                        outer_loop: outer_loop.clone(),
                        inner_loops: inner_rest.to_vec(),
                        front_material_id: (!front_mat.is_empty()).then_some(front_mat),
                        back_material_id: (!back_mat.is_empty()).then_some(back_mat),
                        layer_id: (!layer.is_empty()).then_some(layer),
                        uv_front: None,
                        uv_back: None,
                    });
                }
                Ok(())
            }
            "CComponentInstance" | "CGroup" => {
                let is_group = class_name == "CGroup";
                let id = ar.read_carchive_string()?;
                let name = ar.read_carchive_string()?;
                let def_id = ar.read_carchive_string()?;
                let mut transform = identity_mat4();
                for slot in &mut transform {
                    *slot = ar.read_f64()?;
                }
                transform[12] *= INCH_TO_M;
                transform[13] *= INCH_TO_M;
                transform[14] *= INCH_TO_M;
                let layer = ar.read_carchive_string()?;
                let mat = ar.read_carchive_string()?;
                let hidden = ar.read_bool()?;
                entities.instances.push(CComponentInstance {
                    id,
                    name,
                    definition_id: def_id,
                    transform,
                    layer_id: (!layer.is_empty()).then_some(layer),
                    material_id: (!mat.is_empty()).then_some(mat),
                    is_group,
                    hidden,
                });
                Ok(())
            }
            other => {
                warnings.push(format!("skipped unknown nested CArchive class '{other}'"));
                Ok(())
            }
        },
    }
}
