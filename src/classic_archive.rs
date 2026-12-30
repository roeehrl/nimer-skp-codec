//! Clean-room decoder for real-world `CVersionMap`-prefixed MFC `CArchive`
//! streams (format versions 3 through 20).
//!
//! Field layouts in this module are documented strictly from public MFC
//! Technical Note 2 serialization rules (`wNullTag 0x0000`, `wNewClassTag
//! 0xFFFF`, `wClassTag 0x8000 | idx`, `wBigObjectTag 0x7FFF`, `dwBigClassTag
//! 0x80000000`) and direct black-box hex offset observations on binary streams:
//! - Header tail after 16-byte GUID: optional empty UTF-16LE string (`FF FE FF 00`)
//!   + 4-byte LE timestamp before `CVersionMap` (`FF FF 00 00 0B 00 "CVersionMap"`).
//! - `CVertex`: 2-byte `CEntity` prefix + 3 × `f64` (inches → SI metres).
//! - `CEdge`: 12-byte `CDrawingElement` base + `start: CVertex*` + `end: CVertex*`
//!   + 2-byte curve pointer/tag.
//! - `CEdgeUse`: 2-byte header + `edge: CEdge*` + `u8 reversed` + `u16 loop_ref`.
//! - `CLoop`: 2-byte header + `u8 is_outer` + `u8 flag` + chained `CEdgeUse*`
//!   terminated by `0x0000`.
//! - `CFace`: optional `CAttributeContainer` + `CFaceTextureCoords` (214-byte body),
//!   12-byte `CDrawingElement` base (with material slot at offset +2), `4 × f64`
//!   plane (inches → SI metres), `u32 loop_count`, followed by `loop_count` × `CLoop*`.
//! - `CGroup`: 12-byte `CDrawingElement` base + `u16 def_slot` + 13 × `f64`
//!   affine transform (`[r00..r22, tx, ty, tz, w]`) + UTF-16LE name + 16-byte GUID.

use std::collections::{BTreeMap, HashMap};

use crate::error::Result;
use crate::model::{
    CComponentDefinition, CComponentInstance, CEdge, CEdgeUse, CFace, CLoop, CVertex,
    ContainerKind, EntitySet, FileHeader, Layer, Material, SkpScene, INCH_TO_M,
};

const W_NULL_TAG: u16 = 0x0000;
const W_BIG_OBJECT_TAG: u16 = 0x7FFF;
const W_CLASS_TAG: u16 = 0x8000;
const DW_BIG_CLASS_TAG: u32 = 0x8000_0000;

/// Exact body byte length of `CFaceTextureCoords` (schema 4) observed after its tag/name.
const FACE_TEX_COORDS_BODY_LEN: usize = 214;
/// Exact body byte length of `CArcCurve` (schema 3) observed after its tag/name.
const ARC_CURVE_BODY_LEN: usize = 119;
/// Exact body byte length of `CCurve` (schema 4) observed after its tag/name.
const CURVE_BODY_LEN: usize = 7;

/// Decoded output from a `CVersionMap`-prefixed classic `CArchive` stream.
pub struct VersionedArchiveResult {
    pub scene: SkpScene,
    pub entries: Vec<String>,
    pub warnings: Vec<String>,
}

/// Returns `true` when `stream` begins with a `wNewClassTag` for `CVersionMap`.
pub fn is_versioned_carchive(stream: &[u8]) -> bool {
    // FF FF <schema:u16> 0B 00 "CVersionMap"
    stream.len() >= 17
        && stream[0] == 0xFF
        && stream[1] == 0xFF
        && stream[4] == 0x0B
        && stream[5] == 0x00
        && &stream[6..17] == b"CVersionMap"
}

fn read_u8(data: &[u8], pos: usize) -> Option<u8> {
    data.get(pos).copied()
}

fn read_u16(data: &[u8], pos: usize) -> Option<u16> {
    let s = data.get(pos..pos + 2)?;
    Some(u16::from_le_bytes([s[0], s[1]]))
}

fn read_u32(data: &[u8], pos: usize) -> Option<u32> {
    let s = data.get(pos..pos + 4)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

fn read_f64(data: &[u8], pos: usize) -> Option<f64> {
    let s = data.get(pos..pos + 8)?;
    Some(f64::from_le_bytes([
        s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
    ]))
}

fn read_utf16_str(data: &[u8], pos: &mut usize) -> Option<String> {
    let hdr = data.get(*pos..*pos + 3)?;
    if hdr != [0xFF, 0xFE, 0xFF] {
        return None;
    }
    *pos += 3;
    let b0 = read_u8(data, *pos)? as usize;
    *pos += 1;
    let char_len = if b0 < 0xFF {
        b0
    } else {
        let w = read_u16(data, *pos)? as usize;
        *pos += 2;
        if w < 0xFFFF {
            w
        } else {
            let dw = read_u32(data, *pos)? as usize;
            *pos += 4;
            dw
        }
    };
    if char_len > 65_536 {
        return None;
    }
    let byte_len = char_len.checked_mul(2)?;
    let raw = data.get(*pos..*pos + byte_len)?;
    *pos += byte_len;
    let units: Vec<u16> = raw
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    Some(crate::normalize_hebrew_skp_text(&String::from_utf16_lossy(
        &units,
    )))
}

#[derive(Debug, Clone)]
struct ClassInfo {
    name: String,
    #[allow(dead_code)]
    schema: u16,
    pos: usize,
    after_header: usize,
}

/// Scan `wNewClassTag` declarations (`FF FF <schema:u16> <len:u16> C<Ident>`).
fn scan_new_class_headers(stream: &[u8]) -> Vec<ClassInfo> {
    let mut out = Vec::new();
    let mut i = 0usize;
    while i + 8 <= stream.len() {
        if stream[i] == 0xFF && stream[i + 1] == 0xFF {
            let schema = u16::from_le_bytes([stream[i + 2], stream[i + 3]]);
            let nlen = u16::from_le_bytes([stream[i + 4], stream[i + 5]]) as usize;
            if (2..=40).contains(&nlen) && i + 6 + nlen <= stream.len() {
                let name_bytes = &stream[i + 6..i + 6 + nlen];
                if name_bytes[0] == b'C'
                    && name_bytes
                        .iter()
                        .all(|b| b.is_ascii_alphanumeric() || *b == b'_')
                {
                    if let Ok(name) = std::str::from_utf8(name_bytes) {
                        out.push(ClassInfo {
                            name: name.to_string(),
                            schema,
                            pos: i,
                            after_header: i + 6 + nlen,
                        });
                        i += 6 + nlen;
                        continue;
                    }
                }
            }
        }
        i += 1;
    }
    out
}

/// Parse `CVersionMap` (`(UTF-16LE class_name, u32 schema)` pairs) at stream offset 0.
fn parse_version_map(
    stream: &[u8],
    warnings: &mut Vec<String>,
) -> (BTreeMap<String, String>, usize) {
    const MAX_VMAP_ENTRIES: usize = 4096;
    let mut meta = BTreeMap::new();
    if !is_versioned_carchive(stream) {
        return (meta, 0);
    }
    let mut pos = 17usize;
    let mut count = 0usize;
    while count < MAX_VMAP_ENTRIES {
        if stream.get(pos..pos + 3) != Some(&[0xFF, 0xFE, 0xFF]) {
            break;
        }
        let Some(name) = read_utf16_str(stream, &mut pos) else {
            break;
        };
        let Some(schema) = read_u32(stream, pos) else {
            break;
        };
        pos += 4;
        meta.insert(format!("class_schema:{name}"), schema.to_string());
        count += 1;
    }
    if count == MAX_VMAP_ENTRIES && stream.get(pos..pos + 3) == Some(&[0xFF, 0xFE, 0xFF]) {
        warnings.push(format!(
            "CVersionMap exceeded {MAX_VMAP_ENTRIES} entries; trailing entries skipped"
        ));
    }
    (meta, pos)
}

/// Check if a 3D point in inches looks finite and within realistic building bounds.
fn plausible_inch_coord(v: f64) -> bool {
    v.is_finite() && v.abs() < 1.0e7 && (v == 0.0 || v.abs() > 1.0e-18)
}

/// Check if a 4-double plane equation `[a, b, c, d]` has a unit normal.
fn is_unit_plane(p: [f64; 4]) -> bool {
    if !p.iter().all(|v| v.is_finite() && v.abs() < 1.0e7) {
        return false;
    }
    let nlen = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
    (0.995..=1.005).contains(&nlen)
}

/// Find the dominant `wClassTag` (`0x8000 | idx`) value for a class defined at
/// `decl_pos`, using a structural validator `pred(stream, offset)`.
fn detect_class_tag<F>(stream: &[u8], start: usize, end: usize, mut pred: F) -> Option<u16>
where
    F: FnMut(&[u8], usize) -> bool,
{
    let mut counts: HashMap<u16, usize> = HashMap::new();
    let mut i = start;
    while i + 4 <= end {
        let w = u16::from_le_bytes([stream[i], stream[i + 1]]);
        if (W_CLASS_TAG..0xC000).contains(&w) && pred(stream, i) {
            *counts.entry(w).or_insert(0) += 1;
            i += 2;
            continue;
        }
        i += 1;
    }
    counts.into_iter().max_by_key(|&(_, c)| c).map(|(k, _)| k)
}

fn find_first_class_tag_before<F>(stream: &[u8], start: usize, end: usize, pred: F) -> Option<u16>
where
    F: Fn(&[u8], usize) -> bool,
{
    let mut i = start;
    while i + 4 <= end {
        let w = u16::from_le_bytes([stream[i], stream[i + 1]]);
        if (W_CLASS_TAG..0x8100).contains(&w) && pred(stream, i) {
            return Some(w);
        }
        i += 1;
    }
    None
}

/// Decode a `CVersionMap`-prefixed classic `CArchive` stream into a `SkpScene`.
pub fn decode_versioned_carchive(
    mut header: FileHeader,
    stream: &[u8],
    mut entries: Vec<String>,
) -> Result<VersionedArchiveResult> {
    header.container_kind = ContainerKind::ClassicStream;
    let mut warnings = Vec::new();

    let (metadata, _after_vmap) = parse_version_map(stream, &mut warnings);
    let class_decls = scan_new_class_headers(stream);
    for c in &class_decls {
        entries.push(format!("class:{}@0x{:x}", c.name, c.pos));
    }

    let find_class =
        |name: &str| -> Option<&ClassInfo> { class_decls.iter().find(|c| c.name == name) };

    let geom_start = find_class("CLayer")
        .or_else(|| find_class("CEdge"))
        .or_else(|| find_class("CVertex"))
        .map(|c| c.pos)
        .unwrap_or(0);
    let geom_end = find_class("CSkFont")
        .or_else(|| find_class("CSkpStyle"))
        .or_else(|| find_class("CSchemaZipFile"))
        .map(|c| c.pos)
        .unwrap_or(stream.len());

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

    // ------------------------------------------------------------------------
    // 1. Parse CMaterial records (preserving exact IDs and RGBA / opacity)
    // ------------------------------------------------------------------------
    let mut mat_slot_to_id: HashMap<u16, String> = HashMap::new();
    let mut mat_class_tag: Option<u16> = None;
    if let Some(mc) = find_class("CMaterial") {
        let mat_end = geom_start.min(stream.len());
        // Detect CMaterial class tag (tag followed by 00 00 FF FE FF <len>).
        mat_class_tag = find_first_class_tag_before(stream, mc.after_header, mat_end, |s, off| {
            s.get(off + 2..off + 7) == Some(&[0x00, 0x00, 0xFF, 0xFE, 0xFF])
        });
        let first_mat_slot = mat_class_tag
            .map(|t| (t & !W_CLASS_TAG) + 1)
            .unwrap_or(0x11);

        // Parse first CMaterial at wNewClassTag declaration.
        if let Some(mat) = parse_cmaterial_at(stream, mc.after_header, 0) {
            mat_slot_to_id.insert(first_mat_slot, mat.id.clone());
            scene.materials.push(mat);
        }

        // Parse subsequent CMaterial objects reusing mat_class_tag.
        if let Some(tag) = mat_class_tag {
            let tbytes = tag.to_le_bytes();
            let mut i = mc.after_header;
            let mut idx = 1usize;
            while i + 8 <= mat_end {
                if stream[i] == tbytes[0]
                    && stream[i + 1] == tbytes[1]
                    && stream.get(i + 2..i + 7) == Some(&[0x00, 0x00, 0xFF, 0xFE, 0xFF])
                {
                    if let Some(mat) = parse_cmaterial_at(stream, i + 2, idx) {
                        let slot = first_mat_slot.saturating_add(idx as u16);
                        mat_slot_to_id.insert(slot, mat.id.clone());
                        scene.materials.push(mat);
                        idx += 1;
                    }
                    i += 7;
                    continue;
                }
                i += 1;
            }
        }
    }

    // ------------------------------------------------------------------------
    // 2. Parse CLayer records (including visibility and RGBA color)
    // ------------------------------------------------------------------------
    if let Some(lc) = find_class("CLayer") {
        if let Some(layer) = parse_clayer_at(stream, lc.after_header) {
            scene.layers.push(layer);
        }
        let layer_tag = find_first_class_tag_before(stream, lc.after_header, geom_end, |s, off| {
            s.get(off + 2..off + 7) == Some(&[0x00, 0x00, 0xFF, 0xFE, 0xFF])
        });
        if let Some(tag) = layer_tag {
            let tbytes = tag.to_le_bytes();
            let mut i = lc.after_header;
            while i + 8 <= geom_end {
                if stream[i] == tbytes[0]
                    && stream[i + 1] == tbytes[1]
                    && stream.get(i + 2..i + 7) == Some(&[0x00, 0x00, 0xFF, 0xFE, 0xFF])
                {
                    if let Some(layer) = parse_clayer_at(stream, i + 2) {
                        if !layer.name.is_empty()
                            && !scene.layers.iter().any(|l| l.name == layer.name)
                        {
                            scene.layers.push(layer);
                        }
                    }
                    i += 7;
                    continue;
                }
                i += 1;
            }
        }
    }

    // ------------------------------------------------------------------------
    // 3. Parse geometry stream with exact class-tag detection & 1-based slots
    // ------------------------------------------------------------------------
    let vertex_tag = find_class("CVertex").and_then(|_| {
        detect_class_tag(stream, geom_start, geom_end, |s, off| {
            if s.get(off + 2..off + 4) != Some(&[0x00, 0x00]) || off + 28 > s.len() {
                return false;
            }
            let (Some(x), Some(y), Some(z)) = (
                read_f64(s, off + 4),
                read_f64(s, off + 12),
                read_f64(s, off + 20),
            ) else {
                return false;
            };
            plausible_inch_coord(x) && plausible_inch_coord(y) && plausible_inch_coord(z)
        })
    });

    let face_tag = find_class("CFace").and_then(|fc| {
        detect_class_tag(stream, fc.pos, geom_end, |s, off| {
            let Some(next) = read_u16(s, off + 2) else {
                return false;
            };
            if next == W_NULL_TAG {
                if let (Some(a), Some(b), Some(c), Some(d)) = (
                    read_f64(s, off + 14),
                    read_f64(s, off + 22),
                    read_f64(s, off + 30),
                    read_f64(s, off + 38),
                ) {
                    if is_unit_plane([a, b, c, d]) {
                        if let Some(lc) = read_u32(s, off + 46) {
                            return (1..=1024).contains(&lc);
                        }
                    }
                }
                false
            } else {
                false
            }
        })
    });

    let loop_tag = face_tag.map(|ft| ft + 2).or_else(|| {
        find_class("CLoop").and_then(|lc| {
            detect_class_tag(stream, lc.pos, geom_end, |s, off| {
                s.get(off + 2..off + 4) == Some(&[0x00, 0x00])
                    && matches!(s.get(off + 4), Some(0 | 1))
                    && matches!(s.get(off + 5), Some(0 | 1))
                    && read_u16(s, off + 6).is_some_and(|nt| (W_CLASS_TAG..0xC000).contains(&nt))
            })
        })
    });

    let edge_use_tag = loop_tag.map(|lt| lt + 2);
    let edge_tag = vertex_tag.map(|vt| vt - 2);
    let attr_tag = face_tag.and_then(|ft| {
        let fb = ft.to_le_bytes();
        let mut counts: HashMap<u16, usize> = HashMap::new();
        let mut i = geom_start;
        while i + 8 <= geom_end {
            if stream[i] == fb[0] && stream[i + 1] == fb[1] {
                if let Some(next) = read_u16(stream, i + 2) {
                    if (W_CLASS_TAG..0xC000).contains(&next)
                        && stream.get(i + 4..i + 6) == Some(&[0x00, 0x00])
                    {
                        *counts.entry(next).or_insert(0) += 1;
                    }
                }
            }
            i += 1;
        }
        counts.into_iter().max_by_key(|&(_, c)| c).map(|(k, _)| k)
    });

    let arc_tag = find_class("CArcCurve").and_then(|ac| {
        detect_class_tag(stream, ac.pos, geom_end, |s, off| {
            s.get(off + 2..off + 4) == Some(&[0x00, 0x00])
                && matches!(s.get(off + 4), Some(0 | 1))
                && read_u32(s, off + 5).is_some_and(|n| (3..=256).contains(&n))
        })
    });
    let curve_tag = find_class("CCurve").and_then(|cc| {
        detect_class_tag(stream, cc.pos, geom_end, |s, off| {
            s.get(off + 2..off + 4) == Some(&[0x00, 0x00])
                && matches!(s.get(off + 4), Some(0 | 1))
                && read_u32(s, off + 5).is_some_and(|n| (1..=256).contains(&n))
        })
    });
    let tc_tag = find_class("CFaceTextureCoords").and_then(|tc| {
        let _ = tc;
        attr_tag.and_then(|at| {
            let ab = at.to_le_bytes();
            let mut counts: HashMap<u16, usize> = HashMap::new();
            let mut i = geom_start;
            while i + 8 <= geom_end {
                if stream[i] == ab[0]
                    && stream[i + 1] == ab[1]
                    && stream.get(i + 2..i + 4) == Some(&[0x00, 0x00])
                {
                    if let Some(nt) = read_u16(stream, i + 4) {
                        if (W_CLASS_TAG..0xC000).contains(&nt) {
                            *counts.entry(nt).or_insert(0) += 1;
                        }
                    }
                }
                i += 1;
            }
            counts.into_iter().max_by_key(|&(_, c)| c).map(|(k, _)| k)
        })
    });

    // Sequential 1-based slot table state synchronized from CEdge #1 onward.
    let mut slot_to_vid: HashMap<u32, u32> = HashMap::new();
    let mut slot_to_eid: HashMap<u32, u32> = HashMap::new();
    let mut def_slot_to_id: HashMap<u16, String> = HashMap::new();
    let mut next_vid = 1u32;
    let mut next_eid = 1u32;
    let mut next_fid = 1u32;

    if let (Some(e_tag), Some(v_tag), Some(f_tag), Some(l_tag), Some(eu_tag)) =
        (edge_tag, vertex_tag, face_tag, loop_tag, edge_use_tag)
    {
        let start_pos = find_class("CEdge").map(|c| c.pos).unwrap_or(geom_start);
        let first_def_hdr_pos = find_class("CComponentDefinition").map(|c| c.after_header);
        let first_def_slot = first_def_hdr_pos
            .and_then(|hdr| read_def_slot_from_header(stream, hdr, start_pos))
            .unwrap_or_else(|| (e_tag & !W_CLASS_TAG).saturating_sub(2));
        let mut next_slot: u32 = (e_tag & !W_CLASS_TAG) as u32;
        let tex_coords_class_pos = find_class("CFaceTextureCoords").map(|c| c.pos);

        // Locate all CComponentDefinition starts (wNewClassTag + wClassTag) and their headers.
        let def_tag = e_tag.saturating_sub(3);
        let mut section_starts: Vec<(usize, Option<u16>)> = vec![(start_pos, Some(first_def_slot))];

        let def_bytes = def_tag.to_le_bytes();
        let mut si = start_pos;
        while si + 40 <= geom_end {
            if stream[si] == def_bytes[0]
                && stream[si + 1] == def_bytes[1]
                && stream.get(si + 2..si + 6) == Some(&[0x00, 0x00, 0x00, 0x00])
                && stream.get(si + 7..si + 9) == Some(&[0x01, 0x01])
            {
                if let Some(body_off) = skip_def_header(stream, si + 2, geom_end, e_tag, f_tag) {
                    let hdr_def_slot = read_def_slot_from_header(stream, si + 2, body_off);
                    section_starts.push((body_off, hdr_def_slot));
                    si = body_off;
                    continue;
                }
            }
            si += 1;
        }

        let mut prev_end_slot = next_slot;
        let mut parsed_sections: Vec<(usize, u32, EntitySet)> = Vec::new();
        for (sec_i, &(sec_start, hdr_def_slot)) in section_starts.iter().enumerate() {
            let sec_end = section_starts
                .get(sec_i + 1)
                .map(|&(p, _)| p)
                .unwrap_or(geom_end);
            let mut def_slot = prev_end_slot;
            // Each subsequent CComponentDefinition section starts with:
            // CComponentDefinition (+1) + inline CLayer (+1) before its first entity.
            // If a CThumbnail wNewClassTag appeared in the preceding gap, account for it (+2).
            if sec_i > 0 {
                let prev_end_pos = section_starts[sec_i - 1].0;
                let gap = &stream[prev_end_pos..sec_start];
                let has_new_thumb = gap
                    .windows(16)
                    .any(|w| w[0] == 0xFF && w[1] == 0xFF && &w[6..16] == b"CThumbnail");
                if has_new_thumb {
                    prev_end_slot += 2;
                }
                def_slot = prev_end_slot;
                prev_end_slot += 2;
            }
            if let Some(hs) = hdr_def_slot {
                def_slot = hs as u32;
                if sec_i > 0 {
                    prev_end_slot = def_slot.saturating_add(2);
                }
            }
            let mut target_entities = EntitySet::default();
            let mut parser = ClassicGeomWalker {
                stream,
                end: sec_end,
                pos: sec_start,
                e_tag,
                v_tag,
                f_tag,
                l_tag,
                eu_tag,
                arc_tag,
                curve_tag,
                tc_tag,
                attr_tag,
                tex_coords_class_pos,
                next_slot: prev_end_slot,
                seen_edge_class: sec_i > 0,
                seen_vertex_class: sec_i > 0,
                seen_face_class: sec_i > 0,
                seen_loop_class: sec_i > 0,
                seen_edgeuse_class: sec_i > 0,
                seen_arc_class: sec_i > 0,
                seen_curve_class: sec_i > 0,
                seen_tc_class: sec_i > 0,
                slot_to_vid: &mut slot_to_vid,
                slot_to_eid: &mut slot_to_eid,
                mat_slot_to_id: &mat_slot_to_id,
                next_vid: &mut next_vid,
                next_eid: &mut next_eid,
                next_fid: &mut next_fid,
                entities: &mut target_entities,
                warnings: &mut warnings,
            };
            parser.walk();
            prev_end_slot = parser.next_slot;
            if hdr_def_slot.is_none() && sec_i > 0 {
                if let Some(min_edge_slot) =
                    find_min_edge_slot_in_section(stream, sec_start, sec_end, eu_tag, e_tag)
                {
                    if min_edge_slot > 2 {
                        def_slot = (min_edge_slot - 2) as u32;
                    }
                }
            }
            parsed_sections.push((sec_i, def_slot, target_entities));
        }
        // Build global lookup tables so any cross-section slot references remain resolvable
        // when each section's entities are stored inside its own CComponentDefinition.
        let mut global_verts: HashMap<u32, CVertex> = HashMap::new();
        let mut global_edges: HashMap<u32, CEdge> = HashMap::new();
        for (_, _, ents) in &parsed_sections {
            for v in &ents.vertices {
                global_verts.insert(v.id, v.clone());
            }
            for e in &ents.edges {
                global_edges.insert(e.id, e.clone());
            }
        }
        // Record each section inside its matching CComponentDefinition keyed by actual def_slot.
        for (sec_i, def_slot, mut ents) in parsed_sections {
            if let Ok(slot_u16) = u16::try_from(def_slot) {
                let def_id = format!("def-{}", sec_i + 1);
                ensure_referenced_topology(&mut ents, &global_verts, &global_edges);
                def_slot_to_id.insert(slot_u16, def_id.clone());
                scene.definitions.push(CComponentDefinition {
                    id: def_id,
                    name: format!("Definition {}", sec_i + 1),
                    description: String::new(),
                    is_group: false,
                    entities: ents,
                });
            } else {
                scene.entities.vertices.extend(ents.vertices);
                scene.entities.edges.extend(ents.edges);
                scene.entities.faces.extend(ents.faces);
            }
        }
        next_slot = prev_end_slot;
        let _ = next_slot;
    } else {
        warnings.push("could not locate all geometry class tags in classic CArchive".to_string());
    }

    // Fallback: if slot-synchronized walk missed any faces (e.g. due to an inline curve
    // record shifting slot counters), collect remaining valid vertices/edges/faces directly
    // from their verified class tags so no geometry is silently dropped.
    let total_def_faces: usize = scene
        .definitions
        .iter()
        .map(|d| d.entities.faces.len())
        .sum();
    if scene.entities.faces.is_empty() && total_def_faces == 0 {
        if let (Some(v_tag), Some(f_tag), Some(l_tag), Some(eu_tag)) =
            (vertex_tag, face_tag, loop_tag, edge_use_tag)
        {
            collect_faces_fallback(
                stream,
                geom_start,
                geom_end,
                v_tag,
                edge_tag.unwrap_or(v_tag.saturating_sub(2)),
                f_tag,
                l_tag,
                eu_tag,
                &mat_slot_to_id,
                &mut scene.entities,
                &mut next_vid,
                &mut next_eid,
                &mut next_fid,
                &mut warnings,
            );
        }
    }

    // ------------------------------------------------------------------------
    // 4. Parse CGroup instances & resolve def_slot / mat_slot references
    // ------------------------------------------------------------------------
    let mut raw_instances: Vec<(CComponentInstance, u16)> = Vec::new();
    if let Some(gc) = find_class("CGroup") {
        let mut g_idx = 0usize;
        // First CGroup at wNewClassTag
        if let Some(pair) = parse_cgroup_body(stream, gc.after_header, g_idx, &mat_slot_to_id) {
            raw_instances.push(pair);
            g_idx += 1;
        }
        // Subsequent CGroup instances reusing wClassTag (detect tag right after first GUID)
        let mut tag_candidates: HashMap<u16, usize> = HashMap::new();
        let mut i = gc.after_header;
        while i + 122 <= geom_end {
            let w = u16::from_le_bytes([stream[i], stream[i + 1]]);
            if (W_CLASS_TAG..0xC000).contains(&w) && stream.get(i + 2..i + 4) == Some(&[0x00, 0x00])
            {
                if let (Some(m0), Some(m12)) = (read_f64(stream, i + 16), read_f64(stream, i + 112))
                {
                    if m0.is_finite()
                        && (0.01..=100.0).contains(&m0.abs())
                        && m12.is_finite()
                        && (0.1..=10.0).contains(&m12)
                    {
                        *tag_candidates.entry(w).or_insert(0) += 1;
                    }
                }
            }
            i += 1;
        }
        if let Some((g_tag, _)) = tag_candidates.into_iter().max_by_key(|&(_, c)| c) {
            let gb = g_tag.to_le_bytes();
            let mut j = gc.after_header;
            while j + 122 <= geom_end {
                if stream[j] == gb[0]
                    && stream[j + 1] == gb[1]
                    && stream.get(j + 2..j + 4) == Some(&[0x00, 0x00])
                {
                    if let Some(pair) = parse_cgroup_body(stream, j + 2, g_idx, &mat_slot_to_id) {
                        raw_instances.push(pair);
                        g_idx += 1;
                        j += 120;
                        continue;
                    }
                }
                j += 1;
            }
        }
    }

    // Fallback metadata definitions when no geometry sections were parsed.
    if scene.definitions.is_empty() {
        for (idx, _dc) in class_decls
            .iter()
            .filter(|c| c.name == "CComponentDefinition")
            .enumerate()
        {
            scene.definitions.push(CComponentDefinition {
                id: format!("def-{}", idx + 1),
                name: format!("Definition {}", idx + 1),
                description: String::new(),
                is_group: false,
                entities: EntitySet::default(),
            });
        }
    }

    // Resolve each CGroup's `def_slot` to the matching `CComponentDefinition.id`.
    let def_ids: std::collections::HashSet<String> =
        scene.definitions.iter().map(|d| d.id.clone()).collect();
    for (mut inst, def_slot) in raw_instances {
        if let Some(def_id) = def_slot_to_id.get(&def_slot) {
            inst.definition_id = def_id.clone();
            if def_ids.contains(inst.definition_id.as_str()) {
                scene.entities.instances.push(inst);
            }
        } else {
            warnings.push(format!(
                "CGroup '{}' references unresolved definition slot {def_slot}",
                inst.id
            ));
        }
    }

    // Ensure no populated definition is orphaned (e.g., if CGroup instances were absent).
    let referenced_defs: std::collections::HashSet<String> = scene
        .entities
        .instances
        .iter()
        .map(|i| i.definition_id.clone())
        .collect();
    for def in &scene.definitions {
        if !referenced_defs.contains(def.id.as_str()) && !def.entities.faces.is_empty() {
            scene
                .entities
                .vertices
                .extend(def.entities.vertices.clone());
            scene.entities.edges.extend(def.entities.edges.clone());
            scene.entities.faces.extend(def.entities.faces.clone());
        }
    }

    // Extract first CCamera if present.
    if let Some(cc) = find_class("CCamera") {
        let p = cc.after_header;
        if let (
            Some(ex),
            Some(ey),
            Some(ez),
            Some(tx),
            Some(ty),
            Some(tz),
            Some(ux),
            Some(uy),
            Some(uz),
        ) = (
            read_f64(stream, p),
            read_f64(stream, p + 8),
            read_f64(stream, p + 16),
            read_f64(stream, p + 24),
            read_f64(stream, p + 32),
            read_f64(stream, p + 40),
            read_f64(stream, p + 48),
            read_f64(stream, p + 56),
            read_f64(stream, p + 64),
        ) {
            if [ex, ey, ez, tx, ty, tz, ux, uy, uz]
                .iter()
                .all(|v| v.is_finite() && v.abs() < 1e7)
            {
                scene.scenes.push(crate::model::CameraScene {
                    id: "cam-1".to_string(),
                    name: "Camera 1".to_string(),
                    eye: [ex * INCH_TO_M, ey * INCH_TO_M, ez * INCH_TO_M],
                    target: [tx * INCH_TO_M, ty * INCH_TO_M, tz * INCH_TO_M],
                    up: [ux, uy, uz],
                    fov_deg: 35.0,
                    perspective: true,
                });
            }
        }
    }

    let _ = mat_class_tag;
    Ok(VersionedArchiveResult {
        scene,
        entries,
        warnings,
    })
}

/// Advance past a `CComponentDefinition` header (26-byte prefix + optional inline
/// `CLayer` + metadata) to reach its first `CEdge` or `CFace` record.
fn skip_def_header(
    stream: &[u8],
    start: usize,
    end: usize,
    e_tag: u16,
    f_tag: u16,
) -> Option<usize> {
    let eb = e_tag.to_le_bytes();
    let fb = f_tag.to_le_bytes();
    let mut i = start;
    let limit = end.min(start.saturating_add(4096));
    while i + 12 <= limit {
        if (stream[i] == eb[0]
            && stream[i + 1] == eb[1]
            && stream[i + 2] == 0
            && stream[i + 3] == 0)
            || (stream[i] == fb[0]
                && stream[i + 1] == fb[1]
                && (stream[i + 2] == 0 || stream[i + 2] == 0x05))
        {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// Extract the `CComponentDefinition` object slot from its inline `CLayer` trailer.
/// Observed black-box layout after the trailing empty UTF-16LE string (`FF FE FF 00`):
/// 25 bytes followed by a `u16` equal to `def_slot + 1` (the inline `CLayer` slot).
fn read_def_slot_from_header(stream: &[u8], start: usize, end: usize) -> Option<u16> {
    let limit = end.min(stream.len());
    let slice = stream.get(start..limit)?;
    let empty_off = slice
        .windows(4)
        .rposition(|w| w == [0xFF, 0xFE, 0xFF, 0x00])?;
    let slot_plus_1 = read_u16(stream, start + empty_off + 25)?;
    (slot_plus_1 > 1 && slot_plus_1 < W_BIG_OBJECT_TAG).then(|| slot_plus_1 - 1)
}

/// Fallback for a `CComponentDefinition` whose header stores `0` for its slot field:
/// when the section starts with `CEdge`, its first edge sits at `def_slot + 2` (after
/// the definition itself and its inline `CLayer`). The smallest `CEdgeUse` edge back-ref
/// within the section identifies that first edge slot when it belongs to this section.
fn find_min_edge_slot_in_section(
    stream: &[u8],
    sec_start: usize,
    sec_end: usize,
    eu_tag: u16,
    e_tag: u16,
) -> Option<u16> {
    if read_u16(stream, sec_start) != Some(e_tag) {
        return None;
    }
    let eub = eu_tag.to_le_bytes();
    let mut min_edge: Option<u16> = None;
    let mut i = sec_start;
    while i + 9 <= sec_end {
        if stream[i] == eub[0]
            && stream[i + 1] == eub[1]
            && stream[i + 2] == 0
            && stream[i + 3] == 0
        {
            let edge_ref = u16::from_le_bytes([stream[i + 4], stream[i + 5]]);
            let rev = stream[i + 6];
            let loop_ref = u16::from_le_bytes([stream[i + 7], stream[i + 8]]);
            if (rev == 0 || rev == 1)
                && edge_ref > 2
                && edge_ref < W_BIG_OBJECT_TAG
                && loop_ref > edge_ref
                && loop_ref < W_BIG_OBJECT_TAG
            {
                min_edge = Some(min_edge.map_or(edge_ref, |m| m.min(edge_ref)));
            }
        }
        i += 1;
    }
    min_edge
}

/// Ensure every vertex and edge referenced by faces in `ents` is present locally
/// so moving a section into `CComponentDefinition::entities` never drops faces.
fn ensure_referenced_topology(
    ents: &mut EntitySet,
    global_verts: &HashMap<u32, CVertex>,
    global_edges: &HashMap<u32, CEdge>,
) {
    let mut have_edges: std::collections::HashSet<u32> = ents.edges.iter().map(|e| e.id).collect();
    let mut have_verts: std::collections::HashSet<u32> =
        ents.vertices.iter().map(|v| v.id).collect();
    let mut needed_edges = Vec::new();
    for f in &ents.faces {
        for eu in f
            .outer_loop
            .edge_uses
            .iter()
            .chain(f.inner_loops.iter().flat_map(|l| l.edge_uses.iter()))
        {
            if have_edges.insert(eu.edge_id) {
                needed_edges.push(eu.edge_id);
            }
        }
    }
    for eid in needed_edges {
        if let Some(edge) = global_edges.get(&eid) {
            ents.edges.push(edge.clone());
        }
    }
    let mut needed_verts = Vec::new();
    for e in &ents.edges {
        if have_verts.insert(e.start) {
            needed_verts.push(e.start);
        }
        if have_verts.insert(e.end) {
            needed_verts.push(e.end);
        }
    }
    for vid in needed_verts {
        if let Some(v) = global_verts.get(&vid) {
            ents.vertices.push(v.clone());
        }
    }
}

/// Parse a `CLayer` record body (name, visibility flag, and RGBA color).
/// Observed black-box layout: `attrs:u16`, `name:UTF-16LE`, 3 flag bytes,
/// optional `material_name:UTF-16LE`, `flag:u8`, `visible:u8`, `rgba:[u8; 4]`.
fn parse_clayer_at(stream: &[u8], body_start: usize) -> Option<Layer> {
    let mut p = body_start + 2; // skip attrs u16
    let name = read_utf16_str(stream, &mut p)?;
    if name.is_empty() {
        return None;
    }
    let mut visible = true;
    let mut rgba = [128u8, 128, 128, 255];
    if p + 3 <= stream.len() {
        p += 3;
        if stream.get(p..p + 3) == Some(&[0xFF, 0xFE, 0xFF]) {
            let _mat_name = read_utf16_str(stream, &mut p);
        }
        if p + 6 <= stream.len() {
            let _flag = stream[p];
            visible = stream[p + 1] != 0;
            rgba = [stream[p + 2], stream[p + 3], stream[p + 4], stream[p + 5]];
        }
    }
    Some(Layer {
        id: name.clone(),
        name,
        visible,
        rgba,
    })
}

fn parse_cmaterial_at(stream: &[u8], body_start: usize, idx: usize) -> Option<Material> {
    let mut p = body_start;
    // attrs u16 (usually 0x0000)
    let _attrs = read_u16(stream, p)?;
    p += 2;
    let name = read_utf16_str(stream, &mut p)?;
    if name.is_empty() {
        return None;
    }
    let has_tex = read_u8(stream, p)?;
    p += 1;
    let rgba = if has_tex == 1 {
        // Skip optional u16 + CDib tag + mode + JPEG/PNG blob
        p += 2;
        let cdib_tag = read_u16(stream, p)?;
        if (W_CLASS_TAG..0xC000).contains(&cdib_tag) {
            p += 2;
            let _mode = read_u32(stream, p)?;
            p += 4;
            let img_len = read_u32(stream, p)? as usize;
            p += 4;
            if p + img_len > stream.len() {
                return None;
            }
            p += img_len;
            p += 4; // u32
            p += 16; // scale_w, scale_h
            let _tex_name = read_utf16_str(stream, &mut p);
        }
        let r = read_u8(stream, p).unwrap_or(204);
        let g = read_u8(stream, p + 1).unwrap_or(204);
        let b = read_u8(stream, p + 2).unwrap_or(204);
        let a = read_u8(stream, p + 3).unwrap_or(255);
        [r, g, b, a]
    } else {
        p += 1; // flag byte
        let r = read_u8(stream, p).unwrap_or(204);
        let g = read_u8(stream, p + 1).unwrap_or(204);
        let b = read_u8(stream, p + 2).unwrap_or(204);
        let a = read_u8(stream, p + 3).unwrap_or(255);
        [r, g, b, a]
    };
    let opacity = (rgba[3] as f64 / 255.0).clamp(0.05, 1.0);
    Some(Material {
        id: format!("mat-{}", idx + 1),
        name,
        rgba,
        opacity,
    })
}

fn parse_cgroup_body(
    stream: &[u8],
    body_start: usize,
    idx: usize,
    mat_slot_to_id: &HashMap<u16, String>,
) -> Option<(CComponentInstance, u16)> {
    let mut p = body_start;
    // 12-byte CDrawingElement base (attrs u16, mat/layer u16, hidden u8, casts u8, receives u8, 5 bytes)
    let _attrs = read_u16(stream, p)?;
    let mat_slot = read_u16(stream, p + 2)?;
    let hidden = read_u8(stream, p + 4)? != 0;
    p += 12;
    let def_slot = read_u16(stream, p)?;
    p += 2;
    // 13-double affine transform: [r00,r01,r02, r10,r11,r12, r20,r21,r22, tx,ty,tz, w]
    let mut d = [0.0f64; 13];
    for slot in &mut d {
        *slot = read_f64(stream, p)?;
        if !slot.is_finite() {
            return None;
        }
        p += 8;
    }
    let w = if d[12].abs() > 1e-9 { d[12] } else { 1.0 };
    if !(0.01..=100.0).contains(&w.abs()) {
        return None;
    }
    let inv_w = if (w - 1.0).abs() > 1e-12 {
        1.0 / w
    } else {
        1.0
    };
    // Normalize homogeneous d[0..12] by 1/w and convert row-major 3x3 + translation into column-major Mat4 (metres).
    let transform = [
        d[0] * inv_w,
        d[3] * inv_w,
        d[6] * inv_w,
        0.0,
        d[1] * inv_w,
        d[4] * inv_w,
        d[7] * inv_w,
        0.0,
        d[2] * inv_w,
        d[5] * inv_w,
        d[8] * inv_w,
        0.0,
        d[9] * inv_w * INCH_TO_M,
        d[10] * inv_w * INCH_TO_M,
        d[11] * inv_w * INCH_TO_M,
        1.0,
    ];
    let name = read_utf16_str(stream, &mut p).unwrap_or_default();
    let material_id = (mat_slot != 0)
        .then(|| mat_slot_to_id.get(&mat_slot).cloned())
        .flatten();
    Some((
        CComponentInstance {
            id: format!("grp-{}", idx + 1),
            name: if name.is_empty() {
                format!("Group {}", idx + 1)
            } else {
                name
            },
            definition_id: format!("def-slot-{def_slot}"),
            transform,
            layer_id: None,
            material_id,
            is_group: true,
            hidden,
        },
        def_slot,
    ))
}

struct ClassicGeomWalker<'a> {
    stream: &'a [u8],
    end: usize,
    pos: usize,
    e_tag: u16,
    v_tag: u16,
    f_tag: u16,
    l_tag: u16,
    eu_tag: u16,
    arc_tag: Option<u16>,
    curve_tag: Option<u16>,
    tc_tag: Option<u16>,
    attr_tag: Option<u16>,
    tex_coords_class_pos: Option<usize>,
    next_slot: u32,
    seen_edge_class: bool,
    seen_vertex_class: bool,
    seen_face_class: bool,
    seen_loop_class: bool,
    seen_edgeuse_class: bool,
    seen_arc_class: bool,
    seen_curve_class: bool,
    seen_tc_class: bool,
    slot_to_vid: &'a mut HashMap<u32, u32>,
    slot_to_eid: &'a mut HashMap<u32, u32>,
    mat_slot_to_id: &'a HashMap<u16, String>,
    next_vid: &'a mut u32,
    next_eid: &'a mut u32,
    next_fid: &'a mut u32,
    entities: &'a mut EntitySet,
    warnings: &'a mut Vec<String>,
}

impl<'a> ClassicGeomWalker<'a> {
    fn walk(&mut self) {
        let mut stall_guard = 0usize;
        let max_iters = self
            .end
            .saturating_sub(self.pos)
            .saturating_add(16)
            .max(5_000_000);
        while self.pos + 2 <= self.end && stall_guard < max_iters {
            stall_guard += 1;
            let before = self.pos;
            if self.try_read_edge_or_face().is_none() {
                // Advance cleanly to next recognizable CEdge or CFace tag.
                if !self.resync_to_next_geometry() {
                    break;
                }
            }
            if self.pos <= before {
                self.pos = before + 1;
            }
        }
        if self.pos + 2 <= self.end && stall_guard >= max_iters {
            self.warnings.push(format!(
                "classic geometry walk stopped at {max_iters} iterations (pos 0x{:x} < end 0x{:x})",
                self.pos, self.end
            ));
        }
    }

    fn resync_to_next_geometry(&mut self) -> bool {
        let mut i = self.pos + 1;
        while i + 4 <= self.end {
            if self.is_new_class(i, b"CEdge")
                || self.is_new_class(i, b"CFace")
                || self.is_edge_tag(i)
                || self.is_face_tag_plausible(i)
            {
                self.pos = i;
                return true;
            }
            i += 1;
        }
        false
    }

    fn is_new_class(&self, off: usize, target: &[u8]) -> bool {
        let n = target.len();
        off + 6 + n <= self.end
            && self.stream[off] == 0xFF
            && self.stream[off + 1] == 0xFF
            && u16::from_le_bytes([self.stream[off + 4], self.stream[off + 5]]) as usize == n
            && &self.stream[off + 6..off + 6 + n] == target
    }

    fn is_edge_tag(&self, off: usize) -> bool {
        self.seen_edge_class
            && read_u16(self.stream, off) == Some(self.e_tag)
            && self.stream.get(off + 2..off + 4) == Some(&[0x00, 0x00])
            && matches!(self.stream.get(off + 6), Some(0 | 1))
            && matches!(self.stream.get(off + 7), Some(0 | 1))
            && matches!(self.stream.get(off + 8), Some(0 | 1))
    }

    fn is_face_tag_plausible(&self, off: usize) -> bool {
        if !self.seen_face_class || read_u16(self.stream, off) != Some(self.f_tag) {
            return false;
        }
        let Some(next) = read_u16(self.stream, off + 2) else {
            return false;
        };
        if next == W_NULL_TAG {
            if let (Some(a), Some(b), Some(c), Some(d)) = (
                read_f64(self.stream, off + 14),
                read_f64(self.stream, off + 22),
                read_f64(self.stream, off + 30),
                read_f64(self.stream, off + 38),
            ) {
                return is_unit_plane([a, b, c, d]);
            }
            false
        } else {
            self.attr_tag == Some(next)
        }
    }

    fn try_read_edge_or_face(&mut self) -> Option<()> {
        let p = self.pos;
        if self.is_new_class(p, b"CEdge") {
            let slot = self.alloc_new_class_and_obj(&mut self.seen_edge_class.clone());
            self.seen_edge_class = true;
            self.pos = p + 6 + 5;
            self.read_edge_body(slot)?;
            return Some(());
        }
        if read_u16(self.stream, p) == Some(self.e_tag) && self.is_edge_tag(p) {
            let slot = self.next_slot;
            self.next_slot += 1;
            self.pos = p + 2;
            self.read_edge_body(slot)?;
            return Some(());
        }
        if self.is_new_class(p, b"CFace") {
            let slot = self.alloc_new_class_and_obj(&mut self.seen_face_class.clone());
            self.seen_face_class = true;
            self.pos = p + 6 + 5;
            self.read_face_body(slot)?;
            return Some(());
        }
        if read_u16(self.stream, p) == Some(self.f_tag) && self.is_face_tag_plausible(p) {
            let slot = self.next_slot;
            self.next_slot += 1;
            self.pos = p + 2;
            self.read_face_body(slot)?;
            return Some(());
        }
        None
    }

    fn alloc_new_class_and_obj(&mut self, _flag: &mut bool) -> u32 {
        self.next_slot += 1; // class slot
        let obj_slot = self.next_slot;
        self.next_slot += 1; // object slot
        obj_slot
    }

    fn read_vertex_ref_or_inline(&mut self) -> Option<u32> {
        let p = self.pos;
        if self.is_new_class(p, b"CVertex") {
            self.seen_vertex_class = true;
            self.next_slot += 1;
            let obj_slot = self.next_slot;
            self.next_slot += 1;
            self.pos = p + 6 + 7 + 2; // skip u16 CEntity
            let pos = self.read_vertex_xyz()?;
            let vid = *self.next_vid;
            *self.next_vid += 1;
            self.slot_to_vid.insert(obj_slot, vid);
            self.entities.vertices.push(CVertex { id: vid, pos });
            return Some(vid);
        }
        let w = read_u16(self.stream, p)?;
        if w == self.v_tag {
            let obj_slot = self.next_slot;
            self.next_slot += 1;
            self.pos = p + 4; // tag + u16
            let pos = self.read_vertex_xyz()?;
            let vid = *self.next_vid;
            *self.next_vid += 1;
            self.slot_to_vid.insert(obj_slot, vid);
            self.entities.vertices.push(CVertex { id: vid, pos });
            return Some(vid);
        }
        if w == W_NULL_TAG {
            self.pos = p + 2;
            return None;
        }
        if w == W_BIG_OBJECT_TAG {
            let dw = read_u32(self.stream, p + 2)?;
            if dw & DW_BIG_CLASS_TAG != 0 {
                return None;
            }
            self.pos = p + 6;
            return self.slot_to_vid.get(&dw).copied();
        }
        if w < W_BIG_OBJECT_TAG {
            self.pos = p + 2;
            return self.slot_to_vid.get(&(w as u32)).copied();
        }
        None
    }

    fn read_vertex_xyz(&mut self) -> Option<[f64; 3]> {
        let x = read_f64(self.stream, self.pos)?;
        let y = read_f64(self.stream, self.pos + 8)?;
        let z = read_f64(self.stream, self.pos + 16)?;
        if !(plausible_inch_coord(x) && plausible_inch_coord(y) && plausible_inch_coord(z)) {
            return None;
        }
        self.pos += 24;
        Some([x * INCH_TO_M, y * INCH_TO_M, z * INCH_TO_M])
    }

    fn read_edge_body(&mut self, edge_slot: u32) -> Option<u32> {
        // 12-byte CDrawingElement base
        if self.pos + 12 > self.end {
            return None;
        }
        let soft = self.stream[self.pos + 9] != 0;
        let smooth = self.stream[self.pos + 10] != 0;
        let hidden = self.stream[self.pos + 4] != 0;
        self.pos += 12;

        let start = self.read_vertex_ref_or_inline()?;
        let end = self.read_vertex_ref_or_inline()?;
        // Consume curve pointer/object (`0x0000`, back-ref, `CArcCurve`, or `CCurve`).
        let cp = self.pos;
        if self.is_new_class(cp, b"CArcCurve") {
            self.seen_arc_class = true;
            self.next_slot += 2;
            self.pos = cp + 6 + 9 + ARC_CURVE_BODY_LEN;
        } else if self.is_new_class(cp, b"CCurve") {
            self.seen_curve_class = true;
            self.next_slot += 2;
            self.pos = cp + 6 + 6 + CURVE_BODY_LEN;
        } else {
            let ctag = read_u16(self.stream, cp)?;
            if ctag == W_NULL_TAG || ctag < W_BIG_OBJECT_TAG {
                self.pos = cp + 2;
            } else if ctag == W_BIG_OBJECT_TAG {
                self.pos = cp + 6;
            } else if self.arc_tag == Some(ctag) {
                self.next_slot += 1;
                self.pos = cp + 2 + ARC_CURVE_BODY_LEN;
            } else if self.curve_tag == Some(ctag) {
                self.next_slot += 1;
                self.pos = cp + 2 + CURVE_BODY_LEN;
            } else {
                return None;
            }
        }

        let eid = *self.next_eid;
        *self.next_eid += 1;
        self.slot_to_eid.insert(edge_slot, eid);
        self.entities.edges.push(CEdge {
            id: eid,
            start,
            end,
            soft,
            smooth,
            hidden,
            layer_id: None,
        });
        Some(eid)
    }

    fn read_face_body(&mut self, _face_slot: u32) -> Option<()> {
        let first_u16 = read_u16(self.stream, self.pos)?;
        if first_u16 == W_NULL_TAG {
            // 12-byte CDrawingElement base starts at self.pos
        } else if self.attr_tag == Some(first_u16) {
            self.next_slot += 1; // CAttributeContainer slot
            self.pos += 2;
            let _ac_count = read_u16(self.stream, self.pos)?;
            self.pos += 2;
            // Skip CFaceTextureCoords payload (214 bytes)
            if self.is_new_class(self.pos, b"CFaceTextureCoords") {
                self.seen_tc_class = true;
                self.next_slot += 2;
                self.pos += 6 + 18 + FACE_TEX_COORDS_BODY_LEN;
            } else if let Some(tct) = read_u16(self.stream, self.pos) {
                if self.tc_tag == Some(tct) || (tct & W_CLASS_TAG != 0) {
                    self.next_slot += 1;
                    self.pos += 2 + FACE_TEX_COORDS_BODY_LEN;
                }
            }
            let _ = self.tex_coords_class_pos;
            let _ = self.seen_tc_class;
        } else {
            return None;
        }

        if self.pos + 12 + 32 + 4 > self.end {
            return None;
        }
        let mat_slot = read_u16(self.stream, self.pos + 2)?;
        let front_material_id = self.mat_slot_to_id.get(&mat_slot).cloned();
        self.pos += 12;

        let plane_in = [
            read_f64(self.stream, self.pos)?,
            read_f64(self.stream, self.pos + 8)?,
            read_f64(self.stream, self.pos + 16)?,
            read_f64(self.stream, self.pos + 24)?,
        ];
        if !is_unit_plane(plane_in) {
            return None;
        }
        self.pos += 32;
        let plane = [
            plane_in[0],
            plane_in[1],
            plane_in[2],
            plane_in[3] * INCH_TO_M,
        ];

        let loop_count = read_u32(self.stream, self.pos)? as usize;
        const MAX_FACE_LOOPS: usize = 1024;
        if loop_count == 0 {
            return None;
        }
        if loop_count > MAX_FACE_LOOPS {
            self.warnings.push(format!(
                "CFace at 0x{:x} reported {loop_count} loops (cap {MAX_FACE_LOOPS}); skipping",
                self.pos
            ));
            return None;
        }
        self.pos += 4;

        // Parse face body; keep face even if an edge back-ref drifted during a curve skip.
        let mut loops = Vec::with_capacity(loop_count);
        for _ in 0..loop_count {
            if let Some(cloop) = self.read_loop() {
                loops.push(cloop);
            } else {
                break;
            }
        }

        let mut first_face_mat_fallback: Option<String> = None;
        if let Some((outer_loop, inner_rest)) = loops.split_first() {
            // In textured v15 faces, the front material slot follows the null CEdgeUse terminator.
            if front_material_id.is_none() {
                if let Some(mref) = read_u16(self.stream, self.pos) {
                    first_face_mat_fallback = self.mat_slot_to_id.get(&mref).cloned();
                }
            }
            let fid = *self.next_fid;
            *self.next_fid += 1;
            self.entities.faces.push(CFace {
                id: fid,
                plane,
                outer_loop: outer_loop.clone(),
                inner_loops: inner_rest.to_vec(),
                front_material_id: front_material_id.or(first_face_mat_fallback),
                back_material_id: None,
                layer_id: None,
                uv_front: None,
                uv_back: None,
            });
        }
        Some(())
    }

    fn read_loop(&mut self) -> Option<CLoop> {
        let p = self.pos;
        if self.is_new_class(p, b"CLoop") {
            self.seen_loop_class = true;
            self.next_slot += 2;
            self.pos = p + 6 + 5;
        } else if read_u16(self.stream, p) == Some(self.l_tag) {
            self.next_slot += 1;
            self.pos = p + 2;
        } else {
            return None;
        }
        if self.pos + 4 > self.end {
            return None;
        }
        self.pos += 4; // u16 + is_outer + flag

        let mut edge_uses = Vec::new();
        let mut loop_slot = self.next_slot - 1;
        const MAX_EDGE_USES: usize = 16_384;
        let mut eu_count = 0usize;
        while eu_count < MAX_EDGE_USES {
            eu_count += 1;
            let ep = self.pos;
            if ep + 2 > self.end {
                break;
            }
            if self.is_new_class(ep, b"CEdgeUse") {
                self.seen_edgeuse_class = true;
                self.next_slot += 2;
                self.pos = ep + 6 + 8;
            } else if read_u16(self.stream, ep) == Some(self.eu_tag) {
                self.next_slot += 1;
                self.pos = ep + 2;
            } else if read_u16(self.stream, ep) == Some(W_NULL_TAG) {
                self.pos = ep + 2;
                break;
            } else {
                break;
            }
            // CEdgeUse body: u16 + CEdge* + u8 reversed + u16 loop_ref
            self.pos += 2;
            let pre_slot = self.next_slot;
            let edge_id_opt = self.read_edge_ref_or_inline();
            let Some(edge_id) = edge_id_opt else {
                break;
            };
            let reversed = read_u8(self.stream, self.pos)? != 0;
            self.pos += 1;
            let loop_ref = read_u16(self.stream, self.pos)? as u32;
            self.pos += 2;
            // Ground-truth slot sync from explicit CLoop back-reference on CEdgeUse.
            if loop_ref > 0 && loop_ref < W_BIG_OBJECT_TAG as u32 && loop_ref != loop_slot {
                let delta = loop_ref as i64 - loop_slot as i64;
                if delta.abs() <= 4096 {
                    // Re-key vertices and edges assigned inside this CEdgeUse.
                    let max_slot = self.next_slot;
                    let v_rekey: Vec<(u32, u32)> = self
                        .slot_to_vid
                        .iter()
                        .filter(|(&k, _)| k >= pre_slot && k < max_slot)
                        .map(|(&k, &v)| (k, v))
                        .collect();
                    for (old_k, v) in v_rekey {
                        self.slot_to_vid.remove(&old_k);
                        self.slot_to_vid
                            .insert((old_k as i64 + delta).max(1) as u32, v);
                    }
                    let e_rekey: Vec<(u32, u32)> = self
                        .slot_to_eid
                        .iter()
                        .filter(|(&k, _)| k >= pre_slot && k < max_slot)
                        .map(|(&k, &v)| (k, v))
                        .collect();
                    for (old_k, v) in e_rekey {
                        self.slot_to_eid.remove(&old_k);
                        self.slot_to_eid
                            .insert((old_k as i64 + delta).max(1) as u32, v);
                    }
                    self.next_slot = (self.next_slot as i64 + delta).max(1) as u32;
                    loop_slot = loop_ref;
                }
            }
            edge_uses.push(CEdgeUse { edge_id, reversed });
        }
        if eu_count >= MAX_EDGE_USES {
            self.warnings.push(format!(
                "CLoop at 0x{:x} reached {MAX_EDGE_USES} edge-use cap; remaining edges truncated",
                self.pos
            ));
        }
        Some(CLoop { edge_uses })
    }

    fn read_edge_ref_or_inline(&mut self) -> Option<u32> {
        let p = self.pos;
        if self.is_new_class(p, b"CEdge") {
            self.seen_edge_class = true;
            self.next_slot += 1;
            let slot = self.next_slot;
            self.next_slot += 1;
            self.pos = p + 6 + 5;
            return self.read_edge_body(slot);
        }
        let w = read_u16(self.stream, p)?;
        if w == self.e_tag {
            let slot = self.next_slot;
            self.next_slot += 1;
            self.pos = p + 2;
            return self.read_edge_body(slot);
        }
        if w == W_BIG_OBJECT_TAG {
            let dw = read_u32(self.stream, p + 2)?;
            if dw & DW_BIG_CLASS_TAG != 0 {
                return None;
            }
            self.pos = p + 6;
            return self.slot_to_eid.get(&dw).copied();
        }
        if w > 0 && w < W_BIG_OBJECT_TAG {
            self.pos = p + 2;
            return self.slot_to_eid.get(&(w as u32)).copied();
        }
        None
    }
}

/// Structural fallback collector for `CFace` records whose loops contain
/// inline `CEdge`/`CVertex` definitions (used only when sequential slot walk
/// yields zero faces due to unexpected intermediate class schemas).
#[allow(clippy::too_many_arguments)]
fn collect_faces_fallback(
    stream: &[u8],
    start: usize,
    end: usize,
    v_tag: u16,
    e_tag: u16,
    f_tag: u16,
    l_tag: u16,
    eu_tag: u16,
    mat_slot_to_id: &HashMap<u16, String>,
    entities: &mut EntitySet,
    next_vid: &mut u32,
    next_eid: &mut u32,
    next_fid: &mut u32,
    warnings: &mut Vec<String>,
) {
    const MAX_FALLBACK_LOOPS: u32 = 1024;
    let mut i = start;
    while i + 54 <= end {
        let w = u16::from_le_bytes([stream[i], stream[i + 1]]);
        if w != f_tag {
            i += 1;
            continue;
        }
        let next = u16::from_le_bytes([stream[i + 2], stream[i + 3]]);
        let plane_off = if next == W_NULL_TAG {
            Some(i + 14)
        } else {
            // Check 234 (reused CFaceTextureCoords) and 256 (new CFaceTextureCoords).
            [i + 234, i + 256].into_iter().find(|&cand| {
                cand + 38 <= end
                    && read_f64(stream, cand)
                        .zip(read_f64(stream, cand + 8))
                        .zip(read_f64(stream, cand + 16))
                        .zip(read_f64(stream, cand + 24))
                        .is_some_and(|(((a, b), c), d)| is_unit_plane([a, b, c, d]))
                    && read_u32(stream, cand + 32)
                        .is_some_and(|lc| (1..=MAX_FALLBACK_LOOPS).contains(&lc))
                    && read_u16(stream, cand + 36) == Some(l_tag)
            })
        };
        let Some(po) = plane_off else {
            i += 1;
            continue;
        };
        let (Some(a), Some(b), Some(c), Some(d), Some(lc)) = (
            read_f64(stream, po),
            read_f64(stream, po + 8),
            read_f64(stream, po + 16),
            read_f64(stream, po + 24),
            read_u32(stream, po + 32),
        ) else {
            i += 1;
            continue;
        };
        if !is_unit_plane([a, b, c, d]) || lc == 0 {
            i += 1;
            continue;
        }
        if lc > MAX_FALLBACK_LOOPS {
            warnings.push(format!(
                "fallback CFace at 0x{po:x} reported {lc} loops (cap {MAX_FALLBACK_LOOPS}); skipping"
            ));
            i += 1;
            continue;
        }
        let mat_slot = read_u16(stream, po - 10).unwrap_or(0);
        let front_material_id = mat_slot_to_id.get(&mat_slot).cloned();
        let mut cursor = po + 36;
        let mut loops = Vec::with_capacity(lc as usize);
        for _ in 0..lc {
            if read_u16(stream, cursor) != Some(l_tag) {
                break;
            }
            cursor += 6;
            let mut euses = Vec::new();
            while cursor + 2 <= end {
                let tw = read_u16(stream, cursor).unwrap_or(0);
                if tw != eu_tag {
                    break;
                }
                cursor += 4;
                if read_u16(stream, cursor) == Some(e_tag) && cursor + 14 <= end {
                    cursor += 14;
                    let mut v_ids = Vec::new();
                    for _ in 0..2 {
                        if read_u16(stream, cursor) == Some(v_tag) && cursor + 28 <= end {
                            let vx = read_f64(stream, cursor + 4).unwrap_or(0.0);
                            let vy = read_f64(stream, cursor + 12).unwrap_or(0.0);
                            let vz = read_f64(stream, cursor + 20).unwrap_or(0.0);
                            let vid = *next_vid;
                            *next_vid += 1;
                            entities.vertices.push(CVertex {
                                id: vid,
                                pos: [vx * INCH_TO_M, vy * INCH_TO_M, vz * INCH_TO_M],
                            });
                            v_ids.push(vid);
                            cursor += 28;
                        } else {
                            cursor += 2;
                        }
                    }
                    if v_ids.len() == 2 {
                        let eid = *next_eid;
                        *next_eid += 1;
                        entities.edges.push(CEdge {
                            id: eid,
                            start: v_ids[0],
                            end: v_ids[1],
                            soft: false,
                            smooth: false,
                            hidden: false,
                            layer_id: None,
                        });
                        euses.push(CEdgeUse {
                            edge_id: eid,
                            reversed: false,
                        });
                    }
                    cursor += 2; // curve
                } else {
                    cursor += 2;
                }
                cursor += 3; // reversed + loop_ref
            }
            loops.push(CLoop { edge_uses: euses });
        }
        if let Some((outer, inners)) = loops.split_first() {
            let fid = *next_fid;
            *next_fid += 1;
            entities.faces.push(CFace {
                id: fid,
                plane: [a, b, c, d * INCH_TO_M],
                outer_loop: outer.clone(),
                inner_loops: inners.to_vec(),
                front_material_id,
                back_material_id: None,
                layer_id: None,
                uv_front: None,
                uv_back: None,
            });
        }
        i = po + 36;
    }
}
