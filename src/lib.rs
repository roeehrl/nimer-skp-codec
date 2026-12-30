//! Clean-room `.skp` binary container reader, B-Rep tessellator, 2D floor-plan
//! section-cut extractor, GLB / IFC4 / SVG exporter, and minimal VFF writer.

pub mod architectural;
pub mod carchive;
pub mod cfb;
pub mod classic_archive;
pub mod container;
pub mod error;
pub mod export;
pub mod geometry;
pub mod model;
pub mod writer;
pub mod xml;
pub mod zip_io;

#[cfg(feature = "wasm")]
pub mod wasm;

use architectural::extract_canonical_document;
use container::decode_container;
use error::Result;
use model::{CanonicalDocument, InspectReport};

/// Strip invisible BiDi directional formatting marks and normalize Hebrew double-apostrophe
/// acronyms (`ממ''ד` -> `ממ"ד`, `קנ''מ` -> `קנ"מ`, `מ''ר` -> `מ"ר`).
pub fn normalize_hebrew_skp_text(input: &str) -> String {
    let cleaned: String = input
        .chars()
        .filter(|&c| {
            !matches!(
                c,
                '\u{200E}'
                    | '\u{200F}'
                    | '\u{202A}'..='\u{202E}'
                    | '\u{2066}'..='\u{2069}'
                    | '\u{FEFF}'
            )
        })
        .collect();
    if !cleaned.contains("''") {
        return cleaned;
    }
    let chars: Vec<char> = cleaned.chars().collect();
    let mut out = String::with_capacity(cleaned.len());
    let mut i = 0;
    while i < chars.len() {
        if i + 1 < chars.len() && chars[i] == '\'' && chars[i + 1] == '\'' {
            let prev_heb = i > 0 && ('\u{05D0}'..='\u{05EA}').contains(&chars[i - 1]);
            let next_heb = i + 2 < chars.len() && ('\u{05D0}'..='\u{05EA}').contains(&chars[i + 2]);
            if prev_heb || next_heb {
                out.push('"');
                i += 2;
                continue;
            }
        }
        out.push(chars[i]);
        i += 1;
    }
    out
}

/// Decode 8-bit text bytes in `.skp` archives:
/// UTF-8 -> DOS-862 (`0x80..=0x9A`, `0x9E` -> `±`) -> Windows-1255 (`0xE0..=0xFA`, `0xD7`/`0xD8`),
/// with BiDi stripping and Hebrew `''` -> `"` normalization.
pub fn decode_skp_8bit_text(bytes: &[u8]) -> String {
    if let Ok(s) = std::str::from_utf8(bytes) {
        return normalize_hebrew_skp_text(s);
    }
    let dos_cnt = bytes
        .iter()
        .filter(|&&b| (0x80..=0x9A).contains(&b) || b == 0x9E)
        .count();
    let cp1255_cnt = bytes
        .iter()
        .filter(|&&b| (0xE0..=0xFA).contains(&b))
        .count();
    let decoded: String = if dos_cnt > cp1255_cnt && dos_cnt > 0 {
        bytes
            .iter()
            .map(|&b| match b {
                0x00..=0x7F => b as char,
                0x80..=0x9A => char::from_u32(0x05D0 + (b - 0x80) as u32).unwrap_or('?'),
                0x9E | 0xF1 => '\u{00B1}',
                0xF8 => '\u{00B0}',
                0xFD => '\u{00B2}',
                _ => '\u{FFFD}',
            })
            .collect()
    } else {
        bytes
            .iter()
            .map(|&b| match b {
                0x00..=0x7F => b as char,
                0x96 => '\u{2013}',
                0x97 => '\u{2014}',
                0xA4 => '\u{20AA}',
                0xAA => '\u{00D7}',
                0xBA => '\u{00F7}',
                0xA0..=0xBF => b as char,
                0xC0..=0xD6 => char::from_u32(0x05B0 + (b - 0xC0) as u32).unwrap_or(' '),
                0xD7 => '\u{05F3}',
                0xD8 => '\u{05F4}',
                0xE0..=0xFA => char::from_u32(0x05D0 + (b - 0xE0) as u32).unwrap_or('?'),
                _ => b as char,
            })
            .collect()
    };
    normalize_hebrew_skp_text(&decoded)
}

/// Inspect header, container layout, entry counts, and topology stats without
/// performing full architectural section-cut extraction.
pub fn inspect_skp(data: &[u8]) -> Result<InspectReport> {
    let decoded = decode_container(data)?;
    let s = &decoded.scene;
    let face_count = s.entities.faces.len()
        + s.definitions
            .iter()
            .map(|d| d.entities.faces.len())
            .sum::<usize>();
    let inner_hole_loop_count = s
        .entities
        .faces
        .iter()
        .map(|f| f.inner_loops.len())
        .sum::<usize>()
        + s.definitions
            .iter()
            .flat_map(|d| d.entities.faces.iter())
            .map(|f| f.inner_loops.len())
            .sum::<usize>();
    let instance_count = s.entities.instances.len()
        + s.definitions
            .iter()
            .map(|d| d.entities.instances.len())
            .sum::<usize>();

    Ok(InspectReport {
        container_kind: s.header.container_kind,
        format_version: s.header.format_version.clone(),
        major_version: s.header.major_version,
        minor_version: s.header.minor_version,
        build_version: s.header.build_version,
        guid: s.header.guid.clone(),
        payload_offset: s.header.payload_offset,
        entry_count: decoded.entries.len(),
        entries: decoded.entries,
        layer_count: s.layers.len(),
        material_count: s.materials.len(),
        definition_count: s.definitions.len(),
        face_count,
        instance_count,
        inner_hole_loop_count,
        section_plane_count: s.section_planes.len(),
        scene_count: s.scenes.len(),
        has_lossless_chunk: decoded.has_lossless_chunk,
        warnings: decoded.warnings,
    })
}

/// Read a `.skp` binary buffer into a full `CanonicalDocument`.
pub fn read_skp(data: &[u8]) -> Result<CanonicalDocument> {
    let decoded = decode_container(data)?;
    Ok(extract_canonical_document(decoded))
}

#[cfg(test)]
mod hebrew_tests {
    use super::*;

    #[test]
    fn decodes_hebrew_cp1255_dos862_and_normalizes_quotes() {
        // Windows-1255 for "חדר רטוב"
        let cp1255_wet = [0xE7u8, 0xE3, 0xF8, 0x20, 0xF8, 0xE8, 0xE5, 0xE1];
        assert_eq!(decode_skp_8bit_text(&cp1255_wet), "חדר רטוב");

        // DOS-862 for "ממד ±0.00"
        let dos_mamad = [0x8Eu8, 0x8E, 0x83, 0x20, 0x9E, b'0', b'.', b'0', b'0'];
        assert_eq!(decode_skp_8bit_text(&dos_mamad), "ממד ±0.00");

        // Quote & BiDi normalization
        assert_eq!(normalize_hebrew_skp_text("\u{200F}ממ''ד\u{200E}"), "ממ\"ד");
    }
}
