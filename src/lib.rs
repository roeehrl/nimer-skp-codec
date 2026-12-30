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
