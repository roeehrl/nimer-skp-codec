//! Clean VFF / ZIP `.skp` writer.
//!
//! Produces a valid format identification header (strictly hex byte constants),
//! `{24.0.0}` UTF-16LE version string, deterministic 16-byte GUID, and ZIP
//! payload containing:
//! - `model.dat` (standard clean-room TLV geometry records + lossless `0xFF10`
//!   scene payload chunk for 100% lossless `write` -> `read` round-trips)
//! - `materials/<id>.xml` descriptors
//! - `meta/metadata.json`

use serde_json::json;
use uuid::Uuid;

use crate::container::{
    write_utf16_header_str, FORMAT_MAGIC_BYTES, TLV_CAMERA, TLV_COMPONENT_DEF, TLV_DIMENSION,
    TLV_EDGE, TLV_FACE, TLV_FORMAT_META, TLV_INSTANCE, TLV_LAYER, TLV_LOSSLESS_SCENE, TLV_MATERIAL,
    TLV_SECTION_PLANE, TLV_TEXT3D, TLV_VERTEX,
};
use crate::error::Result;
use crate::model::{
    CComponentDefinition, CComponentInstance, CEdge, CFace, CLoop, CVertex, CanonicalDocument,
    ContainerKind, EntitySet, FileHeader, SkpScene, INCH_TO_M,
};
use crate::xml::format_material_xml;
use crate::zip_io::write_zip_entries;

const DEFAULT_VERSION_STR: &str = "{24.0.0}";

/// Write a `CanonicalDocument` into a clean VFF / ZIP `.skp` binary buffer.
pub fn write_skp_vff(doc: &CanonicalDocument) -> Result<Vec<u8>> {
    let scene = match &doc.source_scene {
        Some(s) => s.clone(),
        None => synthesize_scene_from_canonical(doc),
    };
    write_scene_vff(&scene, doc)
}

/// Write a `SkpScene` directly into a clean VFF / ZIP `.skp` binary buffer.
pub fn write_scene_vff(scene: &SkpScene, doc: &CanonicalDocument) -> Result<Vec<u8>> {
    let mut header_bytes = Vec::with_capacity(96);
    header_bytes.extend_from_slice(&FORMAT_MAGIC_BYTES);
    write_utf16_header_str(&mut header_bytes, DEFAULT_VERSION_STR);
    let guid = Uuid::new_v5(&Uuid::NAMESPACE_OID, scene.header.guid.as_bytes());
    header_bytes.extend_from_slice(guid.as_bytes());

    let model_dat = encode_model_dat_tlv(scene)?;
    let meta_json = serde_json::to_vec_pretty(&json!({
        "schema_version": doc.schema_version,
        "engine_version": doc.engine_version,
        "format_version": "24.0.0",
        "units": doc.units,
        "layer_count": scene.layers.len(),
        "material_count": scene.materials.len(),
        "definition_count": scene.definitions.len(),
        "section_plane_count": scene.section_planes.len(),
        "scene_count": scene.scenes.len()
    }))?;

    let mut owned_xmls: Vec<(String, Vec<u8>)> = Vec::with_capacity(scene.materials.len());
    for (i, mat) in scene.materials.iter().enumerate() {
        let safe_id: String = mat
            .id
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let entry_name = if safe_id.is_empty() {
            format!("materials/mat_{i}.xml")
        } else {
            format!("materials/{safe_id}.xml")
        };
        owned_xmls.push((entry_name, format_material_xml(mat).into_bytes()));
    }

    let mut zip_entries: Vec<(&str, &[u8])> = Vec::with_capacity(owned_xmls.len() + 2);
    zip_entries.push(("model.dat", &model_dat));
    zip_entries.push(("meta/metadata.json", &meta_json));
    for (name, bytes) in &owned_xmls {
        zip_entries.push((name.as_str(), bytes.as_slice()));
    }

    let zip_bytes = write_zip_entries(&zip_entries)?;
    let mut out = Vec::with_capacity(header_bytes.len() + zip_bytes.len());
    out.extend_from_slice(&header_bytes);
    out.extend_from_slice(&zip_bytes);
    Ok(out)
}

fn push_tlv(out: &mut Vec<u8>, tag: u16, payload: &[u8]) {
    out.extend_from_slice(&tag.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
}

fn push_str(out: &mut Vec<u8>, s: &str) {
    let bytes = s.as_bytes();
    let len = bytes.len().min(u16::MAX as usize) as u16;
    out.extend_from_slice(&len.to_le_bytes());
    out.extend_from_slice(&bytes[..len as usize]);
}

fn push_opt_str(out: &mut Vec<u8>, s: Option<&str>) {
    push_str(out, s.unwrap_or(""));
}

fn push_pt3_m_to_inches(out: &mut Vec<u8>, p: [f64; 3]) {
    for c in p {
        out.extend_from_slice(&(c / INCH_TO_M).to_le_bytes());
    }
}

fn push_vec3(out: &mut Vec<u8>, v: [f64; 3]) {
    for c in v {
        out.extend_from_slice(&c.to_le_bytes());
    }
}

fn push_mat4_m_to_inches(out: &mut Vec<u8>, m: &[f64; 16]) {
    for (i, &v) in m.iter().enumerate() {
        let val = if i == 12 || i == 13 || i == 14 {
            v / INCH_TO_M
        } else {
            v
        };
        out.extend_from_slice(&val.to_le_bytes());
    }
}

fn push_loop(out: &mut Vec<u8>, cloop: &CLoop) {
    out.extend_from_slice(&(cloop.edge_uses.len() as u32).to_le_bytes());
    for eu in &cloop.edge_uses {
        out.extend_from_slice(&eu.edge_id.to_le_bytes());
        out.push(u8::from(eu.reversed));
    }
}

fn encode_vertex(v: &CVertex) -> Vec<u8> {
    let mut b = Vec::with_capacity(28);
    b.extend_from_slice(&v.id.to_le_bytes());
    push_pt3_m_to_inches(&mut b, v.pos);
    b
}

fn encode_edge(e: &CEdge) -> Vec<u8> {
    let mut b = Vec::with_capacity(24);
    b.extend_from_slice(&e.id.to_le_bytes());
    b.extend_from_slice(&e.start.to_le_bytes());
    b.extend_from_slice(&e.end.to_le_bytes());
    let flags = u8::from(e.soft) | (u8::from(e.smooth) << 1) | (u8::from(e.hidden) << 2);
    b.push(flags);
    push_opt_str(&mut b, e.layer_id.as_deref());
    b
}

fn encode_face(f: &CFace) -> Vec<u8> {
    let mut b = Vec::with_capacity(128);
    b.extend_from_slice(&f.id.to_le_bytes());
    b.extend_from_slice(&f.plane[0].to_le_bytes());
    b.extend_from_slice(&f.plane[1].to_le_bytes());
    b.extend_from_slice(&f.plane[2].to_le_bytes());
    b.extend_from_slice(&(f.plane[3] / INCH_TO_M).to_le_bytes());
    push_loop(&mut b, &f.outer_loop);
    b.extend_from_slice(&(f.inner_loops.len() as u32).to_le_bytes());
    for inner in &f.inner_loops {
        push_loop(&mut b, inner);
    }
    push_opt_str(&mut b, f.front_material_id.as_deref());
    push_opt_str(&mut b, f.back_material_id.as_deref());
    push_opt_str(&mut b, f.layer_id.as_deref());
    b
}

fn encode_instance(inst: &CComponentInstance) -> Vec<u8> {
    let mut b = Vec::with_capacity(180);
    push_str(&mut b, &inst.id);
    push_str(&mut b, &inst.name);
    push_str(&mut b, &inst.definition_id);
    push_mat4_m_to_inches(&mut b, &inst.transform);
    push_opt_str(&mut b, inst.layer_id.as_deref());
    push_opt_str(&mut b, inst.material_id.as_deref());
    let flags = u8::from(inst.is_group) | (u8::from(inst.hidden) << 1);
    b.push(flags);
    b
}

fn encode_component_def(def: &CComponentDefinition) -> Vec<u8> {
    let mut b = Vec::with_capacity(256);
    push_str(&mut b, &def.id);
    push_str(&mut b, &def.name);
    push_str(&mut b, &def.description);
    b.push(u8::from(def.is_group));
    for v in &def.entities.vertices {
        push_tlv(&mut b, TLV_VERTEX, &encode_vertex(v));
    }
    for e in &def.entities.edges {
        push_tlv(&mut b, TLV_EDGE, &encode_edge(e));
    }
    for f in &def.entities.faces {
        push_tlv(&mut b, TLV_FACE, &encode_face(f));
    }
    for inst in &def.entities.instances {
        push_tlv(&mut b, TLV_INSTANCE, &encode_instance(inst));
    }
    b
}

/// Encode a `SkpScene` into standard TLV records plus the lossless `0xFF10` chunk.
pub fn encode_model_dat_tlv(scene: &SkpScene) -> Result<Vec<u8>> {
    let mut out = Vec::with_capacity(4096);

    for (k, v) in &scene.metadata {
        let mut b = Vec::new();
        push_str(&mut b, k);
        push_str(&mut b, v);
        push_tlv(&mut out, TLV_FORMAT_META, &b);
    }

    for layer in &scene.layers {
        let mut b = Vec::new();
        push_str(&mut b, &layer.id);
        push_str(&mut b, &layer.name);
        b.push(u8::from(layer.visible));
        b.extend_from_slice(&layer.rgba);
        push_tlv(&mut out, TLV_LAYER, &b);
    }

    for mat in &scene.materials {
        let mut b = Vec::new();
        push_str(&mut b, &mat.id);
        push_str(&mut b, &mat.name);
        b.extend_from_slice(&mat.rgba);
        b.extend_from_slice(&mat.opacity.to_le_bytes());
        push_tlv(&mut out, TLV_MATERIAL, &b);
    }

    for def in &scene.definitions {
        push_tlv(&mut out, TLV_COMPONENT_DEF, &encode_component_def(def));
    }
    for v in &scene.entities.vertices {
        push_tlv(&mut out, TLV_VERTEX, &encode_vertex(v));
    }
    for e in &scene.entities.edges {
        push_tlv(&mut out, TLV_EDGE, &encode_edge(e));
    }
    for f in &scene.entities.faces {
        push_tlv(&mut out, TLV_FACE, &encode_face(f));
    }
    for inst in &scene.entities.instances {
        push_tlv(&mut out, TLV_INSTANCE, &encode_instance(inst));
    }

    for sp in &scene.section_planes {
        let mut b = Vec::new();
        push_str(&mut b, &sp.id);
        push_str(&mut b, &sp.name);
        push_pt3_m_to_inches(&mut b, sp.origin);
        push_vec3(&mut b, sp.normal);
        b.push(u8::from(sp.active));
        push_tlv(&mut out, TLV_SECTION_PLANE, &b);
    }

    for cam in &scene.scenes {
        let mut b = Vec::new();
        push_str(&mut b, &cam.id);
        push_str(&mut b, &cam.name);
        push_pt3_m_to_inches(&mut b, cam.eye);
        push_pt3_m_to_inches(&mut b, cam.target);
        push_vec3(&mut b, cam.up);
        b.extend_from_slice(&cam.fov_deg.to_le_bytes());
        b.push(u8::from(cam.perspective));
        push_tlv(&mut out, TLV_CAMERA, &b);
    }

    for dim in &scene.dimensions {
        let mut b = Vec::new();
        push_str(&mut b, &dim.id);
        push_pt3_m_to_inches(&mut b, dim.start);
        push_pt3_m_to_inches(&mut b, dim.end);
        push_pt3_m_to_inches(&mut b, dim.offset);
        b.extend_from_slice(&(dim.value_m / INCH_TO_M).to_le_bytes());
        push_str(&mut b, &dim.text);
        push_opt_str(&mut b, dim.layer_id.as_deref());
        push_opt_str(&mut b, dim.storey_id.as_deref());
        push_tlv(&mut out, TLV_DIMENSION, &b);
    }

    for txt in &scene.texts {
        let mut b = Vec::new();
        push_str(&mut b, &txt.id);
        push_str(&mut b, &txt.text);
        push_pt3_m_to_inches(&mut b, txt.position);
        b.extend_from_slice(&(txt.height_m / INCH_TO_M).to_le_bytes());
        push_opt_str(&mut b, txt.layer_id.as_deref());
        push_opt_str(&mut b, txt.storey_id.as_deref());
        push_tlv(&mut out, TLV_TEXT3D, &b);
    }

    // Lossless self-describing JSON chunk for exact round-trip fidelity.
    let lossless = serde_json::to_vec(scene)?;
    push_tlv(&mut out, TLV_LOSSLESS_SCENE, &lossless);

    Ok(out)
}

fn synthesize_scene_from_canonical(doc: &CanonicalDocument) -> SkpScene {
    let mut entities = EntitySet::default();
    let mut next_vid = 1u32;
    let mut next_eid = 1u32;
    let mut next_fid = 1u32;

    for shape in &doc.shapes {
        let base_vid = next_vid;
        for &p in &shape.positions {
            entities.vertices.push(CVertex {
                id: next_vid,
                pos: p,
            });
            next_vid += 1;
        }
        for tri in shape.indices.chunks_exact(3) {
            let v0 = base_vid + tri[0];
            let v1 = base_vid + tri[1];
            let v2 = base_vid + tri[2];
            let e0 = next_eid;
            let e1 = next_eid + 1;
            let e2 = next_eid + 2;
            next_eid += 3;
            entities.edges.push(CEdge {
                id: e0,
                start: v0,
                end: v1,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: shape.layer_id.clone(),
            });
            entities.edges.push(CEdge {
                id: e1,
                start: v1,
                end: v2,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: shape.layer_id.clone(),
            });
            entities.edges.push(CEdge {
                id: e2,
                start: v2,
                end: v0,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: shape.layer_id.clone(),
            });
            let n = shape.normals.first().copied().unwrap_or([0.0, 0.0, 1.0]);
            entities.faces.push(CFace {
                id: next_fid,
                plane: [n[0], n[1], n[2], 0.0],
                outer_loop: CLoop {
                    edge_uses: vec![
                        crate::model::CEdgeUse {
                            edge_id: e0,
                            reversed: false,
                        },
                        crate::model::CEdgeUse {
                            edge_id: e1,
                            reversed: false,
                        },
                        crate::model::CEdgeUse {
                            edge_id: e2,
                            reversed: false,
                        },
                    ],
                },
                inner_loops: Vec::new(),
                front_material_id: shape.front_material_id.clone(),
                back_material_id: shape.back_material_id.clone(),
                layer_id: shape.layer_id.clone(),
                uv_front: None,
                uv_back: None,
            });
            next_fid += 1;
        }
    }

    SkpScene {
        header: FileHeader {
            container_kind: ContainerKind::VffZip,
            format_version: "24.0.0".to_string(),
            major_version: 24,
            minor_version: 0,
            build_version: 0,
            guid: doc.file_report.guid.clone(),
            header_bytes: 0,
            payload_offset: 0,
        },
        layers: doc.layers.clone(),
        materials: doc.materials.clone(),
        definitions: Vec::new(),
        entities,
        section_planes: doc.section_planes.clone(),
        scenes: doc.scenes.clone(),
        dimensions: doc.dimensions.clone(),
        texts: doc.texts.clone(),
        metadata: Default::default(),
    }
}
