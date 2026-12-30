//! Exporters for `CanonicalDocument`:
//! - `export_glb`: binary glTF 2.0 (Z-up metres -> Y-up metres) with PBR
//!   material colors/opacity, vertex normals, and node metadata.
//! - `export_ifc4`: clean IFC4 STEP (`ISO-10303-21`) with `IfcProject`,
//!   `IfcBuildingStorey`, `IfcWall`, `IfcOpeningElement`, `IfcDoor`,
//!   `IfcWindow`, `IfcSlab`, `IfcRoof`, and `IfcSpace`.
//! - `export_svg`: crisp 2D architectural floor-plan SVG for a single storey
//!   or all storeys side-by-side (RTL-friendly Hebrew text labels).

use std::collections::HashMap;
use std::fmt::Write as _;

use serde_json::{json, Value};
use uuid::Uuid;

use crate::error::{Result, SkpError};
use crate::model::{CanonicalDocument, Material, Storey};
use crate::xml::escape_xml;

const GLB_MAGIC: u32 = 0x4654_6C67; // "glTF"
const GLB_VERSION: u32 = 2;
const CHUNK_JSON: u32 = 0x4E4F_534A; // "JSON"
const CHUNK_BIN: u32 = 0x004E_4942; // "BIN\0"

// ============================================================================
// GLB (binary glTF 2.0) exporter
// ============================================================================

/// Export a `CanonicalDocument` as binary glTF 2.0 (`.glb`).
/// Converts architectural Z-up coordinates `(x, y, z)` to glTF Y-up `(x, z, -y)`.
pub fn export_glb(doc: &CanonicalDocument) -> Result<Vec<u8>> {
    let mat_lookup: HashMap<&str, &Material> =
        doc.materials.iter().map(|m| (m.id.as_str(), m)).collect();

    let mut gltf_materials: Vec<Value> = Vec::new();
    let mut mat_index_map: HashMap<String, usize> = HashMap::new();

    // Always reserve a neutral default material at index 0.
    gltf_materials.push(json!({
        "name": "default",
        "doubleSided": true,
        "pbrMetallicRoughness": {
            "baseColorFactor": [0.82, 0.82, 0.80, 1.0],
            "metallicFactor": 0.05,
            "roughnessFactor": 0.80
        }
    }));
    mat_index_map.insert(String::new(), 0);

    for m in &doc.materials {
        let idx = gltf_materials.len();
        let alpha = (m.opacity.clamp(0.0, 1.0) * (m.rgba[3] as f64 / 255.0)).clamp(0.0, 1.0);
        let mut mat_obj = json!({
            "name": m.name,
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [
                    m.rgba[0] as f64 / 255.0,
                    m.rgba[1] as f64 / 255.0,
                    m.rgba[2] as f64 / 255.0,
                    alpha
                ],
                "metallicFactor": 0.05,
                "roughnessFactor": 0.72
            }
        });
        if alpha < 0.99 {
            mat_obj["alphaMode"] = json!("BLEND");
        }
        gltf_materials.push(mat_obj);
        mat_index_map.insert(m.id.clone(), idx);
    }

    let mut bin_buf: Vec<u8> = Vec::new();
    let mut buffer_views: Vec<Value> = Vec::new();
    let mut accessors: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut root_children: Vec<usize> = Vec::new();

    let pad4 = |buf: &mut Vec<u8>| {
        while buf.len() % 4 != 0 {
            buf.push(0);
        }
    };

    for shape in &doc.shapes {
        if shape.positions.is_empty() || shape.indices.is_empty() {
            continue;
        }
        let mat_key = shape.front_material_id.as_deref().unwrap_or("");
        let mat_idx = mat_index_map.get(mat_key).copied().unwrap_or_else(|| {
            if let Some(m) = mat_lookup.get(mat_key) {
                let idx = gltf_materials.len();
                gltf_materials.push(json!({
                    "name": m.name,
                    "doubleSided": true,
                    "pbrMetallicRoughness": {
                        "baseColorFactor": [
                            m.rgba[0] as f64 / 255.0,
                            m.rgba[1] as f64 / 255.0,
                            m.rgba[2] as f64 / 255.0,
                            m.opacity.clamp(0.0, 1.0)
                        ],
                        "metallicFactor": 0.05,
                        "roughnessFactor": 0.75
                    }
                }));
                idx
            } else {
                0
            }
        });

        // Write POSITION buffer (Z-up -> Y-up: (x, z, -y))
        pad4(&mut bin_buf);
        let pos_offset = bin_buf.len();
        let mut min_p = [f32::INFINITY; 3];
        let mut max_p = [f32::NEG_INFINITY; 3];
        for p in &shape.positions {
            let v = [p[0] as f32, p[2] as f32, -p[1] as f32];
            for k in 0..3 {
                min_p[k] = min_p[k].min(v[k]);
                max_p[k] = max_p[k].max(v[k]);
                bin_buf.extend_from_slice(&v[k].to_le_bytes());
            }
        }
        let pos_len = bin_buf.len() - pos_offset;
        let pos_bv = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": pos_offset,
            "byteLength": pos_len,
            "target": 34962 // ARRAY_BUFFER
        }));
        let pos_acc = accessors.len();
        accessors.push(json!({
            "bufferView": pos_bv,
            "componentType": 5126, // FLOAT
            "count": shape.positions.len(),
            "type": "VEC3",
            "min": [min_p[0], min_p[1], min_p[2]],
            "max": [max_p[0], max_p[1], max_p[2]]
        }));

        // Write NORMAL buffer (Z-up -> Y-up: (nx, nz, -ny))
        pad4(&mut bin_buf);
        let nrm_offset = bin_buf.len();
        for (i, _) in shape.positions.iter().enumerate() {
            let n = shape.normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
            let v = [n[0] as f32, n[2] as f32, -n[1] as f32];
            for c in v {
                bin_buf.extend_from_slice(&c.to_le_bytes());
            }
        }
        let nrm_len = bin_buf.len() - nrm_offset;
        let nrm_bv = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": nrm_offset,
            "byteLength": nrm_len,
            "target": 34962
        }));
        let nrm_acc = accessors.len();
        accessors.push(json!({
            "bufferView": nrm_bv,
            "componentType": 5126,
            "count": shape.positions.len(),
            "type": "VEC3"
        }));

        // Write INDICES buffer (u32)
        pad4(&mut bin_buf);
        let idx_offset = bin_buf.len();
        for &idx in &shape.indices {
            bin_buf.extend_from_slice(&idx.to_le_bytes());
        }
        let idx_len = bin_buf.len() - idx_offset;
        let idx_bv = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": idx_offset,
            "byteLength": idx_len,
            "target": 34963 // ELEMENT_ARRAY_BUFFER
        }));
        let idx_acc = accessors.len();
        accessors.push(json!({
            "bufferView": idx_bv,
            "componentType": 5125, // UNSIGNED_INT
            "count": shape.indices.len(),
            "type": "SCALAR"
        }));

        let mesh_idx = meshes.len();
        meshes.push(json!({
            "name": shape.name,
            "primitives": [{
                "attributes": {
                    "POSITION": pos_acc,
                    "NORMAL": nrm_acc
                },
                "indices": idx_acc,
                "material": mat_idx
            }]
        }));

        let node_idx = nodes.len();
        nodes.push(json!({
            "name": shape.name,
            "mesh": mesh_idx,
            "extras": {
                "id": shape.id,
                "storey_id": shape.storey_id,
                "layer_id": shape.layer_id,
                "mirrored": shape.mirrored
            }
        }));
        root_children.push(node_idx);
    }

    pad4(&mut bin_buf);
    let root_node = if root_children.is_empty() {
        json!({ "name": "model_root" })
    } else {
        json!({ "name": "model_root", "children": root_children })
    };
    let root_idx = nodes.len();
    nodes.push(root_node);

    let mut gltf = json!({
        "asset": {
            "version": "2.0",
            "generator": format!("nimer-skp-codec {}", doc.engine_version)
        },
        "scene": 0,
        "scenes": [{ "name": "main", "nodes": [root_idx] }],
        "nodes": nodes,
        "materials": gltf_materials
    });
    if !meshes.is_empty() {
        gltf["meshes"] = Value::Array(meshes);
        gltf["accessors"] = Value::Array(accessors);
        gltf["bufferViews"] = Value::Array(buffer_views);
        gltf["buffers"] = json!([{ "byteLength": bin_buf.len() }]);
    }

    let mut json_bytes = serde_json::to_vec(&gltf)?;
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let total_len = 12
        + 8
        + json_bytes.len()
        + if bin_buf.is_empty() {
            0
        } else {
            8 + bin_buf.len()
        };
    let mut out = Vec::with_capacity(total_len);
    out.extend_from_slice(&GLB_MAGIC.to_le_bytes());
    out.extend_from_slice(&GLB_VERSION.to_le_bytes());
    out.extend_from_slice(&(total_len as u32).to_le_bytes());

    out.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_JSON.to_le_bytes());
    out.extend_from_slice(&json_bytes);

    if !bin_buf.is_empty() {
        out.extend_from_slice(&(bin_buf.len() as u32).to_le_bytes());
        out.extend_from_slice(&CHUNK_BIN.to_le_bytes());
        out.extend_from_slice(&bin_buf);
    }

    Ok(out)
}

// ============================================================================
// IFC4 STEP exporter
// ============================================================================

const IFC_GLOBAL_ID_CHARS: &[u8; 64] =
    b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";

fn ifc_guid(seed: &str) -> String {
    let ns = Uuid::NAMESPACE_OID;
    let uuid = Uuid::new_v5(&ns, seed.as_bytes());
    let b = uuid.as_bytes();
    let mut out = String::with_capacity(22);
    // Base64-like IFC 22-character compressed GUID encoding.
    out.push(IFC_GLOBAL_ID_CHARS[(b[0] >> 2) as usize & 0x3F] as char);
    let mut bits = ((b[0] & 0x03) as u32) << 16;
    let mut i = 1usize;
    while i < 16 {
        let mut n = bits;
        if i < 16 {
            n |= (b[i] as u32) << 8;
        }
        if i + 1 < 16 {
            n |= b[i + 1] as u32;
        }
        out.push(IFC_GLOBAL_ID_CHARS[(n >> 18) as usize & 0x3F] as char);
        out.push(IFC_GLOBAL_ID_CHARS[(n >> 12) as usize & 0x3F] as char);
        out.push(IFC_GLOBAL_ID_CHARS[(n >> 6) as usize & 0x3F] as char);
        if out.len() < 22 {
            out.push(IFC_GLOBAL_ID_CHARS[n as usize & 0x3F] as char);
        }
        bits = 0;
        i += 2;
        if out.len() >= 22 {
            break;
        }
    }
    while out.len() < 22 {
        out.push('0');
    }
    out.truncate(22);
    out
}

fn step_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('\'');
    for ch in s.chars() {
        match ch {
            '\'' => out.push_str("''"),
            '\\' => out.push_str("\\\\"),
            c if c.is_ascii() && !c.is_ascii_control() => out.push(c),
            c => {
                let code = c as u32;
                if code <= 0xFFFF {
                    let _ = write!(out, "\\X2\\{code:04X}\\X0\\");
                } else {
                    let _ = write!(out, "\\X4\\{code:08X}\\X0\\");
                }
            }
        }
    }
    out.push('\'');
    out
}

/// Export a `CanonicalDocument` as an IFC4 STEP (`ISO-10303-21`) string.
pub fn export_ifc4(doc: &CanonicalDocument) -> Result<String> {
    let mut s = String::with_capacity(8192);
    s.push_str("ISO-10303-21;\nHEADER;\n");
    s.push_str("FILE_DESCRIPTION(('ViewDefinition [CoordinationView_V2.0]'),'2;1');\n");
    let _ = writeln!(
        s,
        "FILE_NAME('export.ifc','2026-01-01T00:00:00',('nimer-skp-codec'),('nimer-skp-codec'),'nimer-skp-codec {}','nimer-skp-codec','');",
        doc.engine_version
    );
    s.push_str("FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n");

    let mut next_id = 1u64;
    let mut alloc = || {
        let id = next_id;
        next_id += 1;
        id
    };

    // Core project hierarchy & units
    let id_origin = alloc();
    let id_dir_z = alloc();
    let id_dir_x = alloc();
    let id_axis = alloc();
    let id_unit_len = alloc();
    let id_unit_area = alloc();
    let id_unit_vol = alloc();
    let id_units = alloc();
    let id_ctx = alloc();
    let id_project = alloc();
    let id_site_pl = alloc();
    let id_site = alloc();
    let id_bldg_pl = alloc();
    let id_bldg = alloc();

    let _ = writeln!(s, "#{id_origin}=IFCCARTESIANPOINT((0.,0.,0.));");
    let _ = writeln!(s, "#{id_dir_z}=IFCDIRECTION((0.,0.,1.));");
    let _ = writeln!(s, "#{id_dir_x}=IFCDIRECTION((1.,0.,0.));");
    let _ = writeln!(
        s,
        "#{id_axis}=IFCAXIS2PLACEMENT3D(#{id_origin},#{id_dir_z},#{id_dir_x});"
    );
    let _ = writeln!(s, "#{id_unit_len}=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);");
    let _ = writeln!(
        s,
        "#{id_unit_area}=IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.);"
    );
    let _ = writeln!(
        s,
        "#{id_unit_vol}=IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.);"
    );
    let _ = writeln!(
        s,
        "#{id_units}=IFCUNITASSIGNMENT((#{id_unit_len},#{id_unit_area},#{id_unit_vol}));"
    );
    let _ = writeln!(
        s,
        "#{id_ctx}=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#{id_axis},$);"
    );
    let _ = writeln!(
        s,
        "#{id_project}=IFCPROJECT({},$,'Model',$,$,$,$,(#{id_ctx}),#{id_units});",
        step_str(&ifc_guid("project"))
    );
    let _ = writeln!(s, "#{id_site_pl}=IFCLOCALPLACEMENT($,#{id_axis});");
    let _ = writeln!(
        s,
        "#{id_site}=IFCSITE({},$,'Site',$,$,#{id_site_pl},$,$,.ELEMENT.,$,$,$,$,$);",
        step_str(&ifc_guid("site"))
    );
    let _ = writeln!(
        s,
        "#{id_bldg_pl}=IFCLOCALPLACEMENT(#{id_site_pl},#{id_axis});"
    );
    let _ = writeln!(
        s,
        "#{id_bldg}=IFCBUILDING({},$,'Building',$,$,#{id_bldg_pl},$,$,.ELEMENT.,$,$,$);",
        step_str(&ifc_guid("building"))
    );
    let id_agg_site = alloc();
    let id_agg_bldg = alloc();
    let _ = writeln!(
        s,
        "#{id_agg_site}=IFCRELAGGREGATES({},$,$,$,#{id_project},(#{id_site}));",
        step_str(&ifc_guid("agg-site"))
    );
    let _ = writeln!(
        s,
        "#{id_agg_bldg}=IFCRELAGGREGATES({},$,$,$,#{id_site},(#{id_bldg}));",
        step_str(&ifc_guid("agg-bldg"))
    );

    // Storeys
    let mut storey_ifc_id: HashMap<&str, u64> = HashMap::new();
    let mut storey_pl_id: HashMap<&str, u64> = HashMap::new();
    let mut storey_ids_vec: Vec<u64> = Vec::new();
    let mut storey_contained: HashMap<&str, Vec<u64>> = HashMap::new();

    for st in &doc.building.storeys {
        let pt = alloc();
        let ax = alloc();
        let pl = alloc();
        let id = alloc();
        let _ = writeln!(s, "#{pt}=IFCCARTESIANPOINT((0.,0.,{:.4}));", st.elevation_m);
        let _ = writeln!(
            s,
            "#{ax}=IFCAXIS2PLACEMENT3D(#{pt},#{id_dir_z},#{id_dir_x});"
        );
        let _ = writeln!(s, "#{pl}=IFCLOCALPLACEMENT(#{id_bldg_pl},#{ax});");
        let _ = writeln!(
            s,
            "#{id}=IFCBUILDINGSTOREY({},$,{},$,$,#{pl},$,$,.ELEMENT.,{:.4});",
            step_str(&ifc_guid(&st.id)),
            step_str(&st.name.en),
            st.elevation_m
        );
        storey_ifc_id.insert(st.id.as_str(), id);
        storey_pl_id.insert(st.id.as_str(), pl);
        storey_ids_vec.push(id);
        storey_contained.insert(st.id.as_str(), Vec::new());
    }
    if !storey_ids_vec.is_empty() {
        let list = storey_ids_vec
            .iter()
            .map(|i| format!("#{i}"))
            .collect::<Vec<_>>()
            .join(",");
        let agg = alloc();
        let _ = writeln!(
            s,
            "#{agg}=IFCRELAGGREGATES({},$,$,$,#{id_bldg},({list}));",
            step_str(&ifc_guid("agg-storeys"))
        );
    }

    // Walls
    let mut wall_ifc_id: HashMap<&str, u64> = HashMap::new();
    let mut wall_pl_id: HashMap<&str, u64> = HashMap::new();
    for w in &doc.building.walls {
        if w.line_xy.len() < 2 {
            continue;
        }
        let a = w.line_xy[0];
        let b = w.line_xy[1];
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2))
            .sqrt()
            .max(0.05);
        let rad = w.angle_deg.to_radians();
        let parent_pl = storey_pl_id
            .get(w.storey_id.as_str())
            .copied()
            .unwrap_or(id_bldg_pl);

        let pt = alloc();
        let dx = alloc();
        let ax = alloc();
        let pl = alloc();
        let prof_ax = alloc();
        let prof_pt = alloc();
        let prof = alloc();
        let solid = alloc();
        let rep = alloc();
        let pdef = alloc();
        let wid = alloc();

        let _ = writeln!(
            s,
            "#{pt}=IFCCARTESIANPOINT(({:.4},{:.4},{:.4}));",
            a[0], a[1], w.base_offset_m
        );
        let _ = writeln!(
            s,
            "#{dx}=IFCDIRECTION(({:.6},{:.6},0.));",
            rad.cos(),
            rad.sin()
        );
        let _ = writeln!(s, "#{ax}=IFCAXIS2PLACEMENT3D(#{pt},#{id_dir_z},#{dx});");
        let _ = writeln!(s, "#{pl}=IFCLOCALPLACEMENT(#{parent_pl},#{ax});");
        let _ = writeln!(s, "#{prof_pt}=IFCCARTESIANPOINT(({:.4},0.));", len * 0.5);
        let _ = writeln!(s, "#{prof_ax}=IFCAXIS2PLACEMENT2D(#{prof_pt},$);");
        let _ = writeln!(
            s,
            "#{prof}=IFCRECTANGLEPROFILEDEF(.AREA.,$,#{prof_ax},{:.4},{:.4});",
            len, w.thickness_m
        );
        let _ = writeln!(
            s,
            "#{solid}=IFCEXTRUDEDAREASOLID(#{prof},$,#{id_dir_z},{:.4});",
            w.height_m
        );
        let _ = writeln!(
            s,
            "#{rep}=IFCSHAPEREPRESENTATION(#{id_ctx},'Body','SweptSolid',(#{solid}));"
        );
        let _ = writeln!(s, "#{pdef}=IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}));");
        let _ = writeln!(
            s,
            "#{wid}=IFCWALL({},$,{},$,$,#{pl},#{pdef},$,.STANDARD.);",
            step_str(&ifc_guid(&w.id)),
            step_str(&w.name)
        );
        wall_ifc_id.insert(w.id.as_str(), wid);
        wall_pl_id.insert(w.id.as_str(), pl);
        if let Some(vec) = storey_contained.get_mut(w.storey_id.as_str()) {
            vec.push(wid);
        }
    }

    // Openings + Doors / Windows
    for op in &doc.building.openings {
        let host_wall = wall_ifc_id.get(op.host_id.as_str()).copied();
        let host_pl = wall_pl_id
            .get(op.host_id.as_str())
            .copied()
            .or_else(|| storey_pl_id.get(op.storey_id.as_str()).copied())
            .unwrap_or(id_bldg_pl);

        let pt = alloc();
        let ax = alloc();
        let pl = alloc();
        let op_id = alloc();
        let _ = writeln!(
            s,
            "#{pt}=IFCCARTESIANPOINT(({:.4},0.,{:.4}));",
            op.offset_m, op.sill_m
        );
        let _ = writeln!(
            s,
            "#{ax}=IFCAXIS2PLACEMENT3D(#{pt},#{id_dir_z},#{id_dir_x});"
        );
        let _ = writeln!(s, "#{pl}=IFCLOCALPLACEMENT(#{host_pl},#{ax});");
        let _ = writeln!(
            s,
            "#{op_id}=IFCOPENINGELEMENT({},$,{},$,$,#{pl},$,$,.OPENING.);",
            step_str(&ifc_guid(&op.id)),
            step_str(&op.name)
        );
        if let Some(wid) = host_wall {
            let rel_void = alloc();
            let _ = writeln!(
                s,
                "#{rel_void}=IFCRELVOIDSELEMENT({},$,$,$,#{wid},#{op_id});",
                step_str(&ifc_guid(&format!("void-{}", op.id)))
            );
        }

        let elem_id = alloc();
        match op.kind.as_str() {
            "door" => {
                let _ = writeln!(
                    s,
                    "#{elem_id}=IFCDOOR({},$,{},$,$,#{pl},$,$,{:.4},{:.4},.DOOR.,.NOTDEFINED.,$);",
                    step_str(&ifc_guid(&format!("door-{}", op.id))),
                    step_str(&op.name),
                    op.height_m,
                    op.width_m
                );
            }
            "window" => {
                let _ = writeln!(
                    s,
                    "#{elem_id}=IFCWINDOW({},$,{},$,$,#{pl},$,$,{:.4},{:.4},.WINDOW.,.NOTDEFINED.,$);",
                    step_str(&ifc_guid(&format!("win-{}", op.id))),
                    step_str(&op.name),
                    op.height_m,
                    op.width_m
                );
            }
            _ => continue,
        }
        let rel_fill = alloc();
        let _ = writeln!(
            s,
            "#{rel_fill}=IFCRELFILLSELEMENT({},$,$,$,#{op_id},#{elem_id});",
            step_str(&ifc_guid(&format!("fill-{}", op.id)))
        );
        if let Some(vec) = storey_contained.get_mut(op.storey_id.as_str()) {
            vec.push(elem_id);
        }
    }

    // Slabs
    for sl in &doc.building.slabs {
        let pl = storey_pl_id
            .get(sl.storey_id.as_str())
            .copied()
            .unwrap_or(id_bldg_pl);
        let sid = alloc();
        let _ = writeln!(
            s,
            "#{sid}=IFCSLAB({},$,{},$,$,#{pl},$,$,.FLOOR.);",
            step_str(&ifc_guid(&sl.id)),
            step_str(&sl.name)
        );
        if let Some(vec) = storey_contained.get_mut(sl.storey_id.as_str()) {
            vec.push(sid);
        }
    }

    // Roofs
    for rf in &doc.building.roofs {
        let pl = storey_pl_id
            .get(rf.storey_id.as_str())
            .copied()
            .unwrap_or(id_bldg_pl);
        let rid = alloc();
        let _ = writeln!(
            s,
            "#{rid}=IFCROOF({},$,{},$,$,#{pl},$,$,.FLAT_ROOF.);",
            step_str(&ifc_guid(&rf.id)),
            step_str(&rf.name)
        );
        if let Some(vec) = storey_contained.get_mut(rf.storey_id.as_str()) {
            vec.push(rid);
        }
    }

    // Spaces
    for sp in &doc.building.spaces {
        let pl = storey_pl_id
            .get(sp.storey_id.as_str())
            .copied()
            .unwrap_or(id_bldg_pl);
        let sp_id = alloc();
        let _ = writeln!(
            s,
            "#{sp_id}=IFCSPACE({},$,{},$,$,#{pl},$,$,.ELEMENT.,.INTERNAL.,$);",
            step_str(&ifc_guid(&sp.id)),
            step_str(&sp.name)
        );
        if let Some(st_ifc) = storey_ifc_id.get(sp.storey_id.as_str()).copied() {
            let agg = alloc();
            let _ = writeln!(
                s,
                "#{agg}=IFCRELAGGREGATES({},$,$,$,#{st_ifc},(#{sp_id}));",
                step_str(&ifc_guid(&format!("agg-space-{}", sp.id)))
            );
        }
    }

    // RelContainedInSpatialStructure per storey
    for st in &doc.building.storeys {
        if let Some(items) = storey_contained.get(st.id.as_str()) {
            if items.is_empty() {
                continue;
            }
            let st_ifc = storey_ifc_id[st.id.as_str()];
            let list = items
                .iter()
                .map(|i| format!("#{i}"))
                .collect::<Vec<_>>()
                .join(",");
            let rel = alloc();
            let _ = writeln!(
                s,
                "#{rel}=IFCRELCONTAINEDINSPATIALSTRUCTURE({},$,$,$,({list}),#{st_ifc});",
                step_str(&ifc_guid(&format!("contain-{}", st.id)))
            );
        }
    }

    s.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    Ok(s)
}

// ============================================================================
// 2D architectural floor-plan SVG exporter
// ============================================================================

/// Export a crisp 2D architectural floor-plan SVG for a single storey (`Some(id)`)
/// or all storeys side-by-side (`None`).
pub fn export_svg(doc: &CanonicalDocument, storey_filter: Option<&str>) -> Result<String> {
    let selected: Vec<&Storey> = match storey_filter {
        Some(target) => {
            let found: Vec<&Storey> = doc
                .building
                .storeys
                .iter()
                .filter(|s| s.id == target)
                .collect();
            if found.is_empty() {
                return Err(SkpError::not_found(format!("storey '{target}'")));
            }
            found
        }
        None => doc.building.storeys.iter().collect(),
    };
    if selected.is_empty() {
        return Err(SkpError::not_found("no storeys available for SVG export"));
    }

    // Compute XY bounding box across all architectural elements.
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut expand = |x: f64, y: f64| {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    };
    for w in &doc.building.walls {
        for p in &w.line_xy {
            expand(p[0], p[1]);
        }
    }
    for sl in &doc.building.slabs {
        for p in &sl.polygon_xy {
            expand(p[0], p[1]);
        }
    }
    for f in &doc.building.fixtures {
        expand(
            f.position_xy[0] - f.width_m * 0.5,
            f.position_xy[1] - f.depth_m * 0.5,
        );
        expand(
            f.position_xy[0] + f.width_m * 0.5,
            f.position_xy[1] + f.depth_m * 0.5,
        );
    }
    if !min_x.is_finite() {
        min_x = 0.0;
        min_y = 0.0;
        max_x = 10.0;
        max_y = 10.0;
    }

    let pad = 1.5;
    let scale = 60.0; // 60 px per metre
    let plan_w = (max_x - min_x + pad * 2.0) * scale;
    let plan_h = (max_y - min_y + pad * 2.0) * scale;
    let panel_gap = 40.0;
    let header_h = 44.0;
    let total_w =
        plan_w * selected.len() as f64 + panel_gap * (selected.len().saturating_sub(1)) as f64;
    let total_h = plan_h + header_h + 24.0;

    let mut svg = String::with_capacity(8192);
    let _ = writeln!(
        svg,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {total_w:.1} {total_h:.1}" width="{total_w:.0}" height="{total_h:.0}" font-family="Arial, Helvetica, sans-serif">"##
    );
    svg.push_str(
        r##"  <rect width="100%" height="100%" fill="#f8fafc" />
  <style>
    .wall { stroke: #1e293b; stroke-linecap: square; }
    .slab { fill: #f1f5f9; stroke: #cbd5e1; stroke-width: 1; }
    .space-label { fill: #334155; font-size: 13px; text-anchor: middle; direction: rtl; unicode-bidi: plaintext; }
    .title { fill: #0f172a; font-size: 18px; font-weight: bold; text-anchor: middle; direction: rtl; unicode-bidi: plaintext; }
    .fixture { fill: #e2e8f0; stroke: #475569; stroke-width: 1.2; }
    .door { fill: #ffffff; stroke: #0284c7; stroke-width: 2; }
    .window { fill: #bae6fd; stroke: #0369a1; stroke-width: 2; }
    .dim { stroke: #64748b; stroke-width: 1; stroke-dasharray: 4 3; }
    .dim-text { fill: #475569; font-size: 11px; text-anchor: middle; }
  </style>
"##,
    );

    for (panel_i, st) in selected.iter().enumerate() {
        let ox = panel_i as f64 * (plan_w + panel_gap);
        let oy = header_h;
        let to_x = |wx: f64| ox + (wx - min_x + pad) * scale;
        let to_y = |wy: f64| oy + (max_y - wy + pad) * scale;

        let _ = writeln!(svg, r#"  <g id="storey-{}">"#, escape_xml(&st.id));
        let _ = writeln!(
            svg,
            r##"    <rect x="{ox:.1}" y="{oy:.1}" width="{plan_w:.1}" height="{plan_h:.1}" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5" rx="4" />"##
        );
        let _ = writeln!(
            svg,
            r#"    <text class="title" x="{:.1}" y="28">{title} ({elev:+.2} מ׳)</text>"#,
            ox + plan_w * 0.5,
            title = escape_xml(&st.name.he),
            elev = st.elevation_m,
        );

        // Slabs
        for sl in doc.building.slabs.iter().filter(|s| s.storey_id == st.id) {
            if sl.polygon_xy.len() < 3 {
                continue;
            }
            let pts = sl
                .polygon_xy
                .iter()
                .map(|p| format!("{:.1},{:.1}", to_x(p[0]), to_y(p[1])))
                .collect::<Vec<_>>()
                .join(" ");
            let _ = writeln!(svg, r#"    <polygon class="slab" points="{pts}" />"#);
        }

        // Walls
        for w in doc.building.walls.iter().filter(|w| w.storey_id == st.id) {
            if w.line_xy.len() < 2 {
                continue;
            }
            let a = w.line_xy[0];
            let b = w.line_xy[1];
            let sw = (w.thickness_m * scale).max(3.0);
            let _ = writeln!(
                svg,
                r#"    <line class="wall" x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke-width="{sw:.1}" />"#,
                to_x(a[0]),
                to_y(a[1]),
                to_x(b[0]),
                to_y(b[1]),
            );
        }

        // Openings (doors & windows)
        for op in doc
            .building
            .openings
            .iter()
            .filter(|o| o.storey_id == st.id)
        {
            let cx = to_x(op.position_xy[0]);
            let cy = to_y(op.position_xy[1]);
            let deg = -op.rotation_rad.to_degrees();
            let ow = op.width_m * scale;
            let cls = if op.kind == "window" {
                "window"
            } else {
                "door"
            };
            let _ = writeln!(
                svg,
                r#"    <rect class="{cls}" x="{:.1}" y="{:.1}" width="{ow:.1}" height="10" transform="rotate({deg:.2} {cx:.1} {cy:.1})" />"#,
                cx - ow * 0.5,
                cy - 5.0
            );
        }

        // Fixtures
        for fx in doc
            .building
            .fixtures
            .iter()
            .filter(|f| f.storey_id == st.id)
        {
            let fx_w = (fx.width_m * scale).max(6.0);
            let fx_d = (fx.depth_m * scale).max(6.0);
            let cx = to_x(fx.position_xy[0]);
            let cy = to_y(fx.position_xy[1]);
            let _ = writeln!(
                svg,
                r#"    <rect class="fixture" x="{:.1}" y="{:.1}" width="{fx_w:.1}" height="{fx_d:.1}" rx="2" />"#,
                cx - fx_w * 0.5,
                cy - fx_d * 0.5
            );
        }

        // Space labels
        for sp in doc.building.spaces.iter().filter(|s| s.storey_id == st.id) {
            if sp.polygon_xy.is_empty() {
                continue;
            }
            let cx = sp.polygon_xy.iter().map(|p| p[0]).sum::<f64>() / sp.polygon_xy.len() as f64;
            let cy = sp.polygon_xy.iter().map(|p| p[1]).sum::<f64>() / sp.polygon_xy.len() as f64;
            let _ = writeln!(
                svg,
                r#"    <text class="space-label" x="{:.1}" y="{:.1}">{} ({:.1} מ״ר)</text>"#,
                to_x(cx),
                to_y(cy),
                escape_xml(&sp.name),
                sp.area_sqm
            );
        }

        // Dimensions
        for d in doc
            .dimensions
            .iter()
            .filter(|d| d.storey_id.as_deref() == Some(st.id.as_str()))
        {
            let x1 = to_x(d.start[0]);
            let y1 = to_y(d.start[1]);
            let x2 = to_x(d.end[0]);
            let y2 = to_y(d.end[1]);
            let _ = writeln!(
                svg,
                r#"    <line class="dim" x1="{x1:.1}" y1="{y1:.1}" x2="{x2:.1}" y2="{y2:.1}" />"#
            );
            let lbl = if d.text.is_empty() {
                format!("{:.2} m", d.value_m)
            } else {
                d.text.clone()
            };
            let _ = writeln!(
                svg,
                r#"    <text class="dim-text" x="{:.1}" y="{:.1}">{}</text>"#,
                (x1 + x2) * 0.5,
                (y1 + y2) * 0.5 - 4.0,
                escape_xml(&lbl)
            );
        }

        svg.push_str("  </g>\n");
    }

    svg.push_str("</svg>\n");
    Ok(svg)
}
