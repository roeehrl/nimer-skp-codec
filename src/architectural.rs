//! Architectural semantic & 2D floor-plan section-cut extractor.
//!
//! Converts a flattened world-space B-Rep face graph (`WorldFace`s) into a
//! structured `CanonicalDocument` containing ordered `Storey`s, parametric
//! `Wall`s (paired from `z_storey + 1.10 m` horizontal section cuts while
//! preserving true non-Manhattan angles — only snapping `< 0.23°` micro-jitter),
//! hosted `Opening`s (doors/windows/voids from components and wall inner hole
//! loops), `Slab`s, `Roof`s, `Stair`s, `Railing`s, closed `Space`s, specific
//! Hebrew/English classified `Fixture`s, `FreeShape` `FaceSet`s, `dimensions`,
//! and `spot_elevations` with zero orphaned `storey_id` references.

use std::collections::{BTreeMap, HashSet};

use crate::container::DecodedContainer;
use crate::geometry::{flatten_scene, point_in_polygon_2d, signed_area_2d};
use crate::model::{
    BilingualText, Building, CanonicalDocument, DimensionRecord, FileReport, Fixture, FreeShape,
    Opening, Railing, Roof, SkpScene, Slab, Space, SpotElevation, Stair, Storey, Wall, WorldFace,
    ENGINE_VERSION, SCHEMA_VERSION,
};

const SECTION_CUT_HEIGHT_M: f64 = 1.10;
const MIN_WALL_THICKNESS_M: f64 = 0.045;
const MAX_WALL_THICKNESS_M: f64 = 0.65;
const SINGLE_SKIN_MIN_LENGTH_M: f64 = 1.50;
const SINGLE_SKIN_MIN_HEIGHT_M: f64 = 2.0;
const SINGLE_SKIN_DEDUP_DIST_M: f64 = 0.65;
const SINGLE_SKIN_DEDUP_ANGLE_DEG: f64 = 10.0;
const SINGLE_SKIN_THICKNESS_M: f64 = 0.15;
/// Only snap angles strictly smaller than 0.23 degrees from cardinal axes.
const CARDINAL_JITTER_DEG: f64 = 0.23;

/// Extract a full `CanonicalDocument` from a decoded container.
pub fn extract_canonical_document(decoded: DecodedContainer) -> CanonicalDocument {
    let DecodedContainer {
        scene,
        entries,
        has_lossless_chunk: _,
        mut warnings,
    } = decoded;

    let (world_faces, flatten_stats) = flatten_scene(&scene);
    warnings.extend(flatten_stats.warnings);

    // 1. Cluster horizontal floor slabs & component bases into ordered Storeys.
    let storeys = detect_storeys(&world_faces, &scene);
    let storey_ids: HashSet<&str> = storeys.iter().map(|s| s.id.as_str()).collect();
    let default_sid = storeys[0].id.as_str();

    // 2. Classify non-structural component instances into Fixtures / Doors / Windows / Stairs / Railings.
    let inst_groups = group_faces_by_instance(&world_faces);
    let mut fixtures: Vec<Fixture> = Vec::new();
    let mut comp_openings: Vec<CompOpening> = Vec::new();
    let mut stairs: Vec<Stair> = Vec::new();
    let mut railings: Vec<Railing> = Vec::new();
    let mut fixture_paths: HashSet<String> = HashSet::new();

    for (path, grp_faces) in &inst_groups {
        let sample = grp_faces[0];
        let hint = format!(
            "{} {} {}",
            sample.instance_name,
            sample.definition_name,
            sample.layer_id.as_deref().unwrap_or("")
        );
        let (bb_min, bb_max) = faces_bbox(grp_faces);
        let dx = (bb_max[0] - bb_min[0]).max(0.01);
        let dy = (bb_max[1] - bb_min[1]).max(0.01);
        let dz = (bb_max[2] - bb_min[2]).max(0.01);
        let cx = (bb_min[0] + bb_max[0]) * 0.5;
        let cy = (bb_min[1] + bb_max[1]) * 0.5;
        let sid = assign_storey_id(&storeys, bb_min[2]).to_string();

        if let Some(op_kind) = classify_opening(&hint) {
            let width_m = if dx >= dy { dx } else { dy };
            let elev = storey_elevation(&storeys, &sid);
            let sill_m = (bb_min[2] - elev).max(0.0);
            comp_openings.push(CompOpening {
                kind: op_kind.to_string(),
                name: if sample.instance_name.is_empty() {
                    sample.definition_name.clone()
                } else {
                    sample.instance_name.clone()
                },
                pos: [cx, cy],
                width_m,
                height_m: dz,
                sill_m,
                storey_id: sid,
            });
            fixture_paths.insert(path.clone());
            continue;
        }

        if is_stair_hint(&hint) {
            let (line_xy, width_m) = if dx >= dy {
                (vec![[bb_min[0], cy], [bb_max[0], cy]], dy)
            } else {
                (vec![[cx, bb_min[1]], [cx, bb_max[1]]], dx)
            };
            let risers = ((dz / 0.175).round() as u32).max(2);
            let run = dx.max(dy);
            stairs.push(Stair {
                id: format!("stair-{}", stairs.len() + 1),
                name: display_name(sample),
                storey_id: sid,
                line_xy,
                polygon_xy: rect_poly(bb_min[0], bb_min[1], bb_max[0], bb_max[1]),
                riser_count: risers,
                riser_height_m: dz / risers as f64,
                tread_depth_m: run / risers as f64,
                width_m,
                height_m: dz,
            });
            fixture_paths.insert(path.clone());
            continue;
        }

        if is_railing_hint(&hint) {
            let line_xy = if dx >= dy {
                vec![[bb_min[0], cy], [bb_max[0], cy]]
            } else {
                vec![[cx, bb_min[1]], [cx, bb_max[1]]]
            };
            railings.push(Railing {
                id: format!("railing-{}", railings.len() + 1),
                name: display_name(sample),
                storey_id: sid,
                line_xy,
                height_m: dz,
            });
            fixture_paths.insert(path.clone());
            continue;
        }

        if let Some(fkind) = classify_fixture_kind(&hint) {
            let elev = storey_elevation(&storeys, &sid);
            let sill_m = (bb_min[2] - elev).max(0.0);
            fixtures.push(Fixture {
                id: format!("fix-{}", fixtures.len() + 1),
                name: display_name(sample),
                storey_id: sid,
                fixture_kind: fkind.to_string(),
                position_xy: [cx, cy],
                width_m: dx,
                depth_m: dy,
                height_m: dz,
                sill_m,
                rotation_rad: 0.0,
                definition_name: sample.definition_name.clone(),
                layer_id: sample.layer_id.clone(),
                material_id: sample.front_material_id.clone(),
            });
            fixture_paths.insert(path.clone());
        }
    }

    // 3. Extract walls by slicing architectural faces at z_storey + 1.10 m and pairing parallel faces.
    let arch_faces: Vec<&WorldFace> = world_faces
        .iter()
        .filter(|f| !fixture_paths.contains(&f.component_path))
        .collect();

    let mut walls = Vec::new();
    let mut openings = Vec::new();
    for storey in &storeys {
        let cut_z = storey.elevation_m + SECTION_CUT_HEIGHT_M;
        let (st_walls, st_hole_openings) =
            extract_storey_walls_and_holes(&arch_faces, storey, cut_z, walls.len(), openings.len());
        walls.extend(st_walls);
        openings.extend(st_hole_openings);
    }

    // Host component-based openings (doors/windows) onto nearest wall on the same storey.
    // Drop unhosted component openings (their 3D faces remain preserved in `shapes`).
    for co in comp_openings {
        let Some((host_id, proj_xy, offset_m, w_ang)) =
            find_nearest_wall(&walls, &co.storey_id, co.pos, 0.75)
        else {
            continue;
        };
        let oid = format!("op-{}", openings.len() + 1);
        openings.push(Opening {
            id: oid,
            name: co.name,
            kind: co.kind,
            storey_id: co.storey_id,
            host_id,
            position_xy: proj_xy,
            offset_m: (offset_m * 1000.0).round() / 1000.0,
            width_m: co.width_m,
            height_m: co.height_m,
            sill_m: co.sill_m,
            rotation_rad: w_ang.to_radians(),
        });
    }

    // 4. Extract slabs, roofs, and step-riser/tread stair clusters from horizontal faces.
    let (slabs, roofs) = extract_slabs_and_roofs(&arch_faces, &storeys);
    if stairs.is_empty() {
        stairs.extend(detect_step_stairs(&arch_faces, &storeys));
    }

    // 5. Extract closed room Spaces using floor slabs + Hebrew/English room text labels.
    let spaces = extract_spaces(&slabs, &scene, &storeys);

    // Promote walls on shelter layers or bounding shelter spaces (>= 0.20 m) to "shelter".
    let layer_names: std::collections::HashMap<&str, &str> = scene
        .layers
        .iter()
        .map(|l| (l.id.as_str(), l.name.as_str()))
        .collect();
    for w in &mut walls {
        let lname = w
            .layer_id
            .as_deref()
            .and_then(|id| layer_names.get(id).copied())
            .unwrap_or("");
        let norm_hint = crate::normalize_hebrew_skp_text(&format!("{} {}", w.name, lname));
        let on_shelter_layer = is_israeli_shelter_hint(&norm_hint.to_lowercase());
        let bounds_shelter = w.thickness_m >= 0.20
            && w.line_xy.len() >= 2
            && spaces.iter().any(|sp| {
                sp.use_kind == "shelter" && sp.storey_id == w.storey_id && {
                    let mid = [
                        (w.line_xy[0][0] + w.line_xy[1][0]) * 0.5,
                        (w.line_xy[0][1] + w.line_xy[1][1]) * 0.5,
                    ];
                    sp.polygon_xy
                        .iter()
                        .any(|p| (p[0] - mid[0]).hypot(p[1] - mid[1]) <= 6.0)
                }
            });
        if on_shelter_layer || bounds_shelter {
            w.structural_role = "shelter".to_string();
        }
    }

    // 6. Build FreeShape FaceSets preserving crisp/soft/smooth edge flags & front/back materials.
    let shapes = build_free_shapes(&world_faces, &storeys);

    // 7. Normalize dimensions & spot elevations with guaranteed valid storey_id.
    let dimensions: Vec<DimensionRecord> = scene
        .dimensions
        .iter()
        .map(|d| {
            let mut dc = d.clone();
            if !dc
                .storey_id
                .as_deref()
                .is_some_and(|s| storey_ids.contains(s))
            {
                dc.storey_id = Some(assign_storey_id(&storeys, dc.start[2]).to_string());
            }
            dc
        })
        .collect();

    let mut texts = scene.texts.clone();
    for t in &mut texts {
        if !t
            .storey_id
            .as_deref()
            .is_some_and(|s| storey_ids.contains(s))
        {
            t.storey_id = Some(assign_storey_id(&storeys, t.position[2]).to_string());
        }
    }

    let spot_elevations: Vec<SpotElevation> = storeys
        .iter()
        .map(|st| SpotElevation {
            id: format!("elev-{}", st.id),
            storey_id: st.id.clone(),
            position_xy: [0.0, 0.0],
            elevation_m: st.elevation_m,
            label: format!("{:+.2} מ׳", st.elevation_m),
        })
        .collect();

    // 8. Guarantee zero orphaned storey_id references.
    let orphaned = count_orphaned_storeys(
        &storey_ids,
        &walls,
        &openings,
        &slabs,
        &roofs,
        &stairs,
        &railings,
        &fixtures,
        &spaces,
        &spot_elevations,
    );
    let _ = default_sid;

    let triangle_count: usize = world_faces.iter().map(|f| f.indices.len() / 3).sum();
    let file_report = FileReport {
        container_kind: scene.header.container_kind,
        format_version: scene.header.format_version.clone(),
        guid: scene.header.guid.clone(),
        entry_count: entries.len(),
        face_count: world_faces.len(),
        triangle_count,
        edge_count: flatten_stats.edge_count,
        instance_count: flatten_stats.instance_count,
        mirrored_instance_count: flatten_stats.mirrored_instance_count,
        inner_hole_loop_count: flatten_stats.inner_hole_loop_count,
        orphaned_storey_refs: orphaned,
        warnings,
    };

    CanonicalDocument {
        schema_version: SCHEMA_VERSION.to_string(),
        engine_version: ENGINE_VERSION.to_string(),
        source_format: "skp".to_string(),
        format_version: scene.header.format_version.clone(),
        units: "m".to_string(),
        layers: scene.layers.clone(),
        materials: scene.materials.clone(),
        section_planes: scene.section_planes.clone(),
        scenes: scene.scenes.clone(),
        building: Building {
            storeys,
            walls,
            openings,
            slabs,
            roofs,
            stairs,
            railings,
            fixtures,
            spaces,
        },
        shapes,
        dimensions,
        spot_elevations,
        texts,
        file_report,
        source_scene: Some(scene),
    }
}

// ============================================================================
// Storey clustering
// ============================================================================

fn detect_storeys(world_faces: &[WorldFace], scene: &SkpScene) -> Vec<Storey> {
    let mut candidate_zs: Vec<f64> = Vec::new();
    for f in world_faces {
        // Horizontal upward-facing large surfaces indicate floor/slab datum levels.
        if f.normal[2].abs() > 0.92 {
            let area = ring_area_xy(&f.outer_ring);
            if area >= 4.0 {
                let z_avg =
                    f.outer_ring.iter().map(|p| p[2]).sum::<f64>() / f.outer_ring.len() as f64;
                candidate_zs.push(z_avg);
            }
        }
    }
    // Also check horizontal section planes as explicit floor markers.
    for sp in &scene.section_planes {
        if sp.normal[2].abs() > 0.9 {
            let z = (sp.origin[2] - SECTION_CUT_HEIGHT_M).max(0.0);
            candidate_zs.push(z);
        }
    }
    if candidate_zs.is_empty() {
        return vec![Storey {
            id: "lvl-0".to_string(),
            name: BilingualText {
                he: "קומת קרקע".to_string(),
                en: "Ground Floor".to_string(),
            },
            order: 0,
            elevation_m: 0.0,
            floor_to_floor_m: 3.0,
        }];
    }

    candidate_zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut clusters: Vec<Vec<f64>> = Vec::new();
    for z in candidate_zs {
        if let Some(last) = clusters.last_mut() {
            let mean = last.iter().sum::<f64>() / last.len() as f64;
            if (z - mean).abs() < 0.85 {
                last.push(z);
                continue;
            }
        }
        clusters.push(vec![z]);
    }

    let mut elevs: Vec<f64> = clusters
        .into_iter()
        .map(|c| {
            let mean = c.iter().sum::<f64>() / c.len() as f64;
            (mean * 100.0).round() / 100.0
        })
        .collect();

    // If the topmost level is merely a flat roof slab with no vertical faces above it, keep it separate
    // only when there are walls standing on it.
    if elevs.len() >= 2 {
        let max_wall_z = world_faces
            .iter()
            .filter(|f| f.normal[2].abs() < 0.25)
            .flat_map(|f| f.outer_ring.iter().map(|p| p[2]))
            .fold(f64::NEG_INFINITY, f64::max);
        if let Some(&top) = elevs.last() {
            if max_wall_z.is_finite() && top >= max_wall_z - 0.15 {
                elevs.pop();
            }
        }
    }

    if elevs.is_empty() {
        elevs.push(0.0);
    }

    // If vertical/structural geometry reaches well below the lowest detected horizontal slab
    // (e.g. a classic building model whose roof/canopy faces were decoded without a ground slab),
    // anchor `lvl-0` at the true base elevation.
    let min_geom_z = world_faces
        .iter()
        .filter(|f| {
            ring_area_xy(&f.outer_ring) >= 0.5
                || f.outer_ring
                    .iter()
                    .map(|p| p[2])
                    .fold(f64::NEG_INFINITY, f64::max)
                    - f.outer_ring
                        .iter()
                        .map(|p| p[2])
                        .fold(f64::INFINITY, f64::min)
                    >= 1.0
        })
        .flat_map(|f| f.outer_ring.iter().map(|p| p[2]))
        .fold(f64::INFINITY, f64::min);
    if min_geom_z.is_finite() && elevs[0] > min_geom_z + 1.5 {
        let base_elev = (min_geom_z * 100.0).round() / 100.0;
        elevs.insert(0, base_elev);
    }

    elevs
        .iter()
        .enumerate()
        .map(|(i, &elev)| {
            let f2f = if i + 1 < elevs.len() {
                (elevs[i + 1] - elev).max(2.2)
            } else {
                3.0
            };
            let (he, en) = if i == 0 && elev.abs() < 0.5 {
                ("קומת קרקע".to_string(), "Ground Floor".to_string())
            } else {
                (format!("קומה {i}"), format!("Level {i}"))
            };
            Storey {
                id: format!("lvl-{i}"),
                name: BilingualText { he, en },
                order: i as i32,
                elevation_m: elev,
                floor_to_floor_m: (f2f * 100.0).round() / 100.0,
            }
        })
        .collect()
}

fn assign_storey_id(storeys: &[Storey], z: f64) -> &str {
    let mut best = &storeys[0];
    for st in storeys.iter().skip(1) {
        if z >= st.elevation_m - 0.35 && st.elevation_m >= best.elevation_m {
            best = st;
        }
    }
    best.id.as_str()
}

fn storey_elevation(storeys: &[Storey], sid: &str) -> f64 {
    storeys
        .iter()
        .find(|s| s.id == sid)
        .map(|s| s.elevation_m)
        .unwrap_or(0.0)
}

// ============================================================================
// Wall section-cut slicing & opposite-face pairing
// ============================================================================

struct CutSegment {
    p0: [f64; 2],
    p1: [f64; 2],
    length: f64,
    z_min: f64,
    z_max: f64,
    face_idx: usize,
}

fn extract_storey_walls_and_holes(
    faces: &[&WorldFace],
    storey: &Storey,
    cut_z: f64,
    wall_start_idx: usize,
    opening_start_idx: usize,
) -> (Vec<Wall>, Vec<Opening>) {
    let mut segments: Vec<CutSegment> = Vec::new();

    for (fi, face) in faces.iter().enumerate() {
        // Only consider nearly vertical faces for wall pairing.
        if face.normal[2].abs() > 0.25 {
            continue;
        }
        let z_min = face
            .outer_ring
            .iter()
            .map(|p| p[2])
            .fold(f64::INFINITY, f64::min);
        let z_max = face
            .outer_ring
            .iter()
            .map(|p| p[2])
            .fold(f64::NEG_INFINITY, f64::max);
        if z_max - z_min < 1.2 {
            continue;
        }
        if cut_z < z_min - 0.01 || cut_z > z_max + 0.01 {
            continue;
        }
        if let Some((a, b)) = intersect_ring_with_plane_z(&face.outer_ring, cut_z) {
            let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            if len >= 0.20 {
                segments.push(CutSegment {
                    p0: a,
                    p1: b,
                    length: len,
                    z_min,
                    z_max,
                    face_idx: fi,
                });
            }
        }
    }

    // Pair longest faces first so short jamb/trim strips cannot hijack full-span walls.
    segments.sort_by(|a, b| {
        b.length
            .total_cmp(&a.length)
            .then_with(|| a.face_idx.cmp(&b.face_idx))
    });

    let mut used = vec![false; segments.len()];
    let mut walls = Vec::new();
    let mut openings = Vec::new();
    let mut face_to_wall: BTreeMap<usize, usize> = BTreeMap::new();

    for i in 0..segments.len() {
        if used[i] {
            continue;
        }
        let si = &segments[i];
        let ui = [
            (si.p1[0] - si.p0[0]) / si.length,
            (si.p1[1] - si.p0[1]) / si.length,
        ];
        let perp_i = [-ui[1], ui[0]];

        let mut best_j: Option<usize> = None;
        let mut best_thick = f64::MAX;

        for (j, sj) in segments.iter().enumerate().skip(i + 1) {
            if used[j] {
                continue;
            }
            let uj = [
                (sj.p1[0] - sj.p0[0]) / sj.length,
                (sj.p1[1] - sj.p0[1]) / sj.length,
            ];
            let parallel_dot = (ui[0] * uj[0] + ui[1] * uj[1]).abs();
            // Require parallel within ~1.8 degrees.
            if parallel_dot < 0.9995 {
                continue;
            }
            // Perpendicular separation distance.
            let mid_j = [(sj.p0[0] + sj.p1[0]) * 0.5, (sj.p0[1] + sj.p1[1]) * 0.5];
            let dist =
                ((mid_j[0] - si.p0[0]) * perp_i[0] + (mid_j[1] - si.p0[1]) * perp_i[1]).abs();
            if !(MIN_WALL_THICKNESS_M..=MAX_WALL_THICKNESS_M).contains(&dist) {
                continue;
            }
            // Check longitudinal overlap.
            let t0 = (sj.p0[0] - si.p0[0]) * ui[0] + (sj.p0[1] - si.p0[1]) * ui[1];
            let t1 = (sj.p1[0] - si.p0[0]) * ui[0] + (sj.p1[1] - si.p0[1]) * ui[1];
            let ov_min = t0.min(t1).max(0.0);
            let ov_max = t0.max(t1).min(si.length);
            if ov_max - ov_min < 0.25 {
                continue;
            }
            // Allow same-sign normals too when pairing parallel inner/outer wall faces
            // (classic imports can have consistently flipped normals across both skins).
            if dist < best_thick {
                best_thick = dist;
                best_j = Some(j);
            }
        }

        if let Some(j) = best_j {
            used[i] = true;
            used[j] = true;
            let sj = &segments[j];
            let t0 = (sj.p0[0] - si.p0[0]) * ui[0] + (sj.p0[1] - si.p0[1]) * ui[1];
            let t1 = (sj.p1[0] - si.p0[0]) * ui[0] + (sj.p1[1] - si.p0[1]) * ui[1];
            let s_min = t0.min(t1).max(0.0);
            let s_max = t0.max(t1).min(si.length);
            let shift =
                ((sj.p0[0] - si.p0[0]) * perp_i[0] + (sj.p0[1] - si.p0[1]) * perp_i[1]) * 0.5;
            let a = [
                si.p0[0] + ui[0] * s_min + perp_i[0] * shift,
                si.p0[1] + ui[1] * s_min + perp_i[1] * shift,
            ];
            let b = [
                si.p0[0] + ui[0] * s_max + perp_i[0] * shift,
                si.p0[1] + ui[1] * s_max + perp_i[1] * shift,
            ];
            let (a_snapped, b_snapped, angle_deg) = snap_micro_jitter(a, b);
            let height_m = (si.z_max.max(sj.z_max) - si.z_min.min(sj.z_min)).max(0.5);
            let base_off = si.z_min.min(sj.z_min) - storey.elevation_m;
            let wid = format!("wall-{}", wall_start_idx + walls.len() + 1);
            let f_src = faces[si.face_idx];
            let thick = (best_thick * 1000.0).round() / 1000.0;
            let is_external = thick >= 0.19;
            let role = if is_external {
                "exterior_wall"
            } else {
                "partition"
            };
            let w_local_idx = walls.len();
            walls.push(Wall {
                id: wid,
                name: format!("קיר {:.0} ס\"מ", thick * 100.0),
                storey_id: storey.id.clone(),
                line_xy: vec![a_snapped, b_snapped],
                thickness_m: thick,
                base_offset_m: (base_off * 1000.0).round() / 1000.0,
                height_m: (height_m * 1000.0).round() / 1000.0,
                angle_deg,
                is_external,
                structural_role: role.to_string(),
                material_id: f_src.front_material_id.clone(),
                layer_id: f_src.layer_id.clone(),
            });
            face_to_wall.insert(si.face_idx, w_local_idx);
            face_to_wall.insert(sj.face_idx, w_local_idx);
        }
    }

    // Emit single-skin shell walls for remaining long/tall unpaired vertical faces
    // that do not duplicate an already-emitted wall within 0.65 m and 10 degrees.
    let dedup_cos = SINGLE_SKIN_DEDUP_ANGLE_DEG.to_radians().cos();
    for (i, seg) in segments.iter().enumerate() {
        if used[i]
            || seg.length < SINGLE_SKIN_MIN_LENGTH_M
            || (seg.z_max - seg.z_min) < SINGLE_SKIN_MIN_HEIGHT_M
        {
            continue;
        }
        let u_seg = [
            (seg.p1[0] - seg.p0[0]) / seg.length,
            (seg.p1[1] - seg.p0[1]) / seg.length,
        ];
        let seg_mid = [(seg.p0[0] + seg.p1[0]) * 0.5, (seg.p0[1] + seg.p1[1]) * 0.5];
        let duplicates_existing = walls.iter().any(|w| {
            if w.line_xy.len() < 2 {
                return false;
            }
            let wa = w.line_xy[0];
            let wb = w.line_xy[1];
            let wdx = wb[0] - wa[0];
            let wdy = wb[1] - wa[1];
            let wlen = wdx.hypot(wdy);
            if wlen < 1e-6 {
                return false;
            }
            let u_w = [wdx / wlen, wdy / wlen];
            let parallel_dot = (u_seg[0] * u_w[0] + u_seg[1] * u_w[1]).abs();
            if parallel_dot < dedup_cos {
                return false;
            }
            let t = (((seg_mid[0] - wa[0]) * wdx + (seg_mid[1] - wa[1]) * wdy) / (wlen * wlen))
                .clamp(0.0, 1.0);
            let proj = [wa[0] + t * wdx, wa[1] + t * wdy];
            (seg_mid[0] - proj[0]).hypot(seg_mid[1] - proj[1]) <= SINGLE_SKIN_DEDUP_DIST_M
        });
        if duplicates_existing {
            continue;
        }

        used[i] = true;
        let (a_snapped, b_snapped, angle_deg) = snap_micro_jitter(seg.p0, seg.p1);
        let height_m = (seg.z_max - seg.z_min).max(0.5);
        let base_off = seg.z_min - storey.elevation_m;
        let wid = format!("wall-{}", wall_start_idx + walls.len() + 1);
        let f_src = faces[seg.face_idx];
        let w_local_idx = walls.len();
        walls.push(Wall {
            id: wid,
            name: format!("קיר {:.0} ס\"מ", SINGLE_SKIN_THICKNESS_M * 100.0),
            storey_id: storey.id.clone(),
            line_xy: vec![a_snapped, b_snapped],
            thickness_m: SINGLE_SKIN_THICKNESS_M,
            base_offset_m: (base_off * 1000.0).round() / 1000.0,
            height_m: (height_m * 1000.0).round() / 1000.0,
            angle_deg,
            is_external: true,
            structural_role: "exterior_wall".to_string(),
            material_id: f_src.front_material_id.clone(),
            layer_id: f_src.layer_id.clone(),
        });
        face_to_wall.insert(seg.face_idx, w_local_idx);
    }

    // Extract hosted openings from inner hole loops on paired wall faces (deduplicating front/back).
    let mut seen_openings: Vec<(usize, f64, f64)> = Vec::new();
    for (&face_idx, &w_local_idx) in &face_to_wall {
        let face = faces[face_idx];
        let wall = &walls[w_local_idx];
        let wp0 = wall.line_xy[0];
        let wp1 = wall.line_xy[1];
        let wdx = wp1[0] - wp0[0];
        let wdy = wp1[1] - wp0[1];
        let wlen = (wdx * wdx + wdy * wdy).sqrt().max(1e-6);
        let wu = [wdx / wlen, wdy / wlen];

        for hole in &face.inner_rings {
            if hole.len() < 3 {
                continue;
            }
            let z_min = hole.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
            let z_max = hole.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
            let t_vals: Vec<f64> = hole
                .iter()
                .map(|p| (p[0] - wp0[0]) * wu[0] + (p[1] - wp0[1]) * wu[1])
                .collect();
            let t_min = t_vals.iter().copied().fold(f64::INFINITY, f64::min);
            let t_max = t_vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let width_m = (t_max - t_min).max(0.1);
            let height_m = (z_max - z_min).max(0.1);
            let sill_m = (z_min - storey.elevation_m).max(0.0);
            let offset_m = (t_min + t_max) * 0.5;
            if offset_m < -0.05 || offset_m > wlen + 0.05 {
                continue;
            }
            let offset_m = offset_m.clamp(0.0, wlen);

            // Skip matching hole from the opposite parallel face of the same wall.
            let dup = seen_openings.iter().any(|&(wi, off, w)| {
                wi == w_local_idx && (off - offset_m).abs() < 0.25 && (w - width_m).abs() < 0.20
            });
            if dup {
                continue;
            }
            seen_openings.push((w_local_idx, offset_m, width_m));

            let kind = if sill_m < 0.15 && height_m >= 1.80 {
                "door"
            } else if sill_m >= 0.40 {
                "window"
            } else {
                "void"
            };
            let pos = [wp0[0] + wu[0] * offset_m, wp0[1] + wu[1] * offset_m];
            let oid = format!("op-{}", opening_start_idx + openings.len() + 1);
            openings.push(Opening {
                id: oid,
                name: match kind {
                    "door" => "דלת".to_string(),
                    "window" => "חלון".to_string(),
                    _ => "פתח".to_string(),
                },
                kind: kind.to_string(),
                storey_id: storey.id.clone(),
                host_id: wall.id.clone(),
                position_xy: pos,
                offset_m: (offset_m * 1000.0).round() / 1000.0,
                width_m: (width_m * 1000.0).round() / 1000.0,
                height_m: (height_m * 1000.0).round() / 1000.0,
                sill_m: (sill_m * 1000.0).round() / 1000.0,
                rotation_rad: wall.angle_deg.to_radians(),
            });
        }
    }

    (walls, openings)
}

/// Preserve true non-Manhattan angles; snap only `< 0.23°` micro-jitter to the
/// nearest cardinal axis (`0°`, `90°`, `180°`, `270°`).
fn snap_micro_jitter(a: [f64; 2], b: [f64; 2]) -> ([f64; 2], [f64; 2], f64) {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-6 {
        return (a, b, 0.0);
    }
    let raw_deg = dy.atan2(dx).to_degrees();
    let norm_deg = if raw_deg < 0.0 {
        raw_deg + 360.0
    } else {
        raw_deg
    };
    for &cardinal in &[0.0f64, 90.0, 180.0, 270.0, 360.0] {
        if (norm_deg - cardinal).abs() < CARDINAL_JITTER_DEG {
            let snap_deg = if (cardinal - 360.0).abs() < 1e-6 {
                0.0
            } else {
                cardinal
            };
            let rad = snap_deg.to_radians();
            let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
            let half = len * 0.5;
            let a2 = [mid[0] - rad.cos() * half, mid[1] - rad.sin() * half];
            let b2 = [mid[0] + rad.cos() * half, mid[1] + rad.sin() * half];
            return (a2, b2, snap_deg);
        }
    }
    (a, b, (norm_deg * 1000.0).round() / 1000.0)
}

fn intersect_ring_with_plane_z(ring: &[[f64; 3]], z: f64) -> Option<([f64; 2], [f64; 2])> {
    let mut hits: Vec<[f64; 2]> = Vec::new();
    let n = ring.len();
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let da = a[2] - z;
        let db = b[2] - z;
        if da.abs() < 1e-6 && db.abs() < 1e-6 {
            hits.push([a[0], a[1]]);
            hits.push([b[0], b[1]]);
        } else if (da <= 0.0 && db >= 0.0) || (db <= 0.0 && da >= 0.0) {
            let denom = b[2] - a[2];
            if denom.abs() > 1e-9 {
                let t = (z - a[2]) / denom;
                if (-1e-6..=1.0 + 1e-6).contains(&t) {
                    hits.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
                }
            }
        }
    }
    if hits.len() < 2 {
        return None;
    }
    // Select the two farthest intersection points along the horizontal cut line.
    let mut best_d2 = -1.0;
    let mut best_pair = (hits[0], hits[1]);
    for i in 0..hits.len() {
        for j in (i + 1)..hits.len() {
            let d2 = (hits[j][0] - hits[i][0]).powi(2) + (hits[j][1] - hits[i][1]).powi(2);
            if d2 > best_d2 {
                best_d2 = d2;
                best_pair = (hits[i], hits[j]);
            }
        }
    }
    (best_d2 > 1e-4).then_some(best_pair)
}

fn find_nearest_wall(
    walls: &[Wall],
    storey_id: &str,
    pos: [f64; 2],
    max_dist: f64,
) -> Option<(String, [f64; 2], f64, f64)> {
    let mut best: Option<(f64, String, [f64; 2], f64, f64)> = None;
    for w in walls {
        if w.storey_id != storey_id || w.line_xy.len() < 2 {
            continue;
        }
        let a = w.line_xy[0];
        let b = w.line_xy[1];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let t = (((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / (len * len)).clamp(0.0, 1.0);
        let proj = [a[0] + t * dx, a[1] + t * dy];
        let d = ((pos[0] - proj[0]).powi(2) + (pos[1] - proj[1]).powi(2)).sqrt();
        if d <= max_dist && best.as_ref().is_none_or(|b| d < b.0) {
            best = Some((d, w.id.clone(), proj, t * len, w.angle_deg));
        }
    }
    best.map(|(_, id, proj, off, ang)| (id, proj, off, ang))
}

// ============================================================================
// Slabs, Roofs, Step-detected Stairs, and Spaces
// ============================================================================

fn min_oriented_width_xy(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let elen = (dx * dx + dy * dy).sqrt();
        if elen < 1e-6 {
            continue;
        }
        let nx = -dy / elen;
        let ny = dx / elen;
        let mut p_min = f64::INFINITY;
        let mut p_max = f64::NEG_INFINITY;
        for p in poly {
            let d = (p[0] - a[0]) * nx + (p[1] - a[1]) * ny;
            p_min = p_min.min(d);
            p_max = p_max.max(d);
        }
        best = best.min(p_max - p_min);
    }
    if best.is_finite() {
        best
    } else {
        0.0
    }
}

fn extract_slabs_and_roofs(faces: &[&WorldFace], storeys: &[Storey]) -> (Vec<Slab>, Vec<Roof>) {
    let mut slabs = Vec::new();
    let mut roofs = Vec::new();
    let max_wall_z = faces
        .iter()
        .filter(|f| f.normal[2].abs() < 0.25)
        .flat_map(|f| f.outer_ring.iter().map(|p| p[2]))
        .fold(f64::NEG_INFINITY, f64::max);

    for f in faces {
        let area = ring_area_xy(&f.outer_ring);
        if area < 1.5 {
            continue;
        }
        let z_avg = f.outer_ring.iter().map(|p| p[2]).sum::<f64>() / f.outer_ring.len() as f64;
        let nz = f.normal[2].abs();
        let poly_xy: Vec<[f64; 2]> = f.outer_ring.iter().map(|p| [p[0], p[1]]).collect();
        let holes_xy: Vec<Vec<[f64; 2]>> = f
            .inner_rings
            .iter()
            .map(|r| r.iter().map(|p| [p[0], p[1]]).collect())
            .collect();
        let sid = assign_storey_id(storeys, z_avg).to_string();

        // Sloped roof face (pitch > 8° and <= 65°)
        if (0.42..=0.985).contains(&nz) && f.normal[2] > 0.0 {
            let pitch_deg = nz.acos().to_degrees();
            roofs.push(Roof {
                id: format!("roof-{}", roofs.len() + 1),
                name: "גג משופע".to_string(),
                storey_id: sid,
                polygon_xy: poly_xy,
                thickness_m: 0.25,
                elevation_m: (z_avg * 1000.0).round() / 1000.0,
                pitch_deg: (pitch_deg * 100.0).round() / 100.0,
                material_id: f.front_material_id.clone(),
            });
            continue;
        }

        // Flat upward-facing slab or flat roof
        if nz > 0.92 && f.normal[2] >= 0.0 {
            let min_span_xy = min_oriented_width_xy(&poly_xy);
            // Ignore narrow horizontal wall top/bottom cap strips (e.g. 8 m x 0.20 m = 1.6 m²).
            if area < 3.0 || min_span_xy < 0.65 {
                continue;
            }
            let is_top_roof = max_wall_z.is_finite()
                && z_avg >= max_wall_z - 0.15
                && z_avg >= storeys.last().map(|s| s.elevation_m).unwrap_or(0.0) + 1.8;
            if is_top_roof
                || f.layer_id
                    .as_deref()
                    .is_some_and(|l| l.to_lowercase().contains("roof") || l.contains("גג"))
            {
                roofs.push(Roof {
                    id: format!("roof-{}", roofs.len() + 1),
                    name: "גג".to_string(),
                    storey_id: sid,
                    polygon_xy: poly_xy,
                    thickness_m: 0.25,
                    elevation_m: (z_avg * 1000.0).round() / 1000.0,
                    pitch_deg: 0.0,
                    material_id: f.front_material_id.clone(),
                });
            } else {
                let elev = storey_elevation(storeys, &sid);
                slabs.push(Slab {
                    id: format!("slab-{}", slabs.len() + 1),
                    name: format!("רצפה {sid}"),
                    kind: "floor".to_string(),
                    storey_id: sid,
                    polygon_xy: poly_xy,
                    holes_xy,
                    thickness_m: 0.20,
                    elevation_offset_m: ((z_avg - elev) * 1000.0).round() / 1000.0,
                    material_id: f.front_material_id.clone(),
                });
            }
        }
    }

    (slabs, roofs)
}

struct CompOpening {
    kind: String,
    name: String,
    pos: [f64; 2],
    width_m: f64,
    height_m: f64,
    sill_m: f64,
    storey_id: String,
}

struct TreadFace {
    z: f64,
    min_xy: [f64; 2],
    max_xy: [f64; 2],
    depth: f64,
    width: f64,
}

fn detect_step_stairs(faces: &[&WorldFace], storeys: &[Storey]) -> Vec<Stair> {
    // Cluster narrow horizontal tread faces (area 0.18..1.2 m²) spaced vertically by 0.13..0.22 m.
    let mut treads: Vec<TreadFace> = Vec::new();
    for f in faces {
        if f.normal[2] < 0.95 {
            continue;
        }
        let area = ring_area_xy(&f.outer_ring);
        if !(0.15..=1.2).contains(&area) {
            continue;
        }
        let (bmin, bmax) = ring_bbox(&f.outer_ring);
        let dx = bmax[0] - bmin[0];
        let dy = bmax[1] - bmin[1];
        let min_d = dx.min(dy);
        let max_d = dx.max(dy);
        if !(0.20..=0.40).contains(&min_d) || !(0.60..=2.20).contains(&max_d) {
            continue;
        }
        let z = (bmin[2] + bmax[2]) * 0.5;
        treads.push(TreadFace {
            z,
            min_xy: [bmin[0], bmin[1]],
            max_xy: [bmax[0], bmax[1]],
            depth: min_d,
            width: max_d,
        });
    }
    if treads.len() < 4 {
        return Vec::new();
    }
    treads.sort_by(|a, b| a.z.partial_cmp(&b.z).unwrap_or(std::cmp::Ordering::Equal));
    let mut run = vec![&treads[0]];
    let mut out = Vec::new();
    for t in treads.iter().skip(1) {
        let dz = t.z - run.last().unwrap().z;
        if (0.12..=0.23).contains(&dz) {
            run.push(t);
        } else {
            if run.len() >= 4 {
                out.push(build_stair_from_run(&run, storeys, out.len() + 1));
            }
            run = vec![t];
        }
    }
    if run.len() >= 4 {
        out.push(build_stair_from_run(&run, storeys, out.len() + 1));
    }
    out
}

fn build_stair_from_run(run: &[&TreadFace], storeys: &[Storey], idx: usize) -> Stair {
    let x0 = run
        .iter()
        .map(|t| t.min_xy[0])
        .fold(f64::INFINITY, f64::min);
    let y0 = run
        .iter()
        .map(|t| t.min_xy[1])
        .fold(f64::INFINITY, f64::min);
    let x1 = run
        .iter()
        .map(|t| t.max_xy[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let y1 = run
        .iter()
        .map(|t| t.max_xy[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let z0 = run.first().unwrap().z;
    let z1 = run.last().unwrap().z;
    let risers = run.len() as u32;
    let height_m = (z1 - z0).max(0.5);
    let width_m = run.iter().map(|t| t.width).sum::<f64>() / run.len() as f64;
    let tread_depth_m = run.iter().map(|t| t.depth).sum::<f64>() / run.len() as f64;
    let line_xy = if (x1 - x0) >= (y1 - y0) {
        vec![[x0, (y0 + y1) * 0.5], [x1, (y0 + y1) * 0.5]]
    } else {
        vec![[(x0 + x1) * 0.5, y0], [(x0 + x1) * 0.5, y1]]
    };
    Stair {
        id: format!("stair-{idx}"),
        name: format!("גרם מדרגות {idx}"),
        storey_id: assign_storey_id(storeys, z0).to_string(),
        line_xy,
        polygon_xy: rect_poly(x0, y0, x1, y1),
        riser_count: risers,
        riser_height_m: height_m / risers as f64,
        tread_depth_m,
        width_m,
        height_m,
    }
}

fn extract_spaces(slabs: &[Slab], scene: &SkpScene, storeys: &[Storey]) -> Vec<Space> {
    let mut spaces = Vec::new();
    for (idx, slab) in slabs.iter().enumerate() {
        let area = signed_area_2d(&slab.polygon_xy).abs();
        if area < 1.5 {
            continue;
        }
        // Check if any 3D room text sits inside this slab on the same storey.
        let label = scene
            .texts
            .iter()
            .find(|t| {
                let st_match = assign_storey_id(storeys, t.position[2]) == slab.storey_id;
                st_match && point_in_polygon_2d([t.position[0], t.position[1]], &slab.polygon_xy)
            })
            .map(|t| t.text.clone())
            .unwrap_or_else(|| format!("חלל {}", idx + 1));
        let use_kind = classify_space_use(&label);
        let f2f = storeys
            .iter()
            .find(|s| s.id == slab.storey_id)
            .map(|s| s.floor_to_floor_m)
            .unwrap_or(2.8);
        spaces.push(Space {
            id: format!("space-{}", spaces.len() + 1),
            name: label,
            storey_id: slab.storey_id.clone(),
            polygon_xy: slab.polygon_xy.clone(),
            area_sqm: (area * 100.0).round() / 100.0,
            height_m: f2f,
            use_kind: use_kind.to_string(),
        });
    }
    spaces
}

fn classify_space_use(label: &str) -> &'static str {
    let norm = crate::normalize_hebrew_skp_text(label);
    let low = norm.to_lowercase();
    if low.contains("מבואת ממ") || low.contains("מבואה ממ") {
        "corridor"
    } else if is_israeli_shelter_hint(&low) {
        "shelter"
    } else if low.contains("מרפסת שירות")
        || low.contains("מסתור כביסה")
        || low.contains("חדר כביסה")
        || low.contains("חדר מכונות")
        || low.contains("חדר חשמל")
    {
        "service"
    } else if low.contains("מרפסת")
        || low.contains("גזוזטרה")
        || low.contains("balcony")
        || low.contains("terrace")
        || low.contains("חצר")
    {
        "balcony"
    } else if low.contains("מטבח") || low.contains("kitchen") {
        "kitchen"
    } else if low.contains("חדר רטוב")
        || low.contains("אמבט")
        || low.contains("מקלח")
        || low.contains("שירותים")
        || low.contains("bath")
        || low.contains("toilet")
        || low.contains("wc")
    {
        "bathroom"
    } else if low.contains("מבואה")
        || low.contains("מסדרון")
        || low.contains("פרוזדור")
        || low.contains("לובי")
        || low.contains("corridor")
        || low.contains("hall")
    {
        "corridor"
    } else if low.contains("פיר") || low.contains("shaft") {
        "shaft"
    } else if low.contains("חדר מדרגות") || low.contains("stair") {
        "stair"
    } else if low.contains("מחסן") || low.contains("מזווה") || low.contains("storage") {
        "storage"
    } else {
        "habitable"
    }
}

fn is_israeli_shelter_hint(low: &str) -> bool {
    if low.contains("מבואת ממ") || low.contains("מבואה ממ") {
        return false;
    }
    low.contains("ממ\"ד")
        || low.contains("ממ״ד")
        || low.contains("ממד")
        || low.contains("ממ\"ק")
        || low.contains("ממ״ק")
        || low.contains("ממק")
        || low.contains("ממ\"מ")
        || low.contains("ממ״מ")
        || low.contains("מממ")
        || low.contains("מקלט")
        || low.contains("מרחב מוגן")
        || low.contains("mamad")
        || low.contains("mamak")
        || low.contains("shelter")
}

// ============================================================================
// Specific Hebrew/English fixture, opening, stair, and railing classification
// ============================================================================

fn classify_opening(hint: &str) -> Option<&'static str> {
    let low = crate::normalize_hebrew_skp_text(hint).to_lowercase();
    if low.contains("door") || low.contains("דלת") || low.contains("דלת הדף") {
        Some("door")
    } else if low.contains("window") || low.contains("חלון") || low.contains("חלון הדף")
    {
        Some("window")
    } else {
        None
    }
}

fn is_stair_hint(hint: &str) -> bool {
    let low = hint.to_lowercase();
    low.contains("stair") || low.contains("מדרג")
}

fn is_railing_hint(hint: &str) -> bool {
    let low = hint.to_lowercase();
    low.contains("railing") || low.contains("handrail") || low.contains("מעקה")
}

/// Classify a component/definition/layer name into a specific fixture kind
/// matching English and Hebrew names. Avoids returning generic `"furniture"`
/// whenever a specific category is identifiable.
pub fn classify_fixture_kind(hint: &str) -> Option<&'static str> {
    let low = hint.to_lowercase();
    if low.contains("bed_double")
        || low.contains("double bed")
        || low.contains("queen bed")
        || low.contains("king bed")
        || low.contains("מיטה זוגית")
        || low.contains("מיטת הורים")
    {
        Some("bed_double")
    } else if low.contains("bed_single")
        || low.contains("single bed")
        || low.contains("twin bed")
        || low.contains("מיטה יחידה")
        || low.contains("מיטת יחיד")
        || low.contains("מיטת נוער")
        || low.contains("מיטה")
        || low.contains("bed")
    {
        Some("bed_single")
    } else if low.contains("sofa")
        || low.contains("couch")
        || low.contains("armchair")
        || low.contains("ספה")
        || low.contains("כורסה")
    {
        Some("sofa")
    } else if low.contains("toilet")
        || low.contains("wc")
        || low.contains("אסלה")
        || low.contains("שירותים")
    {
        Some("toilet")
    } else if low.contains("shower") || low.contains("מקלחון") || low.contains("מקלחת") {
        Some("shower")
    } else if low.contains("bath") || low.contains("tub") || low.contains("אמבטיה") {
        Some("bath")
    } else if low.contains("sink")
        || low.contains("basin")
        || low.contains("lavatory")
        || low.contains("כיור")
    {
        Some("sink")
    } else if low.contains("kitchen_counter")
        || low.contains("kitchen counter")
        || low.contains("countertop")
        || low.contains("kitchen island")
        || low.contains("שיש מטבח")
        || low.contains("דלפק מטבח")
        || low.contains("מטבח")
        || low.contains("kitchen")
    {
        Some("kitchen_counter")
    } else if low.contains("dining_table")
        || low.contains("dining table")
        || low.contains("שולחן אוכל")
        || low.contains("פינת אוכל")
    {
        Some("dining_table")
    } else if low.contains("coffee_table")
        || low.contains("coffee table")
        || low.contains("שולחן קפה")
        || low.contains("שולחן סלון")
    {
        Some("coffee_table")
    } else if low.contains("wardrobe")
        || low.contains("closet")
        || low.contains("cabinet")
        || low.contains("ארון בגדים")
        || low.contains("ארון")
    {
        Some("wardrobe")
    } else if low.contains("washer")
        || low.contains("washing machine")
        || low.contains("dryer")
        || low.contains("מכונת כביסה")
        || low.contains("מייבש")
    {
        Some("washer")
    } else if low.contains("television")
        || low.contains("tv")
        || low.contains("טלוויזיה")
        || low.contains("מסך")
    {
        Some("tv")
    } else if low.contains("elevator") || low.contains("lift") || low.contains("מעלית") {
        Some("elevator")
    } else if low.contains("column") || low.contains("pillar") || low.contains("עמוד") {
        Some("column")
    } else if low.contains("beam") || low.contains("קורה") {
        Some("beam")
    } else if low.contains("table") || low.contains("שולחן") {
        Some("dining_table")
    } else {
        None
    }
}

// ============================================================================
// FreeShape FaceSet preservation
// ============================================================================

fn build_free_shapes(world_faces: &[WorldFace], storeys: &[Storey]) -> Vec<FreeShape> {
    world_faces
        .iter()
        .map(|f| {
            let z_avg =
                f.outer_ring.iter().map(|p| p[2]).sum::<f64>() / f.outer_ring.len().max(1) as f64;
            let normals = vec![f.normal; f.vertices.len()];
            FreeShape {
                id: f.id.clone(),
                name: if !f.instance_name.is_empty() {
                    f.instance_name.clone()
                } else if !f.definition_name.is_empty() {
                    f.definition_name.clone()
                } else {
                    f.id.clone()
                },
                kind: "face_set".to_string(),
                storey_id: Some(assign_storey_id(storeys, z_avg).to_string()),
                layer_id: f.layer_id.clone(),
                front_material_id: f.front_material_id.clone(),
                back_material_id: f.back_material_id.clone(),
                mirrored: f.mirrored,
                positions: f.vertices.clone(),
                normals,
                indices: f.indices.clone(),
                edges: f.edges.clone(),
            }
        })
        .collect()
}

// ============================================================================
// Geometry utilities
// ============================================================================

fn group_faces_by_instance<'a>(faces: &'a [WorldFace]) -> BTreeMap<String, Vec<&'a WorldFace>> {
    let mut map: BTreeMap<String, Vec<&'a WorldFace>> = BTreeMap::new();
    for f in faces {
        if f.component_path != "root" {
            map.entry(f.component_path.clone()).or_default().push(f);
        }
    }
    map
}

fn faces_bbox(faces: &[&WorldFace]) -> ([f64; 3], [f64; 3]) {
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for f in faces {
        for p in &f.outer_ring {
            for k in 0..3 {
                mn[k] = mn[k].min(p[k]);
                mx[k] = mx[k].max(p[k]);
            }
        }
    }
    (mn, mx)
}

fn ring_bbox(ring: &[[f64; 3]]) -> ([f64; 3], [f64; 3]) {
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for p in ring {
        for k in 0..3 {
            mn[k] = mn[k].min(p[k]);
            mx[k] = mx[k].max(p[k]);
        }
    }
    (mn, mx)
}

fn ring_area_xy(ring: &[[f64; 3]]) -> f64 {
    let poly: Vec<[f64; 2]> = ring.iter().map(|p| [p[0], p[1]]).collect();
    signed_area_2d(&poly).abs()
}

fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<[f64; 2]> {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn display_name(face: &WorldFace) -> String {
    if !face.instance_name.is_empty() {
        face.instance_name.clone()
    } else if !face.definition_name.is_empty() {
        face.definition_name.clone()
    } else {
        face.id.clone()
    }
}

#[allow(clippy::too_many_arguments)]
fn count_orphaned_storeys(
    storey_ids: &HashSet<&str>,
    walls: &[Wall],
    openings: &[Opening],
    slabs: &[Slab],
    roofs: &[Roof],
    stairs: &[Stair],
    railings: &[Railing],
    fixtures: &[Fixture],
    spaces: &[Space],
    spots: &[SpotElevation],
) -> usize {
    walls
        .iter()
        .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
        .count()
        + openings
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + slabs
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + roofs
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + stairs
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + railings
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + fixtures
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + spaces
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
        + spots
            .iter()
            .filter(|e| !storey_ids.contains(e.storey_id.as_str()))
            .count()
}
