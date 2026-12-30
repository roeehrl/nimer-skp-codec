//! Topological B-Rep geometry operations: column-major 4×4 matrix math with
//! homogeneous `m[15]` scale division, mirrored winding inversion (`det < 0`),
//! orthonormal face-plane projection, multi-hole polygon bridging, ear-clipping
//! triangulation, and nested component tree flattening.

use std::collections::HashMap;

use crate::model::{
    identity_mat4, CComponentDefinition, CFace, CLoop, EntitySet, SkpScene, WorldEdge, WorldFace,
};

const MAX_TRAVERSAL_DEPTH: usize = 64;
const EPS: f64 = 1e-9;

// ============================================================================
// Vector helpers
// ============================================================================

#[inline]
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn len3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

#[inline]
pub fn normalize3(a: [f64; 3]) -> [f64; 3] {
    let l = len3(a);
    if l > EPS {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

#[inline]
pub fn neg3(a: [f64; 3]) -> [f64; 3] {
    [-a[0], -a[1], -a[2]]
}

// ============================================================================
// Column-major 4×4 matrix math
// ============================================================================

/// Multiply two column-major 4×4 matrices (`a * b`).
pub fn mat4_mul(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut out = [0.0f64; 16];
    for col in 0..4 {
        for row in 0..4 {
            let mut sum = 0.0;
            for k in 0..4 {
                sum += a[k * 4 + row] * b[col * 4 + k];
            }
            out[col * 4 + row] = sum;
        }
    }
    out
}

/// Transform a 3D point by a column-major 4×4 matrix, dividing by the
/// homogeneous `w` component (which captures `m[15]` scale divisors).
pub fn mat4_transform_point(m: &[f64; 16], p: [f64; 3]) -> [f64; 3] {
    let x = m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12];
    let y = m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13];
    let z = m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14];
    let w = m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15];
    if w.abs() > EPS {
        [x / w, y / w, z / w]
    } else {
        [x, y, z]
    }
}

/// Compute the effective 3×3 determinant of a column-major 4×4 affine matrix,
/// accounting for the homogeneous `m[15]` scale divisor (`L_eff = L / m[15]`).
pub fn mat4_det3x3(m: &[f64; 16]) -> f64 {
    let raw = m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2])
        + m[8] * (m[1] * m[6] - m[5] * m[2]);
    let w = m[15];
    if w.abs() > EPS {
        raw / (w * w * w)
    } else {
        raw
    }
}

/// Transform a surface normal by the inverse-transpose of the 3×3 linear block.
/// When the effective determinant is negative (mirrored instance), the normal
/// is negated to stay aligned with the flipped triangle winding.
pub fn mat4_transform_normal(m: &[f64; 16], n: [f64; 3]) -> [f64; 3] {
    let det = m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2])
        + m[8] * (m[1] * m[6] - m[5] * m[2]);
    if det.abs() <= 1e-18 {
        return normalize3(n);
    }
    let inv_t = [
        (m[5] * m[10] - m[6] * m[9]) / det,
        -(m[4] * m[10] - m[6] * m[8]) / det,
        (m[4] * m[9] - m[5] * m[8]) / det,
        -(m[1] * m[10] - m[2] * m[9]) / det,
        (m[0] * m[10] - m[2] * m[8]) / det,
        -(m[0] * m[9] - m[1] * m[8]) / det,
        (m[1] * m[6] - m[2] * m[5]) / det,
        -(m[0] * m[6] - m[2] * m[4]) / det,
        (m[0] * m[5] - m[1] * m[4]) / det,
    ];
    let tx = inv_t[0] * n[0] + inv_t[1] * n[1] + inv_t[2] * n[2];
    let ty = inv_t[3] * n[0] + inv_t[4] * n[1] + inv_t[5] * n[2];
    let tz = inv_t[6] * n[0] + inv_t[7] * n[1] + inv_t[8] * n[2];
    let mut out = normalize3([tx, ty, tz]);
    if mat4_det3x3(m) < 0.0 {
        out = neg3(out);
    }
    out
}

// ============================================================================
// 2D polygon helpers & multi-hole triangulation
// ============================================================================

/// Compute Newell's polygon normal for a 3D ring.
pub fn newell_normal(pts: &[[f64; 3]]) -> [f64; 3] {
    if pts.len() < 3 {
        return [0.0, 0.0, 1.0];
    }
    let mut nx = 0.0;
    let mut ny = 0.0;
    let mut nz = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        nx += (a[1] - b[1]) * (a[2] + b[2]);
        ny += (a[2] - b[2]) * (a[0] + b[0]);
        nz += (a[0] - b[0]) * (a[1] + b[1]);
    }
    normalize3([nx, ny, nz])
}

/// Build a right-handed orthonormal basis `(u, v, n)` for a plane normal `n`.
pub fn orthonormal_basis(normal: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let n = normalize3(normal);
    let helper = if n[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = normalize3(cross3(helper, n));
    let v = normalize3(cross3(n, u));
    (u, v, n)
}

/// Signed area of a 2D polygon (positive = CCW, negative = CW).
pub fn signed_area_2d(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut acc = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        acc += a[0] * b[1] - b[0] * a[1];
    }
    acc * 0.5
}

/// 2D orientation predicate (`> 0` CCW, `< 0` CW, `0` collinear).
#[inline]
pub fn orient2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Ray-casting point-in-polygon check in 2D.
pub fn point_in_polygon_2d(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = poly[i];
        let b = poly[j];
        if ((a[1] > p[1]) != (b[1] > p[1]))
            && (p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1] + 1e-18) + a[0])
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_in_triangle_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let o1 = orient2d(a, b, p);
    let o2 = orient2d(b, c, p);
    let o3 = orient2d(c, a, p);
    o1 >= -EPS && o2 >= -EPS && o3 >= -EPS
}

fn clean_ring_3d(pts: &[[f64; 3]]) -> Vec<[f64; 3]> {
    let mut out: Vec<[f64; 3]> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(&prev) = out.last() {
            if len3(sub3(p, prev)) < 1e-7 {
                continue;
            }
        }
        out.push(p);
    }
    while out.len() >= 2 && len3(sub3(out[0], *out.last().unwrap())) < 1e-7 {
        out.pop();
    }
    out
}

/// Bridge one CW inner hole loop into a CCW outer loop using the rightmost-vertex
/// horizontal ray visibility construction (Held / Eberly).
fn bridge_hole(
    outer_pts: &mut Vec<[f64; 2]>,
    outer_idx: &mut Vec<u32>,
    hole_pts: &[[f64; 2]],
    hole_idx: &[u32],
) {
    if hole_pts.len() < 3 || outer_pts.len() < 3 {
        return;
    }
    // 1. Find rightmost vertex `m` of the hole.
    let mut m_i = 0usize;
    for (i, p) in hole_pts.iter().enumerate().skip(1) {
        if p[0] > hole_pts[m_i][0]
            || ((p[0] - hole_pts[m_i][0]).abs() < EPS && p[1] > hole_pts[m_i][1])
        {
            m_i = i;
        }
    }
    let m = hole_pts[m_i];

    // 2. Shoot +x ray from `m` and find nearest intersection with outer edges.
    let mut best_x = f64::INFINITY;
    let mut best_edge = 0usize;
    let n = outer_pts.len();
    for i in 0..n {
        let a = outer_pts[i];
        let b = outer_pts[(i + 1) % n];
        if (a[1] <= m[1] && b[1] >= m[1]) || (b[1] <= m[1] && a[1] >= m[1]) {
            let dy = b[1] - a[1];
            let ix = if dy.abs() < 1e-12 {
                a[0].max(b[0])
            } else {
                a[0] + (m[1] - a[1]) * (b[0] - a[0]) / dy
            };
            if ix >= m[0] - EPS && ix < best_x {
                best_x = ix;
                best_edge = i;
            }
        }
    }

    // 3. Pick visible outer vertex `v` (endpoint of hit edge with larger x, or closest
    // reflex vertex strictly inside triangle (m, hit_pt, p)).
    let hit_pt = if best_x.is_finite() {
        [best_x, m[1]]
    } else {
        outer_pts[0]
    };
    let a_i = best_edge;
    let b_i = (best_edge + 1) % n;
    let mut vis_i = if outer_pts[a_i][0] >= outer_pts[b_i][0] {
        a_i
    } else {
        b_i
    };
    let p_init = outer_pts[vis_i];

    // Refine using reflex vertices inside triangle (m, hit_pt, p_init).
    let (ta, tb, tc) = if orient2d(m, hit_pt, p_init) >= 0.0 {
        (m, hit_pt, p_init)
    } else {
        (m, p_init, hit_pt)
    };
    let mut best_angle = f64::INFINITY;
    for i in 0..n {
        if i == vis_i {
            continue;
        }
        let cand = outer_pts[i];
        if cand[0] < m[0] - EPS {
            continue;
        }
        let prev = outer_pts[(i + n - 1) % n];
        let next = outer_pts[(i + 1) % n];
        let is_reflex = orient2d(prev, cand, next) < 0.0;
        if is_reflex && point_in_triangle_2d(cand, ta, tb, tc) {
            let ang = (cand[1] - m[1]).abs().atan2((cand[0] - m[0]).max(1e-12));
            if ang < best_angle {
                best_angle = ang;
                vis_i = i;
            }
        }
    }

    // 4. Splice hole ring into outer ring: ... -> outer[vis_i] -> hole[m_i..m_i] -> hole[m_i] -> outer[vis_i] -> ...
    let mut new_pts = Vec::with_capacity(outer_pts.len() + hole_pts.len() + 2);
    let mut new_idx = Vec::with_capacity(outer_idx.len() + hole_idx.len() + 2);

    for i in 0..=vis_i {
        new_pts.push(outer_pts[i]);
        new_idx.push(outer_idx[i]);
    }
    for k in 0..hole_pts.len() {
        let hi = (m_i + k) % hole_pts.len();
        new_pts.push(hole_pts[hi]);
        new_idx.push(hole_idx[hi]);
    }
    new_pts.push(hole_pts[m_i]);
    new_idx.push(hole_idx[m_i]);
    for i in vis_i..outer_pts.len() {
        new_pts.push(outer_pts[i]);
        new_idx.push(outer_idx[i]);
    }

    *outer_pts = new_pts;
    *outer_idx = new_idx;
}

/// Triangulate a 3D planar face with an outer loop and zero or more inner hole loops.
/// Returns `(combined_world_vertices, triangle_indices)`.
/// If `flip_winding` is true (negative determinant transform), every emitted triangle
/// has `(a, b, c)` reversed to `(a, c, b)`.
pub fn triangulate_face(
    outer_3d: &[[f64; 3]],
    inners_3d: &[Vec<[f64; 3]>],
    plane_normal: [f64; 3],
    flip_winding: bool,
) -> (Vec<[f64; 3]>, Vec<u32>) {
    let outer = clean_ring_3d(outer_3d);
    if outer.len() < 3 {
        return (Vec::new(), Vec::new());
    }
    let (u, v, _n) = orthonormal_basis(plane_normal);
    let origin = outer[0];
    let project = |p: [f64; 3]| -> [f64; 2] {
        let d = sub3(p, origin);
        [dot3(d, u), dot3(d, v)]
    };

    let mut all_verts: Vec<[f64; 3]> = Vec::new();
    let mut outer_2d: Vec<[f64; 2]> = outer.iter().map(|&p| project(p)).collect();
    let mut outer_src = outer.clone();

    // Enforce CCW winding on outer ring.
    if signed_area_2d(&outer_2d) < 0.0 {
        outer_2d.reverse();
        outer_src.reverse();
    }
    let mut outer_idx: Vec<u32> = (0..outer_src.len() as u32).collect();
    all_verts.extend_from_slice(&outer_src);

    // Prepare inner holes: enforce CW winding and sort by descending max-u coordinate.
    struct HoleData {
        pts_2d: Vec<[f64; 2]>,
        indices: Vec<u32>,
        max_u: f64,
    }
    let mut holes: Vec<HoleData> = Vec::new();
    for inner_raw in inners_3d {
        let mut h_src = clean_ring_3d(inner_raw);
        if h_src.len() < 3 {
            continue;
        }
        let mut h_2d: Vec<[f64; 2]> = h_src.iter().map(|&p| project(p)).collect();
        if signed_area_2d(&h_2d) > 0.0 {
            h_2d.reverse();
            h_src.reverse();
        }
        let max_u = h_2d.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        let base = all_verts.len() as u32;
        all_verts.extend_from_slice(&h_src);
        let h_idx: Vec<u32> = (base..base + h_src.len() as u32).collect();
        holes.push(HoleData {
            pts_2d: h_2d,
            indices: h_idx,
            max_u,
        });
    }
    holes.sort_by(|a, b| {
        b.max_u
            .partial_cmp(&a.max_u)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for h in &holes {
        bridge_hole(&mut outer_2d, &mut outer_idx, &h.pts_2d, &h.indices);
    }

    // Ear-clipping on the merged simple polygon.
    let mut poly_pts = outer_2d;
    let mut poly_idx = outer_idx;
    let mut tris: Vec<u32> = Vec::with_capacity(poly_pts.len().saturating_sub(2) * 3);

    let max_iters = poly_pts.len() * poly_pts.len() + 16;
    let mut iters = 0usize;
    while poly_pts.len() > 3 && iters < max_iters {
        iters += 1;
        let m = poly_pts.len();
        let mut clipped = false;
        for i in 0..m {
            let prev = (i + m - 1) % m;
            let next = (i + 1) % m;
            let a = poly_pts[prev];
            let b = poly_pts[i];
            let c = poly_pts[next];
            if orient2d(a, b, c) <= EPS {
                continue;
            }
            let mut has_inside = false;
            for (j, &p) in poly_pts.iter().enumerate() {
                if j == prev || j == i || j == next {
                    continue;
                }
                // Skip coincident bridge duplicate vertices.
                if (p[0] - a[0]).abs() < EPS && (p[1] - a[1]).abs() < EPS {
                    continue;
                }
                if (p[0] - b[0]).abs() < EPS && (p[1] - b[1]).abs() < EPS {
                    continue;
                }
                if (p[0] - c[0]).abs() < EPS && (p[1] - c[1]).abs() < EPS {
                    continue;
                }
                if point_in_triangle_2d(p, a, b, c) {
                    has_inside = true;
                    break;
                }
            }
            if !has_inside {
                push_tri(
                    &mut tris,
                    poly_idx[prev],
                    poly_idx[i],
                    poly_idx[next],
                    flip_winding,
                );
                poly_pts.remove(i);
                poly_idx.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            // Relaxed pass: clip first non-degenerate ear even if near-collinear bridge vertex touches.
            for i in 0..m {
                let prev = (i + m - 1) % m;
                let next = (i + 1) % m;
                if orient2d(poly_pts[prev], poly_pts[i], poly_pts[next]) > 0.0 {
                    push_tri(
                        &mut tris,
                        poly_idx[prev],
                        poly_idx[i],
                        poly_idx[next],
                        flip_winding,
                    );
                    poly_pts.remove(i);
                    poly_idx.remove(i);
                    clipped = true;
                    break;
                }
            }
        }
        if !clipped {
            break;
        }
    }
    if poly_pts.len() == 3 && orient2d(poly_pts[0], poly_pts[1], poly_pts[2]).abs() > 1e-12 {
        push_tri(
            &mut tris,
            poly_idx[0],
            poly_idx[1],
            poly_idx[2],
            flip_winding,
        );
    }

    (all_verts, tris)
}

#[inline]
fn push_tri(out: &mut Vec<u32>, a: u32, b: u32, c: u32, flip: bool) {
    if flip {
        out.push(a);
        out.push(c);
        out.push(b);
    } else {
        out.push(a);
        out.push(b);
        out.push(c);
    }
}

// ============================================================================
// Scene graph flattening with nested component transforms
// ============================================================================

/// Statistics collected while flattening a `SkpScene`.
#[derive(Debug, Clone, Default)]
pub struct FlattenStats {
    pub instance_count: usize,
    pub mirrored_instance_count: usize,
    pub inner_hole_loop_count: usize,
    pub edge_count: usize,
    pub warnings: Vec<String>,
}

/// Resolve an ordered `CLoop` into 3D world-space vertices and associated edges,
/// rejecting stray off-plane or disconnected edges that can arise from classic
/// `CArchive` slot drift.
fn resolve_loop(
    cloop: &CLoop,
    plane: [f64; 4],
    verts: &HashMap<u32, [f64; 3]>,
    edges: &HashMap<u32, &crate::model::CEdge>,
    world_mat: &[f64; 16],
    inherited_layer: Option<&str>,
) -> (Vec<[f64; 3]>, Vec<WorldEdge>) {
    let pn_len = len3([plane[0], plane[1], plane[2]]);
    let has_unit_normal = (0.95..=1.05).contains(&pn_len);
    let mut local_segs: Vec<([f64; 3], [f64; 3], &crate::model::CEdge)> =
        Vec::with_capacity(cloop.edge_uses.len());
    for eu in &cloop.edge_uses {
        if let Some(edge) = edges.get(&eu.edge_id) {
            let (s_id, e_id) = if eu.reversed {
                (edge.end, edge.start)
            } else {
                (edge.start, edge.end)
            };
            if let (Some(&sp), Some(&ep)) = (verts.get(&s_id), verts.get(&e_id)) {
                local_segs.push((sp, ep, edge));
            }
        }
    }
    if local_segs.len() < 3 {
        return (Vec::new(), Vec::new());
    }
    // Reject stray off-plane edges (caused by classic CArchive slot drift) relative to the
    // loop's median plane offset so valid faces whose header stores `d = 0.0` are never dropped.
    let plane_d_med = if has_unit_normal {
        let mut ds: Vec<f64> = local_segs
            .iter()
            .flat_map(|(sp, ep, _)| {
                [
                    plane[0] * sp[0] + plane[1] * sp[1] + plane[2] * sp[2],
                    plane[0] * ep[0] + plane[1] * ep[1] + plane[2] * ep[2],
                ]
            })
            .collect();
        ds.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        Some(ds[ds.len() / 2])
    } else {
        None
    };

    let mut raw_segs: Vec<([f64; 3], [f64; 3], WorldEdge)> = Vec::with_capacity(local_segs.len());
    for (sp, ep, edge) in local_segs {
        if let Some(d_ref) = plane_d_med {
            let ds = (plane[0] * sp[0] + plane[1] * sp[1] + plane[2] * sp[2] - d_ref).abs();
            let de = (plane[0] * ep[0] + plane[1] * ep[1] + plane[2] * ep[2] - d_ref).abs();
            if ds > 0.08 || de > 0.08 {
                continue;
            }
        }
        let ws = mat4_transform_point(world_mat, sp);
        let we = mat4_transform_point(world_mat, ep);
        raw_segs.push((
            ws,
            we,
            WorldEdge {
                start: ws,
                end: we,
                soft: edge.soft,
                smooth: edge.smooth,
                hidden: edge.hidden,
                layer_id: edge
                    .layer_id
                    .clone()
                    .or_else(|| inherited_layer.map(str::to_string)),
            },
        ));
    }
    if raw_segs.len() < 3 {
        return (Vec::new(), Vec::new());
    }
    // Reject disconnected outlier segments jumping > 5 m away from the loop's median cluster.
    let mut xs: Vec<f64> = raw_segs.iter().map(|s| s.0[0]).collect();
    let mut ys: Vec<f64> = raw_segs.iter().map(|s| s.0[1]).collect();
    let mut zs: Vec<f64> = raw_segs.iter().map(|s| s.0[2]).collect();
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    ys.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let med = [xs[xs.len() / 2], ys[ys.len() / 2], zs[zs.len() / 2]];

    let n = raw_segs.len();
    let mut ring = Vec::with_capacity(n);
    let mut world_edges = Vec::with_capacity(n);
    for i in 0..n {
        let (ws, we, wedge) = &raw_segs[i];
        let prev_end = raw_segs[(i + n - 1) % n].1;
        let next_start = raw_segs[(i + 1) % n].0;
        let connected = len3(sub3(*ws, prev_end)) <= 0.05 || len3(sub3(*we, next_start)) <= 0.05;
        let far_from_med = len3(sub3(*ws, med)) > 5.0 || len3(sub3(*we, med)) > 5.0;
        if !connected && far_from_med {
            continue;
        }
        ring.push(*ws);
        world_edges.push(wedge.clone());
    }
    (ring, world_edges)
}

fn is_default_ref(r: Option<&str>) -> bool {
    match r {
        None => true,
        Some(s) => s.is_empty() || s == "Layer0" || s == "Untagged" || s == "default",
    }
}

/// Flatten all root entities and nested component/group instances into world-space
/// tessellated `WorldFace` records with full transform propagation, homogeneous
/// `m[15]` scaling, mirrored winding flip (`det < 0`), and layer/material inheritance.
pub fn flatten_scene(scene: &SkpScene) -> (Vec<WorldFace>, FlattenStats) {
    let defs: HashMap<&str, &CComponentDefinition> = scene
        .definitions
        .iter()
        .map(|d| (d.id.as_str(), d))
        .collect();
    let mut faces = Vec::new();
    let mut stats = FlattenStats::default();
    let id_mat = identity_mat4();
    let mut face_counter = 0u32;

    let mut stack_ids = Vec::new();
    flatten_entities(
        &scene.entities,
        &defs,
        &id_mat,
        None,
        None,
        "root",
        "",
        "",
        0,
        &mut stack_ids,
        &mut face_counter,
        &mut faces,
        &mut stats,
    );

    (faces, stats)
}

#[allow(clippy::too_many_arguments)]
fn flatten_entities<'a>(
    entity_set: &'a EntitySet,
    defs: &HashMap<&'a str, &'a CComponentDefinition>,
    world_mat: &[f64; 16],
    inherited_layer: Option<&str>,
    inherited_mat: Option<&str>,
    path: &str,
    definition_name: &str,
    instance_name: &str,
    depth: usize,
    active_defs: &mut Vec<&'a str>,
    face_counter: &mut u32,
    out_faces: &mut Vec<WorldFace>,
    stats: &mut FlattenStats,
) {
    if depth > MAX_TRAVERSAL_DEPTH {
        stats
            .warnings
            .push(format!("max component depth exceeded at {path}"));
        return;
    }

    let vert_map: HashMap<u32, [f64; 3]> =
        entity_set.vertices.iter().map(|v| (v.id, v.pos)).collect();
    let edge_map: HashMap<u32, &crate::model::CEdge> =
        entity_set.edges.iter().map(|e| (e.id, e)).collect();

    let det = mat4_det3x3(world_mat);
    let mirrored = det < 0.0;

    for face in &entity_set.faces {
        process_face(
            face,
            &vert_map,
            &edge_map,
            world_mat,
            mirrored,
            inherited_layer,
            inherited_mat,
            path,
            definition_name,
            instance_name,
            face_counter,
            out_faces,
            stats,
        );
    }

    for inst in &entity_set.instances {
        if inst.hidden {
            continue;
        }
        stats.instance_count += 1;
        let child_mat = mat4_mul(world_mat, &inst.transform);
        let child_det = mat4_det3x3(&child_mat);
        if child_det < 0.0 {
            stats.mirrored_instance_count += 1;
        }
        let child_layer = if is_default_ref(inst.layer_id.as_deref()) {
            inherited_layer
        } else {
            inst.layer_id.as_deref()
        };
        let child_material = if is_default_ref(inst.material_id.as_deref()) {
            inherited_mat
        } else {
            inst.material_id.as_deref()
        };
        if let Some(def) = defs.get(inst.definition_id.as_str()) {
            if active_defs.contains(&def.id.as_str()) {
                stats
                    .warnings
                    .push(format!("cyclic component reference skipped: {}", def.name));
                continue;
            }
            let child_path = format!("{path}/{}", inst.id);
            let combined_name = if inst.name.is_empty() {
                def.name.as_str()
            } else {
                inst.name.as_str()
            };
            active_defs.push(def.id.as_str());
            flatten_entities(
                &def.entities,
                defs,
                &child_mat,
                child_layer,
                child_material,
                &child_path,
                &def.name,
                combined_name,
                depth + 1,
                active_defs,
                face_counter,
                out_faces,
                stats,
            );
            active_defs.pop();
        } else {
            stats.warnings.push(format!(
                "missing component definition '{}' for instance '{}'",
                inst.definition_id, inst.id
            ));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn process_face(
    face: &CFace,
    vert_map: &HashMap<u32, [f64; 3]>,
    edge_map: &HashMap<u32, &crate::model::CEdge>,
    world_mat: &[f64; 16],
    mirrored: bool,
    inherited_layer: Option<&str>,
    inherited_mat: Option<&str>,
    path: &str,
    definition_name: &str,
    instance_name: &str,
    face_counter: &mut u32,
    out_faces: &mut Vec<WorldFace>,
    stats: &mut FlattenStats,
) {
    let eff_layer = if is_default_ref(face.layer_id.as_deref()) {
        inherited_layer.map(str::to_string)
    } else {
        face.layer_id.clone()
    };
    let eff_front_mat = if is_default_ref(face.front_material_id.as_deref()) {
        inherited_mat.map(str::to_string)
    } else {
        face.front_material_id.clone()
    };
    let eff_back_mat = if is_default_ref(face.back_material_id.as_deref()) {
        inherited_mat.map(str::to_string)
    } else {
        face.back_material_id.clone()
    };

    let (outer_ring, mut all_edges) = resolve_loop(
        &face.outer_loop,
        face.plane,
        vert_map,
        edge_map,
        world_mat,
        eff_layer.as_deref(),
    );
    if outer_ring.len() < 3 {
        return;
    }

    let mut inner_rings = Vec::with_capacity(face.inner_loops.len());
    for inner in &face.inner_loops {
        let (ir, ie) = resolve_loop(
            inner,
            face.plane,
            vert_map,
            edge_map,
            world_mat,
            eff_layer.as_deref(),
        );
        if ir.len() >= 3 {
            stats.inner_hole_loop_count += 1;
            inner_rings.push(ir);
            all_edges.extend(ie);
        }
    }
    stats.edge_count += all_edges.len();

    let local_normal = if len3([face.plane[0], face.plane[1], face.plane[2]]) > EPS {
        normalize3([face.plane[0], face.plane[1], face.plane[2]])
    } else {
        let local_outer: Vec<[f64; 3]> = face
            .outer_loop
            .edge_uses
            .iter()
            .filter_map(|eu| {
                let e = edge_map.get(&eu.edge_id)?;
                let sid = if eu.reversed { e.end } else { e.start };
                vert_map.get(&sid).copied()
            })
            .collect();
        newell_normal(&local_outer)
    };
    let world_normal = mat4_transform_normal(world_mat, local_normal);

    // Outer/inner rings are already in world space; check whether geometric winding
    // matches `world_normal` so that ear-clipping emits triangles facing `world_normal`.
    let ring_normal = newell_normal(&outer_ring);
    let flip = dot3(ring_normal, world_normal) < 0.0 || mirrored;
    let (vertices, indices) = triangulate_face(&outer_ring, &inner_rings, world_normal, flip);
    if indices.is_empty() {
        return;
    }

    *face_counter += 1;
    out_faces.push(WorldFace {
        id: format!("face-{}", *face_counter),
        source_face_id: face.id,
        normal: world_normal,
        outer_ring,
        inner_rings,
        vertices,
        indices,
        front_material_id: eff_front_mat,
        back_material_id: eff_back_mat,
        layer_id: eff_layer,
        component_path: path.to_string(),
        definition_name: definition_name.to_string(),
        instance_name: instance_name.to_string(),
        mirrored,
        edges: all_edges,
    });
}
