use std::process::Command;

use nimer_skp_codec::carchive::{CArchiveReader, CArchiveWriter, ObjectTag};
use nimer_skp_codec::cfb::CFB_SIGNATURE;
use nimer_skp_codec::container::{
    write_utf16_header_str, FORMAT_MAGIC_BYTES, TLV_CAMERA, TLV_COMPONENT_DEF, TLV_DIMENSION,
    TLV_EDGE, TLV_FACE, TLV_INSTANCE, TLV_LAYER, TLV_MATERIAL, TLV_SECTION_PLANE, TLV_TEXT3D,
    TLV_VERTEX,
};
use nimer_skp_codec::error::ErrorCode;
use nimer_skp_codec::export::{export_glb, export_ifc4, export_svg};
use nimer_skp_codec::geometry::{
    mat4_det3x3, mat4_transform_normal, mat4_transform_point, triangulate_face,
};
use nimer_skp_codec::model::{ContainerKind, INCH_TO_M};
use nimer_skp_codec::writer::write_skp_vff;
use nimer_skp_codec::zip_io::write_zip_entries;
use nimer_skp_codec::{inspect_skp, read_skp};

// ============================================================================
// Synthetic TLV builder helpers (all dimensions passed in metres, encoded in inches)
// ============================================================================

fn push_tlv(out: &mut Vec<u8>, tag: u16, payload: &[u8]) {
    out.extend_from_slice(&tag.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
}

fn push_str(out: &mut Vec<u8>, s: &str) {
    let b = s.as_bytes();
    out.extend_from_slice(&(b.len() as u16).to_le_bytes());
    out.extend_from_slice(b);
}

fn push_pt3_in(out: &mut Vec<u8>, p: [f64; 3]) {
    for c in p {
        out.extend_from_slice(&(c / INCH_TO_M).to_le_bytes());
    }
}

fn push_vec3(out: &mut Vec<u8>, v: [f64; 3]) {
    for c in v {
        out.extend_from_slice(&c.to_le_bytes());
    }
}

fn push_mat4_in(out: &mut Vec<u8>, m: &[f64; 16]) {
    for (i, &val) in m.iter().enumerate() {
        let v = if i == 12 || i == 13 || i == 14 {
            val / INCH_TO_M
        } else {
            val
        };
        out.extend_from_slice(&v.to_le_bytes());
    }
}

struct ModelBuilder {
    tlv: Vec<u8>,
    next_vid: u32,
    next_eid: u32,
    next_fid: u32,
}

impl ModelBuilder {
    fn new() -> Self {
        Self {
            tlv: Vec::new(),
            next_vid: 1,
            next_eid: 1,
            next_fid: 1,
        }
    }

    fn add_layer(&mut self, id: &str, name: &str, visible: bool, rgba: [u8; 4]) {
        let mut b = Vec::new();
        push_str(&mut b, id);
        push_str(&mut b, name);
        b.push(u8::from(visible));
        b.extend_from_slice(&rgba);
        push_tlv(&mut self.tlv, TLV_LAYER, &b);
    }

    fn add_material(&mut self, id: &str, name: &str, rgba: [u8; 4], opacity: f64) {
        let mut b = Vec::new();
        push_str(&mut b, id);
        push_str(&mut b, name);
        b.extend_from_slice(&rgba);
        b.extend_from_slice(&opacity.to_le_bytes());
        push_tlv(&mut self.tlv, TLV_MATERIAL, &b);
    }

    fn add_quad_face(
        &mut self,
        pts: &[[f64; 3]],
        inners: &[Vec<[f64; 3]>],
        normal: [f64; 3],
        front_mat: &str,
        back_mat: &str,
        layer: &str,
    ) {
        Self::emit_face_into(
            &mut self.tlv,
            &mut self.next_vid,
            &mut self.next_eid,
            &mut self.next_fid,
            pts,
            inners,
            normal,
            front_mat,
            back_mat,
            layer,
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_face_into(
        buf: &mut Vec<u8>,
        next_vid: &mut u32,
        next_eid: &mut u32,
        next_fid: &mut u32,
        pts: &[[f64; 3]],
        inners: &[Vec<[f64; 3]>],
        normal: [f64; 3],
        front_mat: &str,
        back_mat: &str,
        layer: &str,
    ) {
        let emit_loop =
            |b: &mut Vec<u8>, ring: &[[f64; 3]], nv: &mut u32, ne: &mut u32| -> Vec<u32> {
                let mut vids = Vec::with_capacity(ring.len());
                for &p in ring {
                    let vid = *nv;
                    *nv += 1;
                    let mut vb = Vec::new();
                    vb.extend_from_slice(&vid.to_le_bytes());
                    push_pt3_in(&mut vb, p);
                    push_tlv(b, TLV_VERTEX, &vb);
                    vids.push(vid);
                }
                let mut eids = Vec::with_capacity(ring.len());
                for i in 0..vids.len() {
                    let eid = *ne;
                    *ne += 1;
                    let mut eb = Vec::new();
                    eb.extend_from_slice(&eid.to_le_bytes());
                    eb.extend_from_slice(&vids[i].to_le_bytes());
                    eb.extend_from_slice(&vids[(i + 1) % vids.len()].to_le_bytes());
                    eb.push(0); // crisp edge
                    push_str(&mut eb, layer);
                    push_tlv(b, TLV_EDGE, &eb);
                    eids.push(eid);
                }
                eids
            };

        let outer_eids = emit_loop(buf, pts, next_vid, next_eid);
        let mut inner_eids = Vec::with_capacity(inners.len());
        for inner in inners {
            inner_eids.push(emit_loop(buf, inner, next_vid, next_eid));
        }

        let fid = *next_fid;
        *next_fid += 1;
        let mut fb = Vec::new();
        fb.extend_from_slice(&fid.to_le_bytes());
        fb.extend_from_slice(&normal[0].to_le_bytes());
        fb.extend_from_slice(&normal[1].to_le_bytes());
        fb.extend_from_slice(&normal[2].to_le_bytes());
        fb.extend_from_slice(&0.0f64.to_le_bytes());
        fb.extend_from_slice(&(outer_eids.len() as u32).to_le_bytes());
        for eid in outer_eids {
            fb.extend_from_slice(&eid.to_le_bytes());
            fb.push(0);
        }
        fb.extend_from_slice(&(inner_eids.len() as u32).to_le_bytes());
        for ie in inner_eids {
            fb.extend_from_slice(&(ie.len() as u32).to_le_bytes());
            for eid in ie {
                fb.extend_from_slice(&eid.to_le_bytes());
                fb.push(0);
            }
        }
        push_str(&mut fb, front_mat);
        push_str(&mut fb, back_mat);
        push_str(&mut fb, layer);
        push_tlv(buf, TLV_FACE, &fb);
    }

    #[allow(clippy::too_many_arguments)]
    fn add_wall_pair(
        &mut self,
        p0: [f64; 2],
        p1: [f64; 2],
        thickness: f64,
        z0: f64,
        z1: f64,
        holes: &[(f64, f64, f64, f64)], // (t0, t1, hz0, hz1) along wall axis
        mat: &str,
        layer: &str,
    ) {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = (dx * dx + dy * dy).sqrt();
        let u = [dx / len, dy / len];
        let n = [-u[1], u[0]];
        let half = thickness * 0.5;

        let mk_pt = |t: f64, side: f64, z: f64| -> [f64; 3] {
            [
                p0[0] + u[0] * t + n[0] * side * half,
                p0[1] + u[1] * t + n[1] * side * half,
                z,
            ]
        };

        // Side +1 face
        let outer_p = [
            mk_pt(0.0, 1.0, z0),
            mk_pt(len, 1.0, z0),
            mk_pt(len, 1.0, z1),
            mk_pt(0.0, 1.0, z1),
        ];
        let inners_p: Vec<Vec<[f64; 3]>> = holes
            .iter()
            .map(|&(t0, t1, hz0, hz1)| {
                vec![
                    mk_pt(t0, 1.0, hz0),
                    mk_pt(t0, 1.0, hz1),
                    mk_pt(t1, 1.0, hz1),
                    mk_pt(t1, 1.0, hz0),
                ]
            })
            .collect();
        self.add_quad_face(&outer_p, &inners_p, [n[0], n[1], 0.0], mat, mat, layer);

        // Side -1 face
        let outer_m = [
            mk_pt(len, -1.0, z0),
            mk_pt(0.0, -1.0, z0),
            mk_pt(0.0, -1.0, z1),
            mk_pt(len, -1.0, z1),
        ];
        let inners_m: Vec<Vec<[f64; 3]>> = holes
            .iter()
            .map(|&(t0, t1, hz0, hz1)| {
                vec![
                    mk_pt(t1, -1.0, hz0),
                    mk_pt(t1, -1.0, hz1),
                    mk_pt(t0, -1.0, hz1),
                    mk_pt(t0, -1.0, hz0),
                ]
            })
            .collect();
        self.add_quad_face(&outer_m, &inners_m, [-n[0], -n[1], 0.0], mat, mat, layer);
    }

    #[allow(clippy::too_many_arguments)]
    fn add_box_def(
        &mut self,
        def_id: &str,
        name: &str,
        w: f64,
        d: f64,
        h: f64,
        mat: &str,
        layer: &str,
    ) {
        let mut db = Vec::new();
        push_str(&mut db, def_id);
        push_str(&mut db, name);
        push_str(&mut db, "");
        db.push(0); // not group
        let mut nv = 1u32;
        let mut ne = 1u32;
        let mut nf = 1u32;
        let hw = w * 0.5;
        let hd = d * 0.5;
        // Bottom & top faces
        Self::emit_face_into(
            &mut db,
            &mut nv,
            &mut ne,
            &mut nf,
            &[
                [-hw, -hd, 0.0],
                [hw, -hd, 0.0],
                [hw, hd, 0.0],
                [-hw, hd, 0.0],
            ],
            &[],
            [0.0, 0.0, -1.0],
            mat,
            mat,
            layer,
        );
        Self::emit_face_into(
            &mut db,
            &mut nv,
            &mut ne,
            &mut nf,
            &[[-hw, -hd, h], [hw, -hd, h], [hw, hd, h], [-hw, hd, h]],
            &[],
            [0.0, 0.0, 1.0],
            mat,
            mat,
            layer,
        );
        push_tlv(&mut self.tlv, TLV_COMPONENT_DEF, &db);
    }

    #[allow(clippy::too_many_arguments)]
    fn add_wrapper_def(
        &mut self,
        def_id: &str,
        name: &str,
        child_def_id: &str,
        child_transform: [f64; 16],
    ) {
        let mut db = Vec::new();
        push_str(&mut db, def_id);
        push_str(&mut db, name);
        push_str(&mut db, "wrapper");
        db.push(1); // group
        let mut ib = Vec::new();
        push_str(&mut ib, &format!("{def_id}-child"));
        push_str(&mut ib, "");
        push_str(&mut ib, child_def_id);
        push_mat4_in(&mut ib, &child_transform);
        push_str(&mut ib, ""); // inherit layer
        push_str(&mut ib, ""); // inherit material
        ib.push(0);
        push_tlv(&mut db, TLV_INSTANCE, &ib);
        push_tlv(&mut self.tlv, TLV_COMPONENT_DEF, &db);
    }

    fn add_instance(
        &mut self,
        id: &str,
        name: &str,
        def_id: &str,
        transform: [f64; 16],
        layer: &str,
        material: &str,
    ) {
        let mut ib = Vec::new();
        push_str(&mut ib, id);
        push_str(&mut ib, name);
        push_str(&mut ib, def_id);
        push_mat4_in(&mut ib, &transform);
        push_str(&mut ib, layer);
        push_str(&mut ib, material);
        ib.push(0);
        push_tlv(&mut self.tlv, TLV_INSTANCE, &ib);
    }

    fn add_section_plane(&mut self, id: &str, name: &str, origin: [f64; 3], normal: [f64; 3]) {
        let mut b = Vec::new();
        push_str(&mut b, id);
        push_str(&mut b, name);
        push_pt3_in(&mut b, origin);
        push_vec3(&mut b, normal);
        b.push(1);
        push_tlv(&mut self.tlv, TLV_SECTION_PLANE, &b);
    }

    fn add_camera(&mut self, id: &str, name: &str, eye: [f64; 3], target: [f64; 3]) {
        let mut b = Vec::new();
        push_str(&mut b, id);
        push_str(&mut b, name);
        push_pt3_in(&mut b, eye);
        push_pt3_in(&mut b, target);
        push_vec3(&mut b, [0.0, 0.0, 1.0]);
        b.extend_from_slice(&35.0f64.to_le_bytes());
        b.push(1);
        push_tlv(&mut self.tlv, TLV_CAMERA, &b);
    }

    fn add_dimension(&mut self, id: &str, a: [f64; 3], b_pt: [f64; 3], text: &str) {
        let mut b = Vec::new();
        let len =
            ((b_pt[0] - a[0]).powi(2) + (b_pt[1] - a[1]).powi(2) + (b_pt[2] - a[2]).powi(2)).sqrt();
        push_str(&mut b, id);
        push_pt3_in(&mut b, a);
        push_pt3_in(&mut b, b_pt);
        push_pt3_in(&mut b, [0.0, -0.5, 0.0]);
        b.extend_from_slice(&(len / INCH_TO_M).to_le_bytes());
        push_str(&mut b, text);
        push_str(&mut b, "layer-dims");
        push_str(&mut b, "");
        push_tlv(&mut self.tlv, TLV_DIMENSION, &b);
    }

    fn add_text(&mut self, id: &str, text: &str, pos: [f64; 3]) {
        let mut b = Vec::new();
        push_str(&mut b, id);
        push_str(&mut b, text);
        push_pt3_in(&mut b, pos);
        b.extend_from_slice(&(0.3 / INCH_TO_M).to_le_bytes());
        push_str(&mut b, "layer-text");
        push_str(&mut b, "");
        push_tlv(&mut self.tlv, TLV_TEXT3D, &b);
    }

    fn build_vff_skp(&self, version: &str) -> Vec<u8> {
        let mut header = Vec::new();
        header.extend_from_slice(&FORMAT_MAGIC_BYTES);
        write_utf16_header_str(&mut header, version);
        header.extend_from_slice(&[
            0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE,
            0xFF, 0x01,
        ]);
        let glass_xml = br#"<?xml version="1.0" encoding="UTF-8"?>
<material id="mat-glass" name="Glass" red="160" green="210" blue="245" opacity="0.45" />"#;
        let meta_json = br#"{"author":"synthetic-test","units":"inches"}"#;
        let zip = write_zip_entries(&[
            ("model.dat", &self.tlv),
            ("materials/mat-glass.xml", glass_xml),
            ("meta/info.json", meta_json),
        ])
        .unwrap();
        let mut out = Vec::with_capacity(header.len() + zip.len());
        out.extend_from_slice(&header);
        out.extend_from_slice(&zip);
        out
    }
}

fn translate_mat(tx: f64, ty: f64, tz: f64) -> [f64; 16] {
    [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        tx, ty, tz, 1.0,
    ]
}

/// Build a synthetic multi-storey house VFF `.skp` binary exercising:
/// - Ground floor (0.0 m) + Level 1 (3.0 m) + Flat roof (6.0 m)
/// - Walls with inner hole loops (door + window)
/// - 1.5° angled wall (preserved!) + 0.1° jitter wall (snapped!)
/// - Nested mirrored component instance with homogeneous `m[15] = 2.0`
/// - Specific Hebrew/English fixtures
/// - Section plane, camera, dimensions, Hebrew room labels
fn build_synthetic_house_vff() -> Vec<u8> {
    let mut mb = ModelBuilder::new();
    mb.add_layer("layer-walls", "קירות", true, [40, 40, 40, 255]);
    mb.add_layer("layer-furn", "ריהוט", true, [120, 90, 60, 255]);
    mb.add_layer("layer-dims", "מידות", true, [80, 80, 120, 255]);
    mb.add_layer("layer-text", "טקסט", true, [20, 20, 20, 255]);

    mb.add_material("mat-wall", "טיח לבן", [242, 240, 232, 255], 1.0);
    mb.add_material("mat-wood", "עץ אלון", [165, 118, 72, 255], 1.0);

    // Ground slab (0..10 x 0..8 at z = 0.0)
    mb.add_quad_face(
        &[
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 8.0, 0.0],
            [0.0, 8.0, 0.0],
        ],
        &[],
        [0.0, 0.0, 1.0],
        "mat-wall",
        "mat-wall",
        "layer-walls",
    );
    // Ground walls (height 2.8m)
    // South wall with door cutout (t=1.2..2.1, z=0..2.1) and window cutout (t=4.5..6.0, z=0.9..2.1)
    mb.add_wall_pair(
        [0.0, 0.0],
        [10.0, 0.0],
        0.20,
        0.0,
        2.8,
        &[(1.2, 2.1, 0.0, 2.1), (4.5, 6.0, 0.9, 2.1)],
        "mat-wall",
        "layer-walls",
    );
    // Angled 1.5° interior/east wall (must preserve angle, NOT snap to 0°/90°)
    let ang_rad = 1.5f64.to_radians();
    mb.add_wall_pair(
        [2.0, 4.0],
        [2.0 + 5.0 * ang_rad.cos(), 4.0 + 5.0 * ang_rad.sin()],
        0.12,
        0.0,
        2.8,
        &[],
        "mat-wall",
        "layer-walls",
    );
    // West wall
    mb.add_wall_pair(
        [0.0, 0.0],
        [0.0, 8.0],
        0.20,
        0.0,
        2.8,
        &[],
        "mat-wall",
        "layer-walls",
    );
    // North wall with 0.1° micro-jitter (should snap cleanly to 0°/180°)
    let jit_rad = 0.1f64.to_radians();
    mb.add_wall_pair(
        [0.0, 8.0],
        [10.0 * jit_rad.cos(), 8.0 + 10.0 * jit_rad.sin()],
        0.20,
        0.0,
        2.8,
        &[],
        "mat-wall",
        "layer-walls",
    );

    // Level 1 slab (z = 3.0) + walls (3.0..5.8) + roof slab (z = 6.0)
    mb.add_quad_face(
        &[
            [0.0, 0.0, 3.0],
            [10.0, 0.0, 3.0],
            [10.0, 8.0, 3.0],
            [0.0, 8.0, 3.0],
        ],
        &[],
        [0.0, 0.0, 1.0],
        "mat-wall",
        "mat-wall",
        "layer-walls",
    );
    mb.add_wall_pair(
        [0.0, 0.0],
        [10.0, 0.0],
        0.20,
        3.0,
        5.8,
        &[(3.0, 4.5, 3.9, 5.1)],
        "mat-wall",
        "layer-walls",
    );
    mb.add_wall_pair(
        [0.0, 0.0],
        [0.0, 8.0],
        0.20,
        3.0,
        5.8,
        &[],
        "mat-wall",
        "layer-walls",
    );
    mb.add_quad_face(
        &[
            [0.0, 0.0, 6.0],
            [10.0, 0.0, 6.0],
            [10.0, 8.0, 6.0],
            [0.0, 8.0, 6.0],
        ],
        &[],
        [0.0, 0.0, 1.0],
        "mat-wall",
        "mat-wall",
        "layer-walls",
    );

    // Specific fixtures (Hebrew & English names) + nested mirrored instance with m[15] = 2.0
    mb.add_box_def("def-bed", "מיטה זוגית", 1.8, 2.0, 0.55, "", "");
    mb.add_box_def(
        "def-sofa",
        "Sofa 3-Seater",
        2.4,
        0.95,
        0.85,
        "mat-wood",
        "layer-furn",
    );
    mb.add_box_def(
        "def-toilet",
        "אסלה תלויה",
        0.40,
        0.58,
        0.42,
        "mat-wall",
        "layer-furn",
    );
    mb.add_box_def(
        "def-sink",
        "כיור רחצה",
        0.60,
        0.45,
        0.85,
        "mat-wall",
        "layer-furn",
    );
    mb.add_box_def(
        "def-kitchen",
        "שיש מטבח",
        3.0,
        0.65,
        0.90,
        "mat-wood",
        "layer-furn",
    );
    mb.add_box_def(
        "def-dining",
        "שולחן אוכל",
        1.8,
        0.95,
        0.75,
        "mat-wood",
        "layer-furn",
    );
    mb.add_box_def(
        "def-tv",
        "טלוויזיה 65",
        1.45,
        0.08,
        0.84,
        "mat-wall",
        "layer-furn",
    );

    // Nested mirrored wrapper around bed with homogeneous m[15] = 2.0!
    // Effective position = (4.0, 10.0, 6.0) / 2.0 = (2.0, 5.0, 3.0), X mirrored by -1
    let mirrored_hmat = [
        -2.0, 0.0, 0.0, 0.0, // col 0 (scale -1 after /2)
        0.0, 2.0, 0.0, 0.0, // col 1 (scale +1 after /2)
        0.0, 0.0, 2.0, 0.0, // col 2 (scale +1 after /2)
        4.0, 10.0, 6.0, 2.0, // col 3 (homogeneous w = 2.0)
    ];
    mb.add_wrapper_def("def-bed-wrap", "מיטה זוגית", "def-bed", mirrored_hmat);
    mb.add_instance(
        "inst-bed-mirror",
        "מיטה זוגית",
        "def-bed-wrap",
        translate_mat(0.0, 0.0, 0.0),
        "layer-furn",
        "mat-wood",
    );

    mb.add_instance(
        "inst-sofa",
        "ספה",
        "def-sofa",
        translate_mat(3.5, 2.0, 0.0),
        "layer-furn",
        "mat-wood",
    );
    mb.add_instance(
        "inst-toilet",
        "Toilet",
        "def-toilet",
        translate_mat(8.5, 6.8, 0.0),
        "layer-furn",
        "mat-wall",
    );
    mb.add_instance(
        "inst-sink",
        "Sink",
        "def-sink",
        translate_mat(7.6, 6.8, 0.0),
        "layer-furn",
        "mat-wall",
    );
    mb.add_instance(
        "inst-kitchen",
        "Kitchen Counter",
        "def-kitchen",
        translate_mat(7.0, 1.5, 0.0),
        "layer-furn",
        "mat-wood",
    );
    mb.add_instance(
        "inst-dining",
        "Dining Table",
        "def-dining",
        translate_mat(5.0, 5.5, 0.0),
        "layer-furn",
        "mat-wood",
    );
    mb.add_instance(
        "inst-tv",
        "TV",
        "def-tv",
        translate_mat(3.5, 0.5, 0.9),
        "layer-furn",
        "mat-wall",
    );

    mb.add_section_plane("sec-plan", "תכנית קרקע", [0.0, 0.0, 1.1], [0.0, 0.0, 1.0]);
    mb.add_camera("cam-main", "מבט ראשי", [12.0, -6.0, 8.0], [5.0, 4.0, 1.5]);
    mb.add_dimension("dim-1", [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], "10.00 מ׳");
    mb.add_text("txt-living", "סלון", [4.0, 2.5, 0.1]);
    mb.add_text("txt-bedroom", "חדר שינה", [2.0, 5.0, 3.1]);

    mb.build_vff_skp("{24.0.123}")
}

#[test]
fn vff_multi_storey_holes_angles_mirror_fixtures_and_zero_orphans() {
    let bytes = build_synthetic_house_vff();

    let report = inspect_skp(&bytes).expect("inspect vff");
    assert_eq!(report.container_kind, ContainerKind::VffZip);
    assert_eq!(report.format_version, "24.0.123");
    assert_eq!(report.major_version, 24);
    assert_eq!(report.minor_version, 0);
    assert_eq!(report.build_version, 123);
    assert!(report.inner_hole_loop_count >= 6); // 2 ground holes x 2 sides + 1 upper hole x 2 sides
    assert_eq!(report.section_plane_count, 1);
    assert_eq!(report.scene_count, 1);

    let doc = read_skp(&bytes).expect("read vff");
    assert_eq!(doc.units, "m");
    assert_eq!(doc.file_report.orphaned_storey_refs, 0);
    assert_eq!(doc.building.storeys.len(), 2);
    assert!((doc.building.storeys[0].elevation_m - 0.0).abs() < 0.05);
    assert!((doc.building.storeys[1].elevation_m - 3.0).abs() < 0.05);

    // Walls & preserved 1.5° non-Manhattan angle vs snapped 0.1° jitter
    assert!(
        doc.building.walls.len() >= 5,
        "got {} walls",
        doc.building.walls.len()
    );
    let has_angled = doc
        .building
        .walls
        .iter()
        .any(|w| (w.angle_deg - 1.5).abs() < 0.15 || (w.angle_deg - 181.5).abs() < 0.15);
    assert!(
        has_angled,
        "1.5° angled wall was lost: {:?}",
        doc.building.walls
    );
    let has_snapped_zero = doc
        .building
        .walls
        .iter()
        .any(|w| w.line_xy[0][1] > 7.5 && (w.angle_deg == 0.0 || w.angle_deg == 180.0));
    assert!(has_snapped_zero, "0.1° jitter wall should snap to 0°/180°");

    // Door & window hosted openings extracted from inner hole loops
    let doors = doc
        .building
        .openings
        .iter()
        .filter(|o| o.kind == "door")
        .count();
    let windows = doc
        .building
        .openings
        .iter()
        .filter(|o| o.kind == "window")
        .count();
    assert!(doors >= 1, "expected door from wall inner loop");
    assert!(
        windows >= 2,
        "expected ground & upper windows from inner loops"
    );

    // Mirrored homogeneous instance check (det < 0 + m[15] = 2.0 + inherited layer/material)
    assert!(doc.file_report.mirrored_instance_count >= 1);
    let bed = doc
        .building
        .fixtures
        .iter()
        .find(|f| f.fixture_kind == "bed_double")
        .expect("bed_double fixture");
    assert_eq!(bed.storey_id, "lvl-1");
    assert!(
        (bed.position_xy[0] - 2.0).abs() < 0.05,
        "bed x={}",
        bed.position_xy[0]
    );
    assert!(
        (bed.position_xy[1] - 5.0).abs() < 0.05,
        "bed y={}",
        bed.position_xy[1]
    );
    assert_eq!(bed.layer_id.as_deref(), Some("layer-furn"));
    assert_eq!(bed.material_id.as_deref(), Some("mat-wood"));

    // Verify all specific fixtures classified without generic "furniture"
    let kinds: Vec<&str> = doc
        .building
        .fixtures
        .iter()
        .map(|f| f.fixture_kind.as_str())
        .collect();
    for expected in [
        "bed_double",
        "sofa",
        "toilet",
        "sink",
        "kitchen_counter",
        "dining_table",
        "tv",
    ] {
        assert!(
            kinds.contains(&expected),
            "missing fixture kind {expected} in {kinds:?}"
        );
    }
    assert!(!kinds.contains(&"furniture"));

    // Verify XML material merged with opacity < 1.0
    let glass = doc
        .materials
        .iter()
        .find(|m| m.id == "mat-glass")
        .expect("XML glass material");
    assert!((glass.opacity - 0.45).abs() < 0.01);

    // Verify Hebrew room name & dimension preserved
    assert!(doc.building.spaces.iter().any(|s| s.name == "סלון"));
    assert!(doc.building.spaces.iter().any(|s| s.name == "חדר שינה"));
    assert_eq!(doc.dimensions.len(), 1);
    assert_eq!(doc.dimensions[0].text, "10.00 מ׳");
    assert!(!doc.building.roofs.is_empty());
}

#[test]
fn homogeneous_matrix_mirror_and_hole_triangulation_unit() {
    let m = [
        -2.0, 0.0, 0.0, 0.0, //
        0.0, 2.0, 0.0, 0.0, //
        0.0, 0.0, 2.0, 0.0, //
        10.0, 20.0, 6.0, 2.0,
    ];
    let p = mat4_transform_point(&m, [1.0, 2.0, 3.0]);
    assert!((p[0] - 4.0).abs() < 1e-9);
    assert!((p[1] - 12.0).abs() < 1e-9);
    assert!((p[2] - 6.0).abs() < 1e-9);
    assert!(mat4_det3x3(&m) < 0.0);
    let n = mat4_transform_normal(&m, [0.0, 0.0, 1.0]);
    assert!(
        (n[2] + 1.0).abs() < 1e-9,
        "mirrored normal must flip: {n:?}"
    );

    // 10x4 wall face with two inner holes (door + window)
    let outer = vec![
        [0.0, 0.0, 0.0],
        [10.0, 0.0, 0.0],
        [10.0, 4.0, 0.0],
        [0.0, 4.0, 0.0],
    ];
    let hole1 = vec![
        [1.0, 0.5, 0.0],
        [2.0, 0.5, 0.0],
        [2.0, 2.5, 0.0],
        [1.0, 2.5, 0.0],
    ];
    let hole2 = vec![
        [5.0, 1.0, 0.0],
        [7.0, 1.0, 0.0],
        [7.0, 2.5, 0.0],
        [5.0, 2.5, 0.0],
    ];
    let (verts, idx) = triangulate_face(&outer, &[hole1, hole2], [0.0, 0.0, 1.0], false);
    assert_eq!(verts.len(), 12);
    // Compute total triangulated area: must equal 40 - 2 - 3 = 35 m²
    let mut area = 0.0;
    for tri in idx.chunks_exact(3) {
        let a = verts[tri[0] as usize];
        let b = verts[tri[1] as usize];
        let c = verts[tri[2] as usize];
        area += ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() * 0.5;
    }
    assert!(
        (area - 35.0).abs() < 1e-6,
        "triangulated area {area} != 35.0"
    );
}

#[test]
fn lossless_write_read_roundtrip_and_exporters() {
    let orig_bytes = build_synthetic_house_vff();
    let doc1 = read_skp(&orig_bytes).expect("read original");

    let written = write_skp_vff(&doc1).expect("write vff");
    let doc2 = read_skp(&written).expect("read round-tripped");

    assert_eq!(doc2.source_format, "skp");
    assert_eq!(doc2.file_report.orphaned_storey_refs, 0);
    assert_eq!(doc2.building.storeys.len(), doc1.building.storeys.len());
    assert_eq!(doc2.building.walls.len(), doc1.building.walls.len());
    assert_eq!(doc2.building.openings.len(), doc1.building.openings.len());
    assert_eq!(doc2.building.fixtures.len(), doc1.building.fixtures.len());
    assert_eq!(doc2.layers.len(), doc1.layers.len());
    assert_eq!(doc2.section_planes.len(), doc1.section_planes.len());
    assert_eq!(doc2.scenes.len(), doc1.scenes.len());
    assert_eq!(doc2.dimensions.len(), doc1.dimensions.len());
    assert_eq!(
        doc2.file_report.inner_hole_loop_count,
        doc1.file_report.inner_hole_loop_count
    );

    // GLB exporter
    let glb = export_glb(&doc2).expect("export glb");
    assert!(glb.len() > 64);
    assert_eq!(&glb[0..4], b"glTF");
    assert_eq!(u32::from_le_bytes([glb[4], glb[5], glb[6], glb[7]]), 2);
    let json_len = u32::from_le_bytes([glb[12], glb[13], glb[14], glb[15]]) as usize;
    assert_eq!(&glb[16..20], b"JSON");
    let gltf_json: serde_json::Value = serde_json::from_slice(&glb[20..20 + json_len]).unwrap();
    assert_eq!(gltf_json["asset"]["version"], "2.0");
    assert!(!gltf_json["meshes"].as_array().unwrap().is_empty());
    assert!(gltf_json["materials"].as_array().unwrap().len() >= 2);
    assert!(glb[20 + json_len..20 + json_len + 8].ends_with(b"BIN\0"));

    // IFC4 exporter
    let ifc = export_ifc4(&doc2).expect("export ifc4");
    assert!(ifc.starts_with("ISO-10303-21;\n"));
    assert!(ifc.contains("FILE_SCHEMA(('IFC4'));"));
    assert!(ifc.contains("IFCPROJECT("));
    assert!(ifc.contains("IFCBUILDINGSTOREY("));
    assert!(ifc.contains("IFCWALL("));
    assert!(ifc.contains("IFCOPENINGELEMENT("));
    assert!(ifc.contains("IFCDOOR("));
    assert!(ifc.contains("IFCWINDOW("));
    assert!(ifc.contains("IFCSLAB("));
    assert!(ifc.contains("IFCROOF("));
    assert!(ifc.contains("IFCSPACE("));
    assert!(ifc.trim_end().ends_with("END-ISO-10303-21;"));

    // SVG exporter (all storeys & filtered storey)
    let svg_all = export_svg(&doc2, None).expect("export svg all");
    assert!(svg_all.contains("<svg "));
    assert!(svg_all.contains("storey-lvl-0"));
    assert!(svg_all.contains("storey-lvl-1"));
    assert!(svg_all.contains("סלון"));
    assert!(svg_all.contains(r#"class="wall""#));
    assert!(svg_all.contains(r#"class="window""#));
    assert!(svg_all.contains(r#"class="door""#));
    assert!(svg_all.contains(r#"class="fixture""#));

    let svg_one = export_svg(&doc2, Some("lvl-0")).expect("export svg lvl-0");
    assert!(svg_one.contains("storey-lvl-0"));
    assert!(!svg_one.contains("storey-lvl-1"));
}

#[test]
fn classic_carchive_stream_and_cfb_container() {
    let mut aw = CArchiveWriter::new();
    // 10 root objects: 1 layer, 1 material, 4 vertices, 4 edges, 1 face with 1 inner hole?
    // Let's write: 1 layer + 1 mat + 8 verts + 8 edges + 1 face (outer + inner loop) + 1 def + 1 inst = 21
    aw.write_count(21);

    // Layer (tests wNewClassTag + UTF-16LE Hebrew string)
    aw.write_new_object("CLayer", 1);
    aw.write_utf16_string("שכבת קירות");
    aw.write_bool(true);
    aw.write_u8(50);
    aw.write_u8(60);
    aw.write_u8(70);
    aw.write_u8(255);

    // Material
    aw.write_new_object("CMaterial", 1);
    aw.write_utf16_string("בטון");
    aw.write_u8(190);
    aw.write_u8(190);
    aw.write_u8(190);
    aw.write_u8(255);
    aw.write_f64(1.0);

    // Outer 4 vertices (6m x 4m at z=0, stored in inches)
    let outer_pts = [
        [0.0, 0.0, 0.0],
        [6.0, 0.0, 0.0],
        [6.0, 4.0, 0.0],
        [0.0, 4.0, 0.0],
    ];
    let mut o_vslots = Vec::new();
    for p in outer_pts {
        let slot = aw.write_new_object("CVertex", 1);
        aw.write_f64(p[0] / INCH_TO_M);
        aw.write_f64(p[1] / INCH_TO_M);
        aw.write_f64(p[2] / INCH_TO_M);
        o_vslots.push(slot);
    }

    // Inner hole 4 vertices (1m x 1m cutout)
    let inner_pts = [
        [2.0, 1.0, 0.0],
        [2.0, 2.0, 0.0],
        [3.0, 2.0, 0.0],
        [3.0, 1.0, 0.0],
    ];
    let mut i_vslots = Vec::new();
    for p in inner_pts {
        let slot = aw.write_new_object("CVertex", 1);
        aw.write_f64(p[0] / INCH_TO_M);
        aw.write_f64(p[1] / INCH_TO_M);
        aw.write_f64(p[2] / INCH_TO_M);
        i_vslots.push(slot);
    }

    // Outer 4 edges referencing vertices by back-ref
    let mut o_eslots = Vec::new();
    for i in 0..4 {
        let slot = aw.write_new_object("CEdge", 1);
        aw.write_backref(o_vslots[i]);
        aw.write_backref(o_vslots[(i + 1) % 4]);
        aw.write_bool(false);
        aw.write_bool(false);
        aw.write_bool(false);
        aw.write_utf16_string("שכבת קירות");
        o_eslots.push(slot);
    }

    // Inner 4 edges
    let mut i_eslots = Vec::new();
    for i in 0..4 {
        let slot = aw.write_new_object("CEdge", 1);
        aw.write_backref(i_vslots[i]);
        aw.write_backref(i_vslots[(i + 1) % 4]);
        aw.write_bool(false);
        aw.write_bool(false);
        aw.write_bool(false);
        aw.write_utf16_string("שכבת קירות");
        i_eslots.push(slot);
    }

    // Face with 2 loops (outer + inner hole)
    aw.write_new_object("CFace", 1);
    aw.write_f64(0.0);
    aw.write_f64(0.0);
    aw.write_f64(1.0);
    aw.write_f64(0.0);
    aw.write_count(2); // outer + 1 inner
    aw.write_count(4);
    for es in o_eslots {
        aw.write_backref(es);
        aw.write_bool(false);
    }
    aw.write_count(4);
    for es in i_eslots {
        aw.write_backref(es);
        aw.write_bool(false);
    }
    aw.write_utf16_string("בטון");
    aw.write_utf16_string("בטון");
    aw.write_utf16_string("שכבת קירות");

    // Component definition (table) + instance
    aw.write_new_object("CComponentDefinition", 1);
    aw.write_utf16_string("tbl-def");
    aw.write_utf16_string("Dining Table");
    aw.write_utf16_string("desc");
    aw.write_bool(false);
    aw.write_count(0);

    aw.write_new_object("CComponentInstance", 1);
    aw.write_utf16_string("tbl-1");
    aw.write_utf16_string("שולחן אוכל");
    aw.write_utf16_string("tbl-def");
    for v in translate_mat(2.0, 2.0, 0.0) {
        aw.write_f64(v);
    }
    aw.write_utf16_string("שכבת קירות");
    aw.write_utf16_string("בטון");
    aw.write_bool(false);

    let stream = aw.into_bytes();
    let mut raw_classic = Vec::new();
    raw_classic.extend_from_slice(&FORMAT_MAGIC_BYTES);
    write_utf16_header_str(&mut raw_classic, "{17.2.2555}");
    raw_classic.extend_from_slice(&[7u8; 16]);
    raw_classic.extend_from_slice(&stream);

    let doc = read_skp(&raw_classic).expect("read classic CArchive stream");
    assert_eq!(doc.file_report.container_kind, ContainerKind::ClassicStream);
    assert_eq!(doc.format_version, "17.2.2555");
    assert_eq!(doc.layers.len(), 1);
    assert_eq!(doc.layers[0].name, "שכבת קירות");
    assert_eq!(doc.materials.len(), 1);
    assert_eq!(doc.file_report.face_count, 1);
    assert_eq!(doc.file_report.inner_hole_loop_count, 1);
    assert_eq!(doc.file_report.orphaned_storey_refs, 0);

    // Also test 32-bit ReadCount and minimal synthetic [MS-CFB] v3 wrapper!
    let mut rc_w = CArchiveWriter::new();
    rc_w.write_count(70_000);
    let rc_b = rc_w.into_bytes();
    let mut rc_r = CArchiveReader::new(&rc_b);
    assert_eq!(rc_r.read_count().unwrap(), 70_000);

    // Wrap the same CArchive stream inside a synthetic [MS-CFB] v3 compound file.
    let cfb = build_minimal_cfb_v3("Model", &stream);
    let mut cfb_skp = Vec::new();
    cfb_skp.extend_from_slice(&FORMAT_MAGIC_BYTES);
    write_utf16_header_str(&mut cfb_skp, "{15.0.9350}");
    cfb_skp.extend_from_slice(&[9u8; 16]);
    cfb_skp.extend_from_slice(&cfb);

    let cfb_doc = read_skp(&cfb_skp).expect("read classic CFB container");
    assert_eq!(
        cfb_doc.file_report.container_kind,
        ContainerKind::ClassicCfb
    );
    assert_eq!(cfb_doc.file_report.face_count, 1);
    assert_eq!(cfb_doc.file_report.inner_hole_loop_count, 1);

    // Smoke-check ObjectTag enum import stays used
    let mut tag_r = CArchiveReader::new(&[0x00, 0x00]);
    assert_eq!(tag_r.read_object_tag().unwrap(), ObjectTag::Null);
}

/// Build a valid minimal `[MS-CFB]` v3 compound file (512-byte sectors) storing
/// one stream named `stream_name`. For streams >= 4096 bytes (or padded to >= 4096),
/// it uses regular FAT sectors directly without needing a MiniFAT.
fn build_minimal_cfb_v3(stream_name: &str, payload: &[u8]) -> Vec<u8> {
    let mut padded = payload.to_vec();
    if padded.len() < 4096 {
        padded.resize(4096, 0);
    }
    let data_sectors = padded.len().div_ceil(512);
    // Sector layout: 0 = FAT, 1 = Directory, 2..(2 + data_sectors) = stream data
    let mut buf = vec![0u8; (1 + 2 + data_sectors) * 512];

    // Header (512 bytes)
    buf[0..8].copy_from_slice(&CFB_SIGNATURE);
    buf[0x18..0x1A].copy_from_slice(&0x003Eu16.to_le_bytes()); // minor version
    buf[0x1A..0x1C].copy_from_slice(&3u16.to_le_bytes()); // major version v3
    buf[0x1C..0x1E].copy_from_slice(&0xFFFEu16.to_le_bytes()); // little-endian
    buf[0x1E..0x20].copy_from_slice(&9u16.to_le_bytes()); // sector shift = 512
    buf[0x20..0x22].copy_from_slice(&6u16.to_le_bytes()); // mini sector shift = 64
    buf[0x2C..0x30].copy_from_slice(&1u32.to_le_bytes()); // 1 FAT sector
    buf[0x30..0x34].copy_from_slice(&1u32.to_le_bytes()); // first dir sector = 1
    buf[0x38..0x3C].copy_from_slice(&4096u32.to_le_bytes()); // mini stream cutoff
    buf[0x3C..0x40].copy_from_slice(&0xFFFF_FFFEu32.to_le_bytes()); // no minifat
    buf[0x44..0x48].copy_from_slice(&0xFFFF_FFFEu32.to_le_bytes()); // no difat
    buf[0x4C..0x50].copy_from_slice(&0u32.to_le_bytes()); // DIFAT[0] = sector 0
    for i in 1..109 {
        let off = 0x4C + i * 4;
        buf[off..off + 4].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    }

    // FAT sector (sector 0 -> file offset 512)
    let fat_off = 512;
    for i in 0..128 {
        buf[fat_off + i * 4..fat_off + i * 4 + 4].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    }
    buf[fat_off..fat_off + 4].copy_from_slice(&0xFFFF_FFFDu32.to_le_bytes()); // sector 0: FATSECT
    buf[fat_off + 4..fat_off + 8].copy_from_slice(&0xFFFF_FFFEu32.to_le_bytes()); // sector 1: ENDOFCHAIN (dir)
    for k in 0..data_sectors {
        let sid = 2 + k;
        let next = if k + 1 < data_sectors {
            (sid + 1) as u32
        } else {
            0xFFFF_FFFEu32
        };
        buf[fat_off + sid * 4..fat_off + sid * 4 + 4].copy_from_slice(&next.to_le_bytes());
    }

    // Directory sector (sector 1 -> file offset 1024)
    let dir_off = 1024;
    let write_name = |dst: &mut [u8], name: &str| {
        let units: Vec<u16> = name.encode_utf16().chain(std::iter::once(0)).collect();
        for (i, u) in units.iter().enumerate() {
            dst[i * 2..i * 2 + 2].copy_from_slice(&u.to_le_bytes());
        }
        let blen = (units.len() * 2) as u16;
        dst[0x40..0x42].copy_from_slice(&blen.to_le_bytes());
    };
    // Entry 0: Root Entry
    write_name(&mut buf[dir_off..dir_off + 128], "Root Entry");
    buf[dir_off + 0x42] = 5; // OBJ_ROOT
    buf[dir_off + 0x44..dir_off + 0x48].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    buf[dir_off + 0x48..dir_off + 0x4C].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    buf[dir_off + 0x4C..dir_off + 0x50].copy_from_slice(&1u32.to_le_bytes()); // child = entry 1
    buf[dir_off + 0x74..dir_off + 0x78].copy_from_slice(&0xFFFF_FFFEu32.to_le_bytes());

    // Entry 1: stream
    let e1 = dir_off + 128;
    write_name(&mut buf[e1..e1 + 128], stream_name);
    buf[e1 + 0x42] = 2; // OBJ_STREAM
    buf[e1 + 0x44..e1 + 0x48].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    buf[e1 + 0x48..e1 + 0x4C].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    buf[e1 + 0x4C..e1 + 0x50].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
    buf[e1 + 0x74..e1 + 0x78].copy_from_slice(&2u32.to_le_bytes()); // start sector 2
    buf[e1 + 0x78..e1 + 0x7C].copy_from_slice(&(padded.len() as u32).to_le_bytes());

    // Stream data starting at sector 2 (file offset 1536)
    buf[1536..1536 + padded.len()].copy_from_slice(&padded);
    buf
}

#[test]
fn error_handling_encrypted_corrupt_truncated_and_bad_crc() {
    // Truncated
    let err = read_skp(&[0xFF, 0xFE]).unwrap_err();
    assert_eq!(err.code, ErrorCode::TruncatedData);
    assert!(!err.message_he.is_empty());
    assert!(!err.message_en.is_empty());

    // Invalid magic
    let err = read_skp(&[0u8; 64]).unwrap_err();
    assert_eq!(err.code, ErrorCode::InvalidHeader);

    // Raw OLE without magic header treated as encrypted/unsupported
    let mut ole = vec![0u8; 64];
    ole[0..8].copy_from_slice(&CFB_SIGNATURE);
    let err = read_skp(&ole).unwrap_err();
    assert_eq!(err.code, ErrorCode::EncryptedContainer);

    // Explicit ENC header marker
    let mut enc = Vec::new();
    enc.extend_from_slice(&FORMAT_MAGIC_BYTES);
    write_utf16_header_str(&mut enc, "{24.0.0}");
    enc.extend_from_slice(&[0u8; 16]);
    enc.extend_from_slice(b"ENC\x01");
    enc.extend_from_slice(&[0u8; 32]);
    let err = read_skp(&enc).unwrap_err();
    assert_eq!(err.code, ErrorCode::EncryptedContainer);

    // Corrupt CRC inside VFF ZIP
    let mut bad_crc = build_synthetic_house_vff();
    let last = bad_crc.len() - 40;
    bad_crc[last] ^= 0xFF;
    let err = read_skp(&bad_crc);
    assert!(err.is_err());
}

#[test]
fn cli_end_to_end_inspect_read_convert_write() {
    let tmp = std::env::temp_dir().join(format!("nimer_skp_cli_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();

    let in_skp = tmp.join("house.skp");
    let out_json = tmp.join("canonical.json");
    let out_glb = tmp.join("house.glb");
    let out_ifc = tmp.join("house.ifc");
    let out_svg = tmp.join("plan.svg");
    let out_skp = tmp.join("roundtrip.skp");
    std::fs::write(&in_skp, build_synthetic_house_vff()).unwrap();

    let bin = env!("CARGO_BIN_EXE_nimer-skp-codec");

    let insp = Command::new(bin)
        .args(["inspect", in_skp.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        insp.status.success(),
        "{}",
        String::from_utf8_lossy(&insp.stderr)
    );
    let insp_val: serde_json::Value = serde_json::from_slice(&insp.stdout).unwrap();
    assert_eq!(insp_val["container_kind"], "vff_zip");

    let rd = Command::new(bin)
        .args([
            "read",
            in_skp.to_str().unwrap(),
            "--out",
            out_json.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        rd.status.success(),
        "{}",
        String::from_utf8_lossy(&rd.stderr)
    );
    let rd_val: serde_json::Value = serde_json::from_slice(&rd.stdout).unwrap();
    assert_eq!(rd_val["orphaned_storey_refs"], 0);

    for (fmt, path) in [("glb", &out_glb), ("ifc4", &out_ifc), ("svg", &out_svg)] {
        let mut cmd = Command::new(bin);
        cmd.args([
            "convert",
            in_skp.to_str().unwrap(),
            "--format",
            fmt,
            "--out",
            path.to_str().unwrap(),
        ]);
        if fmt == "svg" {
            cmd.args(["--storey", "lvl-0"]);
        }
        let conv = cmd.output().unwrap();
        assert!(
            conv.status.success(),
            "{fmt}: {}",
            String::from_utf8_lossy(&conv.stderr)
        );
        assert!(std::fs::metadata(path).unwrap().len() > 64);
    }

    let wr = Command::new(bin)
        .args([
            "write",
            out_json.to_str().unwrap(),
            "--out",
            out_skp.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        wr.status.success(),
        "{}",
        String::from_utf8_lossy(&wr.stderr)
    );
    assert!(std::fs::metadata(&out_skp).unwrap().len() > 100);

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn carchive_big_object_tag_stairs_sloped_roof_and_zip_bounds() {
    use nimer_skp_codec::carchive::{DW_BIG_CLASS_TAG, W_BIG_OBJECT_TAG, W_NEW_CLASS_TAG};
    use nimer_skp_codec::zip_io::read_zip_entries;

    // 1. Explicit wBigObjectTag + dwBigClassTag class reuse & object back-ref
    let mut big = Vec::new();
    big.extend_from_slice(&W_NEW_CLASS_TAG.to_le_bytes());
    big.extend_from_slice(&1u16.to_le_bytes());
    big.extend_from_slice(&6u16.to_le_bytes());
    big.extend_from_slice(b"CModel");
    big.extend_from_slice(&W_BIG_OBJECT_TAG.to_le_bytes());
    big.extend_from_slice(&(DW_BIG_CLASS_TAG | 1).to_le_bytes());
    big.extend_from_slice(&W_BIG_OBJECT_TAG.to_le_bytes());
    big.extend_from_slice(&2u32.to_le_bytes());
    let mut r = CArchiveReader::new(&big);
    assert!(matches!(
        r.read_object_tag().unwrap(),
        ObjectTag::NewObject {
            slot_index: 2,
            class_name,
            ..
        } if class_name == "CModel"
    ));
    assert!(matches!(
        r.read_object_tag().unwrap(),
        ObjectTag::NewObject {
            slot_index: 3,
            class_name,
            ..
        } if class_name == "CModel"
    ));
    assert!(matches!(
        r.read_object_tag().unwrap(),
        ObjectTag::BackRef { slot_index: 2, .. }
    ));

    // 2. Reject path traversal & detect CRC32 mismatch in ZIP entries
    assert!(write_zip_entries(&[("../evil", b"x")]).is_err());
    let mut tampered = write_zip_entries(&[("ok.txt", b"hello")]).unwrap();
    let pos = tampered.windows(5).position(|w| w == b"hello").unwrap();
    tampered[pos] ^= 0x01;
    assert_eq!(
        read_zip_entries(&tampered).unwrap_err().code,
        ErrorCode::CrcMismatch
    );

    // 3. Step-riser/tread stair detection + sloped roof extraction
    let mut mb = ModelBuilder::new();
    mb.add_quad_face(
        &[
            [0.0, 0.0, 0.0],
            [8.0, 0.0, 0.0],
            [8.0, 6.0, 0.0],
            [0.0, 6.0, 0.0],
        ],
        &[],
        [0.0, 0.0, 1.0],
        "",
        "",
        "",
    );
    for i in 0..6 {
        let z = (i + 1) as f64 * 0.17;
        let x0 = 1.0 + i as f64 * 0.28;
        let x1 = x0 + 0.28;
        mb.add_quad_face(
            &[[x0, 1.0, z], [x1, 1.0, z], [x1, 2.05, z], [x0, 2.05, z]],
            &[],
            [0.0, 0.0, 1.0],
            "",
            "",
            "",
        );
    }
    let slope_n = [0.0, -0.447_213_6, 0.894_427_2];
    mb.add_quad_face(
        &[
            [0.0, 0.0, 3.0],
            [8.0, 0.0, 3.0],
            [8.0, 3.0, 4.5],
            [0.0, 3.0, 4.5],
        ],
        &[],
        slope_n,
        "",
        "",
        "Roof",
    );
    let doc = read_skp(&mb.build_vff_skp("{24.0.0}")).unwrap();
    assert_eq!(doc.building.stairs.len(), 1);
    assert_eq!(doc.building.stairs[0].riser_count, 6);
    assert!(doc.building.roofs.iter().any(|rf| rf.pitch_deg > 20.0));
    assert_eq!(doc.file_report.orphaned_storey_refs, 0);
}

#[test]
fn classic_version_map_ignores_trailing_schema_zip() {
    let mut skp = Vec::new();
    skp.extend_from_slice(&FORMAT_MAGIC_BYTES);
    write_utf16_header_str(&mut skp, "{15.0.1}");
    skp.extend_from_slice(&[0x42u8; 16]);
    // Optional empty UTF-16LE string + 4-byte timestamp before CVersionMap.
    skp.extend_from_slice(&[0xFF, 0xFE, 0xFF, 0x00, 0x01, 0x02, 0x03, 0x04]);
    let expected_offset = skp.len();

    // Minimal CVersionMap + CMaterial + trailing embedded schema ZIP near EOF.
    let mut stream = Vec::new();
    stream.extend_from_slice(&[0xFF, 0xFF, 0x00, 0x00, 0x0B, 0x00]);
    stream.extend_from_slice(b"CVersionMap");
    write_utf16_header_str(&mut stream, "CFace");
    stream.extend_from_slice(&3u32.to_le_bytes());
    write_utf16_header_str(&mut stream, "CMaterial");
    stream.extend_from_slice(&12u32.to_le_bytes());
    // Trailing non-model schema ZIP near EOF (must NOT be misclassified as VFF).
    stream.extend_from_slice(&[0u8; 1024]);
    let schema_zip = write_zip_entries(&[
        ("Schemas/IFC2X3.xsd", b"<schema/>"),
        ("document.xml", b"<doc/>"),
    ])
    .unwrap();
    stream.extend_from_slice(&schema_zip);
    skp.extend_from_slice(&stream);

    let report = inspect_skp(&skp).expect("inspect classic v15 with trailing zip");
    assert_eq!(report.container_kind, ContainerKind::ClassicStream);
    assert_eq!(report.format_version, "15.0.1");
    assert_eq!(report.payload_offset, expected_offset);
    assert!(!report.has_lossless_chunk);
    assert!(report.entries.iter().any(|e| e.contains("CVersionMap")));

    let doc = read_skp(&skp).expect("read classic v15 with trailing zip");
    assert_eq!(doc.file_report.container_kind, ContainerKind::ClassicStream);
    assert_eq!(doc.file_report.orphaned_storey_refs, 0);
}

#[test]
fn mirrored_instance_winding_matches_world_normal() {
    use nimer_skp_codec::geometry::{cross3, dot3, flatten_scene, sub3};
    use nimer_skp_codec::model::{
        CComponentDefinition, CComponentInstance, CEdge, CEdgeUse, CFace, CLoop, CVertex,
        EntitySet, FileHeader, SkpScene,
    };

    let def_ents = EntitySet {
        vertices: vec![
            CVertex {
                id: 1,
                pos: [0.0, 0.0, 0.0],
            },
            CVertex {
                id: 2,
                pos: [2.0, 0.0, 0.0],
            },
            CVertex {
                id: 3,
                pos: [2.0, 3.0, 0.0],
            },
            CVertex {
                id: 4,
                pos: [0.0, 3.0, 0.0],
            },
        ],
        edges: vec![
            CEdge {
                id: 1,
                start: 1,
                end: 2,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: None,
            },
            CEdge {
                id: 2,
                start: 2,
                end: 3,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: None,
            },
            CEdge {
                id: 3,
                start: 3,
                end: 4,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: None,
            },
            CEdge {
                id: 4,
                start: 4,
                end: 1,
                soft: false,
                smooth: false,
                hidden: false,
                layer_id: None,
            },
        ],
        faces: vec![CFace {
            id: 1,
            plane: [0.0, 0.0, 1.0, 0.0],
            outer_loop: CLoop {
                edge_uses: vec![
                    CEdgeUse {
                        edge_id: 1,
                        reversed: false,
                    },
                    CEdgeUse {
                        edge_id: 2,
                        reversed: false,
                    },
                    CEdgeUse {
                        edge_id: 3,
                        reversed: false,
                    },
                    CEdgeUse {
                        edge_id: 4,
                        reversed: false,
                    },
                ],
            },
            inner_loops: Vec::new(),
            front_material_id: None,
            back_material_id: None,
            layer_id: None,
            uv_front: None,
            uv_back: None,
        }],
        instances: Vec::new(),
    };

    let mirrored_mat = [
        -1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        5.0, 0.0, 0.0, 1.0,
    ];
    let scene = SkpScene {
        header: FileHeader {
            container_kind: ContainerKind::VffZip,
            format_version: "24.0.0".to_string(),
            major_version: 24,
            minor_version: 0,
            build_version: 0,
            guid: "mirrored-test".to_string(),
            payload_offset: 0,
            header_bytes: 0,
        },
        layers: Vec::new(),
        materials: Vec::new(),
        definitions: vec![CComponentDefinition {
            id: "def-quad".to_string(),
            name: "Quad".to_string(),
            description: String::new(),
            is_group: false,
            entities: def_ents,
        }],
        entities: EntitySet {
            instances: vec![CComponentInstance {
                id: "inst-m".to_string(),
                name: "Mirrored".to_string(),
                definition_id: "def-quad".to_string(),
                transform: mirrored_mat,
                layer_id: None,
                material_id: None,
                is_group: false,
                hidden: false,
            }],
            ..EntitySet::default()
        },
        section_planes: Vec::new(),
        scenes: Vec::new(),
        dimensions: Vec::new(),
        texts: Vec::new(),
        metadata: Default::default(),
    };

    let (faces, stats) = flatten_scene(&scene);
    assert_eq!(stats.mirrored_instance_count, 1);
    assert_eq!(faces.len(), 1);
    let f = &faces[0];
    assert!(f.mirrored);
    assert!(f.indices.len() >= 6);
    for tri in f.indices.chunks_exact(3) {
        let a = f.vertices[tri[0] as usize];
        let b = f.vertices[tri[1] as usize];
        let c = f.vertices[tri[2] as usize];
        let tri_n = cross3(sub3(b, a), sub3(c, a));
        assert!(
            dot3(tri_n, f.normal) > 0.0,
            "triangle winding must agree with world normal (no double-flip): tri_n={tri_n:?}, face_n={:?}",
            f.normal
        );
    }
}

#[test]
fn same_sign_thin_wall_pairing_single_skin_shell_and_opening_hosting() {
    use nimer_skp_codec::architectural::extract_canonical_document;
    use nimer_skp_codec::container::DecodedContainer;
    use nimer_skp_codec::model::{
        CComponentDefinition, CComponentInstance, CEdge, CEdgeUse, CFace, CLoop, CVertex,
        EntitySet, FileHeader, SkpScene,
    };

    fn push_quad(
        ents: &mut EntitySet,
        pts: [[f64; 3]; 4],
        normal: [f64; 3],
        holes: Vec<Vec<[f64; 3]>>,
    ) {
        let mut add_ring = |ring: &[[f64; 3]]| -> CLoop {
            let base_v = (ents.vertices.len() + 1) as u32;
            for (i, &p) in ring.iter().enumerate() {
                ents.vertices.push(CVertex {
                    id: base_v + i as u32,
                    pos: p,
                });
            }
            let mut edge_uses = Vec::new();
            for i in 0..ring.len() {
                let eid = (ents.edges.len() + 1) as u32;
                ents.edges.push(CEdge {
                    id: eid,
                    start: base_v + i as u32,
                    end: base_v + ((i + 1) % ring.len()) as u32,
                    soft: false,
                    smooth: false,
                    hidden: false,
                    layer_id: None,
                });
                edge_uses.push(CEdgeUse {
                    edge_id: eid,
                    reversed: false,
                });
            }
            CLoop { edge_uses }
        };
        let outer_loop = add_ring(&pts);
        let inner_loops = holes.iter().map(|h| add_ring(h)).collect();
        let fid = (ents.faces.len() + 1) as u32;
        ents.faces.push(CFace {
            id: fid,
            plane: [normal[0], normal[1], normal[2], 0.0],
            outer_loop,
            inner_loops,
            front_material_id: None,
            back_material_id: None,
            layer_id: None,
            uv_front: None,
            uv_back: None,
        });
    }

    let mut ents = EntitySet::default();
    // Floor slab so storey elevation is 0.0.
    push_quad(
        &mut ents,
        [
            [0.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [20.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
        ],
        [0.0, 0.0, 1.0],
        Vec::new(),
    );
    // Short 0.42 m strip inserted BEFORE the two 20 m front faces (must NOT hijack pairing).
    push_quad(
        &mut ents,
        [
            [12.0, -0.37, 0.0],
            [12.42, -0.37, 0.0],
            [12.42, -0.37, 3.0],
            [12.0, -0.37, 3.0],
        ],
        [0.0, -1.0, 0.0],
        Vec::new(),
    );
    // Two parallel 20 m vertical faces separated by 0.051 m with SAME-sign normals (+Y).
    // Outer skin carries a window hole loop at x=[17.0, 18.2], z=[1.0, 2.2].
    push_quad(
        &mut ents,
        [
            [0.0, -0.0255, 0.0],
            [20.0, -0.0255, 0.0],
            [20.0, -0.0255, 3.5],
            [0.0, -0.0255, 3.5],
        ],
        [0.0, 1.0, 0.0],
        vec![vec![
            [17.0, -0.0255, 1.0],
            [18.2, -0.0255, 1.0],
            [18.2, -0.0255, 2.2],
            [17.0, -0.0255, 2.2],
        ]],
    );
    push_quad(
        &mut ents,
        [
            [0.0, 0.0255, 0.0],
            [20.0, 0.0255, 0.0],
            [20.0, 0.0255, 3.5],
            [0.0, 0.0255, 3.5],
        ],
        [0.0, 1.0, 0.0],
        Vec::new(),
    );
    // Duplicate parallel face 0.30 m behind the paired front wall (must NOT emit a duplicate shell wall).
    push_quad(
        &mut ents,
        [
            [4.0, 0.30, 0.0],
            [8.0, 0.30, 0.0],
            [8.0, 0.30, 3.0],
            [4.0, 0.30, 3.0],
        ],
        [0.0, 1.0, 0.0],
        Vec::new(),
    );
    // Unpaired long/tall rear single-skin shell wall (len=10 m, h=3.2 m, y=9.5 m).
    push_quad(
        &mut ents,
        [
            [0.0, 9.5, 0.0],
            [10.0, 9.5, 0.0],
            [10.0, 9.5, 3.2],
            [0.0, 9.5, 3.2],
        ],
        [0.0, -1.0, 0.0],
        Vec::new(),
    );

    // Door component definition (1.0 x 0.1 x 2.1 m).
    let mut door_ents = EntitySet::default();
    push_quad(
        &mut door_ents,
        [
            [-0.5, -0.05, 0.0],
            [0.5, -0.05, 0.0],
            [0.5, -0.05, 2.1],
            [-0.5, -0.05, 2.1],
        ],
        [0.0, -1.0, 0.0],
        Vec::new(),
    );
    let identity_at = |x: f64, y: f64| {
        [
            1.0, 0.0, 0.0, 0.0, //
            0.0, 1.0, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            x, y, 0.0, 1.0,
        ]
    };
    ents.instances.push(CComponentInstance {
        id: "inst-door-near".to_string(),
        name: "Door - near".to_string(),
        definition_id: "def-door".to_string(),
        transform: identity_at(5.0, 0.40),
        layer_id: None,
        material_id: None,
        is_group: false,
        hidden: false,
    });
    ents.instances.push(CComponentInstance {
        id: "inst-door-far".to_string(),
        name: "Door - far".to_string(),
        definition_id: "def-door".to_string(),
        transform: identity_at(5.0, 4.50),
        layer_id: None,
        material_id: None,
        is_group: false,
        hidden: false,
    });

    let scene = SkpScene {
        header: FileHeader {
            container_kind: ContainerKind::VffZip,
            format_version: "24.0.0".to_string(),
            major_version: 24,
            minor_version: 0,
            build_version: 0,
            guid: "thin-shell-test".to_string(),
            payload_offset: 0,
            header_bytes: 0,
        },
        layers: Vec::new(),
        materials: Vec::new(),
        definitions: vec![CComponentDefinition {
            id: "def-door".to_string(),
            name: "Door".to_string(),
            description: String::new(),
            is_group: false,
            entities: door_ents,
        }],
        entities: ents,
        section_planes: Vec::new(),
        scenes: Vec::new(),
        dimensions: Vec::new(),
        texts: Vec::new(),
        metadata: Default::default(),
    };

    let doc = extract_canonical_document(DecodedContainer {
        scene,
        entries: Vec::new(),
        has_lossless_chunk: false,
        warnings: Vec::new(),
    });

    // Exactly 2 walls: the paired 20 m x 0.051 m front wall and the 10 m single-skin rear shell wall.
    assert_eq!(
        doc.building.walls.len(),
        2,
        "walls={:?}",
        doc.building.walls
    );
    let front = doc
        .building
        .walls
        .iter()
        .find(|w| (w.thickness_m - 0.051).abs() < 0.002)
        .expect("paired 0.051 m front wall");
    let front_len = (front.line_xy[1][0] - front.line_xy[0][0])
        .hypot(front.line_xy[1][1] - front.line_xy[0][1]);
    assert!((front_len - 20.0).abs() < 1e-3, "front_len={front_len}");

    let shell = doc
        .building
        .walls
        .iter()
        .find(|w| (w.thickness_m - 0.15).abs() < 1e-3)
        .expect("single-skin 0.15 m rear shell wall");
    assert!(shell.is_external);
    assert_eq!(shell.structural_role, "exterior_wall");

    // Unhosted "Door - far" is dropped from openings (but kept in shapes);
    // "Door - near" projects cleanly onto front wall centerline; hole window sits inside [0, 20].
    assert_eq!(
        doc.building.openings.len(),
        2,
        "openings={:?}",
        doc.building.openings
    );
    assert!(doc.building.openings.iter().all(|o| !o.host_id.is_empty()));
    assert!(doc.building.openings.iter().all(|o| o.name != "Door - far"));
    assert!(doc.shapes.iter().any(|s| s.name == "Door - far"));

    let near = doc
        .building
        .openings
        .iter()
        .find(|o| o.name == "Door - near")
        .expect("hosted near door");
    assert_eq!(near.host_id, front.id);
    assert!(
        (near.position_xy[0] - 5.0).abs() < 1e-3 && near.position_xy[1].abs() < 1e-3,
        "pos={:?}",
        near.position_xy
    );
    let expected_off = (near.position_xy[0] - front.line_xy[0][0])
        .hypot(near.position_xy[1] - front.line_xy[0][1]);
    assert!(
        (near.offset_m - expected_off).abs() < 1e-2,
        "offset={} expected={expected_off}",
        near.offset_m
    );
    assert!((near.rotation_rad - front.angle_deg.to_radians()).abs() < 1e-6);

    let win = doc
        .building
        .openings
        .iter()
        .find(|o| o.kind == "window")
        .expect("hole-loop window");
    assert_eq!(win.host_id, front.id);
    assert!(win.offset_m >= 0.0 && win.offset_m <= front_len);
}
