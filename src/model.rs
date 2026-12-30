//! Topological B-Rep scene graph and canonical architectural JSON envelope types.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

/// Canonical SI metres conversion factor from internal inch storage.
pub const INCH_TO_M: f64 = 0.0254;

/// Current canonical document schema version.
pub const SCHEMA_VERSION: &str = "1.0.0";

/// Current codec engine version.
pub const ENGINE_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Container family detected during header inspection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ContainerKind {
    VffZip,
    ClassicCfb,
    ClassicStream,
}

/// Parsed file header metadata.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FileHeader {
    pub container_kind: ContainerKind,
    pub format_version: String,
    pub major_version: u32,
    pub minor_version: u32,
    pub build_version: u32,
    pub guid: String,
    pub header_bytes: usize,
    pub payload_offset: usize,
}

/// Tag / Layer definition (`CLayer`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Layer {
    pub id: String,
    pub name: String,
    #[serde(default = "default_true")]
    pub visible: bool,
    #[serde(default = "default_layer_rgba")]
    pub rgba: [u8; 4],
}

fn default_true() -> bool {
    true
}

fn default_layer_rgba() -> [u8; 4] {
    [128, 128, 128, 255]
}

/// Material definition (`CMaterial`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Material {
    pub id: String,
    pub name: String,
    #[serde(default = "default_mat_rgba")]
    pub rgba: [u8; 4],
    #[serde(default = "default_one")]
    pub opacity: f64,
}

fn default_mat_rgba() -> [u8; 4] {
    [204, 204, 204, 255]
}

fn default_one() -> f64 {
    1.0
}

/// 3D vertex in SI metres (`CVertex`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CVertex {
    pub id: u32,
    pub pos: [f64; 3],
}

/// Topological edge (`CEdge`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CEdge {
    pub id: u32,
    pub start: u32,
    pub end: u32,
    #[serde(default)]
    pub soft: bool,
    #[serde(default)]
    pub smooth: bool,
    #[serde(default)]
    pub hidden: bool,
    #[serde(default)]
    pub layer_id: Option<String>,
}

/// Oriented half-edge reference (`CEdgeUse`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CEdgeUse {
    pub edge_id: u32,
    #[serde(default)]
    pub reversed: bool,
}

/// Ordered closed boundary ring (`CLoop`).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CLoop {
    pub edge_uses: Vec<CEdgeUse>,
}

/// UV mapping metadata on one side of a face.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FaceUv {
    #[serde(default)]
    pub scale: [f64; 2],
    #[serde(default)]
    pub offset: [f64; 2],
    #[serde(default)]
    pub rotation_rad: f64,
}

/// Planar topological face (`CFace`) with outer loop and all inner hole loops.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CFace {
    pub id: u32,
    /// Plane equation `ax + by + cz + d = 0` in SI metres (local definition space).
    #[serde(default)]
    pub plane: [f64; 4],
    pub outer_loop: CLoop,
    #[serde(default)]
    pub inner_loops: Vec<CLoop>,
    #[serde(default)]
    pub front_material_id: Option<String>,
    #[serde(default)]
    pub back_material_id: Option<String>,
    #[serde(default)]
    pub layer_id: Option<String>,
    #[serde(default)]
    pub uv_front: Option<FaceUv>,
    #[serde(default)]
    pub uv_back: Option<FaceUv>,
}

/// Entity container shared by the root model and every `CComponentDefinition`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EntitySet {
    #[serde(default)]
    pub vertices: Vec<CVertex>,
    #[serde(default)]
    pub edges: Vec<CEdge>,
    #[serde(default)]
    pub faces: Vec<CFace>,
    #[serde(default)]
    pub instances: Vec<CComponentInstance>,
}

/// Reusable definition (`CComponentDefinition`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CComponentDefinition {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub is_group: bool,
    #[serde(default)]
    pub entities: EntitySet,
}

/// Placed component instance or group (`CComponentInstance` / `CGroup`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CComponentInstance {
    pub id: String,
    pub name: String,
    pub definition_id: String,
    /// Column-major 4×4 transformation matrix (translation entries in SI metres).
    #[serde(default = "identity_mat4")]
    pub transform: [f64; 16],
    #[serde(default)]
    pub layer_id: Option<String>,
    #[serde(default)]
    pub material_id: Option<String>,
    #[serde(default)]
    pub is_group: bool,
    #[serde(default)]
    pub hidden: bool,
}

pub fn identity_mat4() -> [f64; 16] {
    [
        1.0, 0.0, 0.0, 0.0, // col 0
        0.0, 1.0, 0.0, 0.0, // col 1
        0.0, 0.0, 1.0, 0.0, // col 2
        0.0, 0.0, 0.0, 1.0, // col 3
    ]
}

/// Section cut plane (`CSectionPlane`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SectionPlane {
    pub id: String,
    pub name: String,
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    #[serde(default)]
    pub active: bool,
}

/// Saved camera / scene preset (`CCamera`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CameraScene {
    pub id: String,
    pub name: String,
    pub eye: [f64; 3],
    pub target: [f64; 3],
    #[serde(default = "default_up")]
    pub up: [f64; 3],
    #[serde(default = "default_fov")]
    pub fov_deg: f64,
    #[serde(default)]
    pub perspective: bool,
}

fn default_up() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

fn default_fov() -> f64 {
    35.0
}

/// Linear dimension annotation (`CDimension`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DimensionRecord {
    pub id: String,
    pub start: [f64; 3],
    pub end: [f64; 3],
    #[serde(default)]
    pub offset: [f64; 3],
    #[serde(default)]
    pub value_m: f64,
    #[serde(default)]
    pub text: String,
    #[serde(default)]
    pub layer_id: Option<String>,
    #[serde(default)]
    pub storey_id: Option<String>,
}

/// 3D / screen text callout (`CText3d`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Text3dRecord {
    pub id: String,
    pub text: String,
    pub position: [f64; 3],
    #[serde(default = "default_text_height")]
    pub height_m: f64,
    #[serde(default)]
    pub layer_id: Option<String>,
    #[serde(default)]
    pub storey_id: Option<String>,
}

fn default_text_height() -> f64 {
    0.25
}

/// Complete decoded intermediate scene graph before architectural extraction.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SkpScene {
    pub header: FileHeader,
    #[serde(default)]
    pub layers: Vec<Layer>,
    #[serde(default)]
    pub materials: Vec<Material>,
    #[serde(default)]
    pub definitions: Vec<CComponentDefinition>,
    #[serde(default)]
    pub entities: EntitySet,
    #[serde(default)]
    pub section_planes: Vec<SectionPlane>,
    #[serde(default)]
    pub scenes: Vec<CameraScene>,
    #[serde(default)]
    pub dimensions: Vec<DimensionRecord>,
    #[serde(default)]
    pub texts: Vec<Text3dRecord>,
    #[serde(default)]
    pub metadata: BTreeMap<String, String>,
}

// ============================================================================
// World-space flattened tessellated mesh primitives
// ============================================================================

/// Flattened edge preserving topological display flags.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorldEdge {
    pub start: [f64; 3],
    pub end: [f64; 3],
    #[serde(default)]
    pub soft: bool,
    #[serde(default)]
    pub smooth: bool,
    #[serde(default)]
    pub hidden: bool,
    #[serde(default)]
    pub layer_id: Option<String>,
}

/// Tessellated planar face in world SI metres.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorldFace {
    pub id: String,
    pub source_face_id: u32,
    pub normal: [f64; 3],
    pub outer_ring: Vec<[f64; 3]>,
    pub inner_rings: Vec<Vec<[f64; 3]>>,
    pub vertices: Vec<[f64; 3]>,
    pub indices: Vec<u32>,
    pub front_material_id: Option<String>,
    pub back_material_id: Option<String>,
    pub layer_id: Option<String>,
    pub component_path: String,
    pub definition_name: String,
    pub instance_name: String,
    pub mirrored: bool,
    pub edges: Vec<WorldEdge>,
}

// ============================================================================
// Canonical architectural JSON envelope (compatible with downstream BIM pipelines)
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BilingualText {
    pub he: String,
    pub en: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Storey {
    pub id: String,
    pub name: BilingualText,
    pub order: i32,
    pub elevation_m: f64,
    pub floor_to_floor_m: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Wall {
    pub id: String,
    pub name: String,
    pub storey_id: String,
    /// Two or more `[x, y]` axis points in SI metres.
    pub line_xy: Vec<[f64; 2]>,
    pub thickness_m: f64,
    pub base_offset_m: f64,
    pub height_m: f64,
    pub angle_deg: f64,
    pub is_external: bool,
    pub structural_role: String,
    #[serde(default)]
    pub material_id: Option<String>,
    #[serde(default)]
    pub layer_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Opening {
    pub id: String,
    pub name: String,
    pub kind: String, // "door" | "window" | "void"
    pub storey_id: String,
    pub host_id: String,
    pub position_xy: [f64; 2],
    pub offset_m: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub sill_m: f64,
    pub rotation_rad: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slab {
    pub id: String,
    pub name: String,
    pub kind: String, // "floor" | "ceiling" | "landing"
    pub storey_id: String,
    pub polygon_xy: Vec<[f64; 2]>,
    #[serde(default)]
    pub holes_xy: Vec<Vec<[f64; 2]>>,
    pub thickness_m: f64,
    pub elevation_offset_m: f64,
    #[serde(default)]
    pub material_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Roof {
    pub id: String,
    pub name: String,
    pub storey_id: String,
    pub polygon_xy: Vec<[f64; 2]>,
    pub thickness_m: f64,
    pub elevation_m: f64,
    pub pitch_deg: f64,
    #[serde(default)]
    pub material_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Stair {
    pub id: String,
    pub name: String,
    pub storey_id: String,
    pub line_xy: Vec<[f64; 2]>,
    pub polygon_xy: Vec<[f64; 2]>,
    pub riser_count: u32,
    pub riser_height_m: f64,
    pub tread_depth_m: f64,
    pub width_m: f64,
    pub height_m: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Railing {
    pub id: String,
    pub name: String,
    pub storey_id: String,
    pub line_xy: Vec<[f64; 2]>,
    pub height_m: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Fixture {
    pub id: String,
    pub name: String,
    pub storey_id: String,
    pub fixture_kind: String,
    pub position_xy: [f64; 2],
    pub width_m: f64,
    pub depth_m: f64,
    pub height_m: f64,
    pub sill_m: f64,
    pub rotation_rad: f64,
    #[serde(default)]
    pub definition_name: String,
    #[serde(default)]
    pub layer_id: Option<String>,
    #[serde(default)]
    pub material_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Space {
    pub id: String,
    pub name: String,
    pub storey_id: String,
    pub polygon_xy: Vec<[f64; 2]>,
    pub area_sqm: f64,
    pub height_m: f64,
    pub use_kind: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpotElevation {
    pub id: String,
    pub storey_id: String,
    pub position_xy: [f64; 2],
    pub elevation_m: f64,
    pub label: String,
}

/// Free-form 3D shape (`FaceSet`) preserving crisp/soft/smooth edge flags and front/back materials.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FreeShape {
    pub id: String,
    pub name: String,
    pub kind: String, // "face_set"
    #[serde(default)]
    pub storey_id: Option<String>,
    #[serde(default)]
    pub layer_id: Option<String>,
    #[serde(default)]
    pub front_material_id: Option<String>,
    #[serde(default)]
    pub back_material_id: Option<String>,
    #[serde(default)]
    pub mirrored: bool,
    pub positions: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub indices: Vec<u32>,
    #[serde(default)]
    pub edges: Vec<WorldEdge>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Building {
    #[serde(default)]
    pub storeys: Vec<Storey>,
    #[serde(default)]
    pub walls: Vec<Wall>,
    #[serde(default)]
    pub openings: Vec<Opening>,
    #[serde(default)]
    pub slabs: Vec<Slab>,
    #[serde(default)]
    pub roofs: Vec<Roof>,
    #[serde(default)]
    pub stairs: Vec<Stair>,
    #[serde(default)]
    pub railings: Vec<Railing>,
    #[serde(default)]
    pub fixtures: Vec<Fixture>,
    #[serde(default)]
    pub spaces: Vec<Space>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FileReport {
    pub container_kind: ContainerKind,
    pub format_version: String,
    pub guid: String,
    pub entry_count: usize,
    pub face_count: usize,
    pub triangle_count: usize,
    pub edge_count: usize,
    pub instance_count: usize,
    pub mirrored_instance_count: usize,
    pub inner_hole_loop_count: usize,
    pub orphaned_storey_refs: usize,
    #[serde(default)]
    pub warnings: Vec<String>,
}

/// Canonical JSON output emitted by `read` and consumed by `write`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CanonicalDocument {
    pub schema_version: String,
    pub engine_version: String,
    pub source_format: String,
    pub format_version: String,
    pub units: String,
    #[serde(default)]
    pub layers: Vec<Layer>,
    #[serde(default)]
    pub materials: Vec<Material>,
    #[serde(default)]
    pub section_planes: Vec<SectionPlane>,
    #[serde(default)]
    pub scenes: Vec<CameraScene>,
    pub building: Building,
    #[serde(default)]
    pub shapes: Vec<FreeShape>,
    #[serde(default)]
    pub dimensions: Vec<DimensionRecord>,
    #[serde(default)]
    pub spot_elevations: Vec<SpotElevation>,
    #[serde(default)]
    pub texts: Vec<Text3dRecord>,
    pub file_report: FileReport,
    /// Optional preserved source B-Rep scene graph enabling 100% lossless VFF round-trips.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_scene: Option<SkpScene>,
}

/// Compact summary emitted by `inspect`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InspectReport {
    pub container_kind: ContainerKind,
    pub format_version: String,
    pub major_version: u32,
    pub minor_version: u32,
    pub build_version: u32,
    pub guid: String,
    pub payload_offset: usize,
    pub entry_count: usize,
    pub entries: Vec<String>,
    pub layer_count: usize,
    pub material_count: usize,
    pub definition_count: usize,
    pub face_count: usize,
    pub instance_count: usize,
    pub inner_hole_loop_count: usize,
    pub section_plane_count: usize,
    pub scene_count: usize,
    pub has_lossless_chunk: bool,
    pub warnings: Vec<String>,
}
