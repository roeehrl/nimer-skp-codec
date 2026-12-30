//! WebAssembly bindings (`--features wasm`) exposing inspect, read, convert,
//! and VFF write operations to browser and JS hosts.

use wasm_bindgen::prelude::*;

use crate::export::{export_glb, export_ifc4, export_svg};
use crate::model::CanonicalDocument;
use crate::writer::write_skp_vff;
use crate::{inspect_skp, read_skp};

#[wasm_bindgen]
pub fn inspect_skp_json(bytes: &[u8]) -> Result<String, JsValue> {
    let report = inspect_skp(bytes).map_err(|e| JsValue::from_str(&e.to_json_string()))?;
    serde_json::to_string(&report).map_err(|e| JsValue::from_str(&e.to_string()))
}

#[wasm_bindgen]
pub fn read_skp_json(bytes: &[u8]) -> Result<String, JsValue> {
    let doc = read_skp(bytes).map_err(|e| JsValue::from_str(&e.to_json_string()))?;
    serde_json::to_string(&doc).map_err(|e| JsValue::from_str(&e.to_string()))
}

#[wasm_bindgen]
pub fn convert_skp_to_glb(bytes: &[u8]) -> Result<Vec<u8>, JsValue> {
    let doc = read_skp(bytes).map_err(|e| JsValue::from_str(&e.to_json_string()))?;
    export_glb(&doc).map_err(|e| JsValue::from_str(&e.to_json_string()))
}

#[wasm_bindgen]
pub fn convert_skp_to_ifc4(bytes: &[u8]) -> Result<String, JsValue> {
    let doc = read_skp(bytes).map_err(|e| JsValue::from_str(&e.to_json_string()))?;
    export_ifc4(&doc).map_err(|e| JsValue::from_str(&e.to_json_string()))
}

#[wasm_bindgen]
pub fn convert_skp_to_svg(bytes: &[u8], storey_id: Option<String>) -> Result<String, JsValue> {
    let doc = read_skp(bytes).map_err(|e| JsValue::from_str(&e.to_json_string()))?;
    export_svg(&doc, storey_id.as_deref()).map_err(|e| JsValue::from_str(&e.to_json_string()))
}

#[wasm_bindgen]
pub fn write_skp_from_json(canonical_json: &str) -> Result<Vec<u8>, JsValue> {
    let doc: CanonicalDocument =
        serde_json::from_str(canonical_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
    write_skp_vff(&doc).map_err(|e| JsValue::from_str(&e.to_json_string()))
}
