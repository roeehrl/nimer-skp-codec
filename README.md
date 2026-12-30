# nimer-skp-codec

Clean-room Rust and WebAssembly library and CLI that opens and saves `.skp`
binary container files, tessellates planar B-Rep faces with inner hole loops,
extracts 2D architectural floor-plan section cuts into canonical JSON, and
exports `.glb` (glTF 2.0), IFC4 STEP, and 2D floor-plan `.svg`.

> This project is an independent open-source software implementation and is not
> affiliated with, sponsored by, or endorsed by any third-party CAD or BIM
> software vendor. See [DISCLAIMER.md](DISCLAIMER.md) and [NOTICE](NOTICE).

## Capabilities

- **Container Dispatcher (`src/container.rs`):**
  - Parses UTF-16LE length-prefixed header blocks (`0xFF 0xFE 0xFF <len>`),
    format version `{major.minor.build}`, and 16-byte GUID.
  - **Modern VFF / ZIP (v2021+):** Clean-room ZIP/DEFLATE reader (`src/zip_io.rs`)
    with CRC-32 validation, 64 MiB per-entry / 256 MiB total safe bounds,
    `model.dat` TLV record decoding, `materials/*.xml` descriptors, and `meta/*`
    metadata.
  - **Classic `[MS-CFB]` & MFC `CArchive` (v3–v2020):** Clean-room `[MS-CFB]`
    v3/v4 reader (`src/cfb.rs`) and MFC `CArchive` object-graph decoder
    (`src/carchive.rs`) supporting `wNullTag`, `wNewClassTag`, `wClassTag`,
    `wBigObjectTag`, `dwBigClassTag`, 16/32/64-bit `ReadCount`, UTF-16LE strings,
    and 1-based pre-registered object tables.
  - Structured bilingual (`message_he`, `message_en`) errors on encrypted,
    truncated, or corrupt files.
- **Topological B-Rep & Transform Flattening (`src/geometry.rs`, `src/model.rs`):**
  - Converts internal inch coordinates (`× 0.0254`) to canonical SI metres.
  - Full column-major 4×4 matrix propagation with homogeneous `m[15]` scale
    division and triangle winding flip + normal negation when `det3x3(M) < 0`.
  - Constrained planar triangulation with multi-hole bridging (Eberly/Held) and
    ear-clipping so window and door openings cut crisp holes.
  - Inherited parent layer/tag and material resolution across nested groups and
    component instances.
- **Architectural & Section-Cut Extractor (`src/architectural.rs`):**
  - Clusters horizontal floor surfaces into ordered `Storey` records.
  - Slices vertical walls at `z_storey + 1.10 m`, pairing opposite parallel
    faces (`0.06 m .. 0.65 m`) while preserving true non-Manhattan angles (only
    snapping `< 0.23°` micro-jitter).
  - Extracts hosted `Opening`s (doors, windows, voids), `Slab`s, `Roof`s,
    `Stair`s, `Railing`s, closed `Space`s, `FreeShape` `FaceSet`s, `dimensions`,
    `spot_elevations`, and specific Hebrew/English classified `Fixture`s with
    zero orphaned `storey_id` references.
- **Exporters & VFF Writer (`src/export.rs`, `src/writer.rs`):**
  - Binary glTF 2.0 (`.glb`) with PBR material colors/opacity, normals, and node extras.
  - IFC4 STEP (`ISO-10303-21`) with project hierarchy, walls, openings, doors, windows, slabs, roofs, and spaces.
  - 2D architectural floor-plan SVG with RTL-friendly Hebrew room labels.
  - Clean VFF / ZIP `.skp` writer with lossless round-trip TLV chunk (`0xFF10`).

## CLI Usage

```sh
# Inspect container metadata and entity counts
nimer-skp-codec inspect model.skp --json

# Read and extract canonical JSON
nimer-skp-codec read model.skp --out canonical.json --json

# Convert to GLB, IFC4 STEP, or 2D floor-plan SVG
nimer-skp-codec convert model.skp --format glb --out model.glb
nimer-skp-codec convert model.skp --format ifc4 --out model.ifc
nimer-skp-codec convert model.skp --format svg --out plan.svg --storey lvl-0

# Write a clean VFF .skp file from canonical JSON
nimer-skp-codec write canonical.json --out roundtrip.skp
```

## WebAssembly

Build the `wasm32-unknown-unknown` library module with the `wasm` feature:

```sh
cargo build --lib --target wasm32-unknown-unknown --features wasm --release
```

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
