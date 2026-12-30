# Architecture of `nimer-skp-codec`

## Clean-Room Sources & Public Specifications

All container and stream parsers are implemented from public specifications and
synthetically generated in-code test fixtures:

- **Microsoft `[MS-CFB]`** (Compound File Binary File Format): header, DIFAT,
  FAT, MiniFAT, mini-stream, and directory entry tree traversal (`src/cfb.rs`).
- **Microsoft MFC Technical Note 2** (`CArchive` serialization format):
  `wNullTag (0x0000)`, `wNewClassTag (0xFFFF)`, `wClassTag (0x8000)`,
  `wBigObjectTag (0x7FFF)`, `dwBigClassTag (0x80000000)`, 16/32/64-bit
  `ReadCount`, UTF-16LE strings, and 1-based object table registration prior to
  member deserialization (`src/carchive.rs`).
- **ZIP File Format Specification (APPNOTE.TXT)** with DEFLATE (method 8) and
  CRC-32 verification (`src/zip_io.rs`).
- **XML 1.0** descriptor parsing and escaping (`src/xml.rs`).
- **glTF 2.0** binary container (`GLB`), **IFC4** (`ISO-10303-21`), and **SVG 1.1**
  (`src/export.rs`).

## Pipeline

```text
.skp bytes
  │
  ▼
container.rs (header magic, version triple, GUID, encryption checks)
  ├── VFF / ZIP (v2021+)     ──► zip_io.rs ──► model.dat TLV + materials/*.xml + meta/*
  ├── Classic [MS-CFB]       ──► cfb.rs    ──► carchive.rs (MFC object graph)
  └── Classic raw CArchive   ────────────────► carchive.rs (MFC object graph)
  │
  ▼
SkpScene (SI metres, topological B-Rep loops, component definitions & instances)
  │
  ▼
geometry.rs (Mat4 with homogeneous m[15] divisor, mirrored det < 0 flip, hole bridging, ear-clipping)
  │
  ▼
architectural.rs (storey clustering, z + 1.10 m wall slicing, openings, fixtures, spaces, shapes)
  │
  ▼
CanonicalDocument (schema_version, units: "m", building, shapes, dimensions, spot_elevations, file_report)
  ├── export_glb()
  ├── export_ifc4()
  ├── export_svg()
  └── write_skp_vff()  ──► clean VFF/ZIP with model.dat TLV + lossless 0xFF10 chunk
```

## Module Map

| Module | Responsibility |
| --- | --- |
| `src/error.rs` | Structured bilingual (`message_he`, `message_en`) error enum |
| `src/cfb.rs` | Clean-room `[MS-CFB]` v3/v4 compound file reader |
| `src/zip_io.rs` | Bounded CRC-32-verified ZIP reader and deterministic writer |
| `src/xml.rs` | Minimal XML material descriptor parser and formatter |
| `src/carchive.rs` | Clean-room MFC `CArchive` reader and synthetic test writer |
| `src/model.rs` | Topological B-Rep types and `CanonicalDocument` envelope |
| `src/container.rs` | Magic header parser, dispatcher, TLV & `CArchive` decoders |
| `src/geometry.rs` | Homogeneous 4×4 transforms, winding flip, hole bridging, triangulation |
| `src/architectural.rs` | Storey clustering, wall section cuts, opening/fixture/space extraction |
| `src/export.rs` | GLB, IFC4 STEP, and 2D floor-plan SVG exporters |
| `src/writer.rs` | VFF / ZIP `.skp` writer with lossless `0xFF10` chunk |
| `src/wasm.rs` | Optional `wasm-bindgen` exports (`--features wasm`) |
| `src/main.rs` | CLI (`inspect`, `read`, `convert`, `write`) |

## Safety Bounds

- ZIP extraction caps default to 64 MiB per entry and 256 MiB cumulative.
- Path traversal (`..`, absolute paths, null bytes) is rejected inside ZIP archives.
- `[MS-CFB]` FAT and MiniFAT chain walkers enforce cycle/step caps.
- Component instance recursion is guarded against cycles and capped at depth 64.
- Encrypted or DRM-flagged containers fail explicitly with structured errors.
