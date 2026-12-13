# oxideav-stl

[![CI](https://github.com/OxideAV/oxideav-stl/actions/workflows/ci.yml/badge.svg)](https://github.com/OxideAV/oxideav-stl/actions/workflows/ci.yml) [![crates.io](https://img.shields.io/crates/v/oxideav-stl.svg)](https://crates.io/crates/oxideav-stl) [![docs.rs](https://docs.rs/oxideav-stl/badge.svg)](https://docs.rs/oxideav-stl) [![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Pure-Rust STL (stereolithography) ASCII + binary 3D mesh codec.

STL is the *de-facto* mesh-exchange format for additive manufacturing,
defined by 3D Systems' *StereoLithography Interface Specification*
(October 1989, revised 1995). It encodes a single triangulated surface
as either:

- **ASCII** — `solid <name> … facet normal nx ny nz / outer loop /
  vertex x y z (×3) / endloop / endfacet … endsolid <name>` — token
  grammar, whitespace-separated, case-insensitive keywords.
- **Binary** — 80-byte header + `uint32` triangle count + `N × 50`
  bytes per triangle (`float[3]` normal, three `float[3]` vertex
  coordinates, `uint16` attribute byte count).

This crate plugs into `oxideav-mesh3d` as both a decoder and an
encoder, mapping STL ↔ `Scene3D`:

| STL                                    | `Scene3D`                                                    |
| -------------------------------------- | ------------------------------------------------------------ |
| One file → one mesh                    | Single root `Node` → single `Mesh` → single `Primitive`      |
| `solid <name>` / `endsolid <name>`     | `Mesh::name`                                                 |
| Per-face normal                        | Per-vertex normal (3 copies per face)                        |
| Three `vertex x y z` per facet         | Three `[f32; 3]` entries in `Primitive::positions`           |
| Implicit Z-up                          | `Scene3D::up_axis = Axis::PosZ`                              |
| No unit                                | `Scene3D::unit = Unit::Millimetres` (slicer-default)         |
| Non-zero attribute byte count (binary) | `Mesh::extras["stl:per_face_attributes"] = <hex string>`     |

[Engineering notes](ENGINEERING.md) cover ASCII number formatting, face colours, mesh validation, topology checks and repair.

## Installation

The public API takes an `oxideav_mesh3d::Scene3D`. The default `registry`
feature enables framework integration. Enable `trace` for the
[JSON Lines trace format](docs/trace-contract.md).

```toml
[dependencies]
oxideav-stl = "0.0.4"
oxideav-mesh3d = "0.0.7"
```

## Usage

```rust
fn main() -> Result<(), Box<dyn std::error::Error>> {
    use oxideav_mesh3d::{Mesh3DDecoder, Mesh3DEncoder};
    use oxideav_stl::{StlDecoder, StlEncoder};

    let bytes = std::fs::read("cube.stl")?;
    let scene = StlDecoder::new().decode(&bytes)?;

    // ... edit `scene` ...

    let out = StlEncoder::new_binary().encode(&scene)?;
    std::fs::write("cube-out.stl", out)?;
    Ok(())
}
```

## Standalone build

`oxideav-core` is gated behind the default-on `registry` cargo
feature. Drop the framework dependency entirely with:

```toml
[dependencies]
oxideav-mesh3d = { version = "0.0.7", default-features = false }
oxideav-stl = { version = "0.0.4", default-features = false }
```

The encoder + decoder API stays available; the `register()` entry
point + `Mesh3DRegistry` plumbing disappear and the error type falls
back to `oxideav_mesh3d`'s crate-local enum.

## Format detection

A layered set of signals distinguishes ASCII from binary:

1. UTF-8 BOM and leading whitespace are stripped first.
2. Prefix must be `solid` followed by an ASCII whitespace byte —
   `solidWORKS` and other vendor-prefixed binary headers are rejected
   here.
3. A `\n`+optional-whitespace+`facet` token must appear in the first
   1 KiB.
4. Even when 1–3 all pass, the detector overrides to **binary** if
   the file length matches `84 + N*50` for the LE u32 count at offset
   80 (and `N > 0`). This catches CADKey-2002 / Microsoft / AutoCAD
   binary headers that embed a `\n facet` substring inside the
   80-byte vendor string.

## Materialise per-object default colour and material

Materialise Magics writes per-object default tokens into the 80-byte
binary STL header as ASCII lines:

```text
COLOR=R G B A
MATERIAL=Ar Ag Ab Sa Dr Dg Db Sd Sr Sg Sb Ss
```

Either or both are picked up on decode and surfaced on
`Primitive::extras["stl:default_color"]` (4-element `u8` JSON array)
and `Primitive::extras["stl:default_material"]` (12-element `u8` JSON
array). The encoder rebuilds a Materialise-compatible header on
re-emit when either key is set, so the round-trip is faithful. These
defaults are what per-face slots whose Materialise "valid" bit reports
"use default" refer back to.

## Multi-`solid` ASCII files

Older Pro/E + AutoCAD exporters concatenate multiple `solid NAME …
endsolid NAME` blocks into a single `.stl`. Each block becomes its
own `Mesh` in the resulting `Scene3D`, with one root `Node` per mesh
attached to the scene's `roots` list in source order. The encoder
mirrors this on output.

## License

MIT — see [LICENSE](LICENSE).
