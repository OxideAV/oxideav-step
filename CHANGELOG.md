# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

## [0.0.9](https://github.com/OxideAV/oxideav-step/compare/v0.0.8...v0.0.9) - 2027-01-01

### Fixed

- refine revolved cones per face and handle offsets across the torus axis

## [0.0.8](https://github.com/OxideAV/oxideav-step/compare/v0.0.7...v0.0.8) - 2026-12-28

### Other

- Take any 0.0 oxideav-ifc from 0.0.8 on

## [0.0.7](https://github.com/OxideAV/oxideav-step/compare/v0.0.6...v0.0.7) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.6](https://github.com/OxideAV/oxideav-step/compare/v0.0.5...v0.0.6) - 2026-12-26

### Other

- Charge curved-face refinement to the work budget on oxideav-ifc 0.0.8

### Fixed

- Hostile input: the refinement of curved faces is charged to the work allowance. It costs time by the triangle (0.2–0.9 µs), and a file pays nothing for another use of a face: 13 kB listing one sphere patch 2 000 times made 28 million triangles in 24 s, bounded only by `GeometryLimits::max_triangles`. Each curved face is now charged 4 work units per triangle it produced, and may produce no more than the remaining allowance pays for (a per-face triangle limit set before it is meshed). A file using one sphere face 20 to 2 000 times — as a face of one shell, through that many shells or representation items, or as faces of their own on one loop — ends with `Error::LimitExceeded` in 0.06–0.11 s (0.2 s for a torus patch).

### Changed

- Requires `oxideav-ifc` 0.0.8 (per-face triangle limits and reports; refinement 3–4.5 times faster per triangle; toothed loops swept; holes crossing the outer loop of a curved face refused; half the tolerance-derived step on spheres, tori and B-spline patches, so those faces come out with more triangles: `sphere_seam` 52 904, `spindle_torus` 72 404).
- Ordinary models stay well inside the allowance at the default tolerance: of the bundled fixtures and the seven NIST models, the largest shares are 30.5 % (`spindle_torus`, 2 kB), 22.6 % (`sphere_seam`), 15.3 % (NIST FTC-11) and 13.2 % (NIST CTC-01). A tiny file has about 250 000 triangles of curved-face refinement.
- A mesh finer than the default asked for through `ReadOptions::tolerance` is charged proportionally less per triangle (down to a sixteenth), so a caller's density does not turn an ordinary file into a refused one.
- A curved face whose refinement was stopped by a triangle limit that was paid for (the kernel's 200 000 per face, or the room left under `max_triangles`) is kept and reported with a "coarser than the tolerance" warning: it is closed along its boundary, so the shell stays watertight. A face the allowance cannot pay for is dropped and the read ends with the limit error.

### Added

- `geom::WorkBudget::remaining` and `geom::Geo::remaining`: the work units left.
- Tests (`tests/hostile.rs`, five, generated in the test): a sphere read once and its share of the allowance; the sphere face used 20 and 2 000 times four ways; a face the remaining budget cannot pay for; a face cut short by the triangle limit; a finer tolerance on the same file.

## [0.0.5](https://github.com/OxideAV/oxideav-step/compare/v0.0.4...v0.0.5) - 2026-12-26

### Other

- Meter face triangulation by boundary points alone on oxideav-ifc 0.0.7

### Fixed

- Curved faces bounded by very large loops are no longer skipped: a 50 000-point loop on a cylinder is meshed (0.05 s for the read; a 400 000-point one in 0.45 s). The reader used to attempt a curved face only when the work allowance also covered a quadratic refusal of its loop, which dropped loops of more than about 43 000 written-out points with a "boundary loop too large to triangulate within the work budget" warning.

### Changed

- Requires `oxideav-ifc` 0.0.7, whose face triangulator meshes or refuses a loop in time linear in its boundary points on every path (re-measured at 3 000 to 400 000 points: plane faces 0.4–1.3 µs per point; refused loops on a cylinder, sphere or torus 0.05–3.0 µs per point — 400 000 random points on a cylinder are refused in 0.86 s, 20 s with 0.0.6; small plane faces whose hole repeats or crosses the outer loop 0.3–0.55 µs per point, 0.11 s a face with 0.0.6).
- Face triangulation is metered by boundary points only: 64 work units per point of a plane face, 128 per point of a curved face. The quadratic pre-check for curved faces and the cubic charge for refused small plane faces with holes are gone. The per-file work allowance and the memory bounds are unchanged; many faces sharing one large loop still end the read with `Error::LimitExceeded`.
- With the stricter kernel a plane face whose ring crosses itself or whose hole lies outside its outer loop is skipped with a warning (the rest of the shell is kept).

## [0.0.4](https://github.com/OxideAV/oxideav-step/compare/v0.0.3...v0.0.4) - 2026-12-26

### Other

- Meter face triangulation by its measured cost on oxideav-ifc 0.0.6

### Fixed

- Faces bounded by very large loops are no longer skipped. The triangulation of a face is metered by its boundary point count (64 work units per point) instead of the square of it, following the measured cost of the `oxideav-ifc` 0.0.6 triangulator (0.9–1.3 µs per point up to 400 000 points; 0.0.5 took 3.7 s for a 50 000-point comb). A plane face with a 60 000-point loop, or with 100 000 points on its outer loop and as many on a hole, is now meshed; before, the "boundary loop too large to triangulate within the work budget" warning dropped it.
- Hostile input: a plane face of at most 1 024 boundary points whose hole crosses or repeats the outer loop is rejected by the kernel in time cubic in the point count (up to 0.11 s a face). That cost is now charged when it happens; 2 000 such faces sharing one loop are refused in under 0.1 s (they kept the reader busy for 45 s).

### Changed

- Requires `oxideav-ifc` 0.0.6.
- A curved face is attempted only when the work allowance would also cover a rejection of its loop, which is still quadratic in the point count (0.12–0.26 ns · n²: 2 s at 100 000 points, 20 s at 400 000). Loops of up to about 9 800 points always fit, about 43 000 when the points are written out in the file; a meshed face is charged the linear cost only.

## [0.0.3](https://github.com/OxideAV/oxideav-step/compare/v0.0.2...v0.0.3) - 2026-12-25

### Other

- Scene mapping: linear colour split, indexed and capped overrides, node limit
- Meter geometry work so hostile files cannot stall or bloat a read

### Fixed

- Fuzz harness: `StepLimits` is built with `Default` + `with_*` (the record is `#[non_exhaustive]` since `oxideav-ifc` 0.0.5), so the scheduled fuzz job builds again.
- Hostile input, reader: a small file that names the same instances over and over could keep the reader busy for a time (and a warning list) unrelated to its size — a style list naming one nested style assignment several times at each of 12 levels never finished; a shell, face or bound listed many times, nested tessellated shells or composite curves fanning out, and many representations sharing one large shell grew polynomially. Geometry and structure work is now metered against an allowance proportional to the file size (instances + parameter values); a read that exceeds it fails with `Error::LimitExceeded`. The colour look-up of one styled item visits at most 256 style entities.
- Hostile input, reader: the warning list is capped (1000 entries plus a closing note); layer names, item / product / occurrence names copied per use are metered; a mesher holds at most three vertices per budgeted triangle.
- A boundary loop whose triangulation the remaining allowance cannot cover (the cost is metered by the square of the loop's vertex count) is skipped with a warning instead of stalling the read.
- Hostile input, scene mapping: per-occurrence colour variants are capped (20 M triangles of recoloured mesh copies; a cap on the matching work), names copied into nodes are capped at 256 MiB; when a cap drops overrides the scene extras carry `step:colour_overrides_dropped`, and `step:nodes_truncated` when the node cap cut the assembly.

### Changed

- Scene mapping: a shape with one colour per face is split into primitives in linear time (was quadratic in the number of colours: 220 ms → 16 ms for 32 000 colours); context-dependent colours are matched through an index instead of a scan per node, and the part's face set is built once (a 2 M-node assembly with 20 000 context colours: 40 s → 0.34 s).
- A `coordinates_list` shared by several tessellated items of a representation is parsed once; representation-context units are resolved once per context; a curve that failed to resolve is not retried.

### Added

- `GeometryLimits::max_nodes` / `with_max_nodes` (default 2 000 000, the previous fixed cap) and `scene_from_model_with(model, &limits)`; `StepDecoder` applies the limit of its options.
- Fuzz target `decode_scene` (the registry decoder: reader + model → scene mapping).

## [0.0.2](https://github.com/OxideAV/oxideav-step/compare/v0.0.1...v0.0.2) - 2026-11-07

### Other

- API hygiene: non_exhaustive model/option records, hide internal geometry/schema layers
- edition 2024, MSRV 1.95

### Changed

- API hygiene: `Error`, `ApSchema`, `ReadOptions`, `Tolerance`, `GeometryLimits`, `StepModel`, `Part`, `Shape`, `Occurrence` and `OccurrenceColour` are now `#[non_exhaustive]`. Build the option records with `Default` + `with_*`.
- API hygiene: the internal layers `geom` (curve / surface / B-rep meshers, vector helpers), `schema` (EXPRESS entity table), `units` and `style` are now `#[doc(hidden)]`. They stay `pub` for tests and fuzzing. Their caller-facing types (`Tolerance`, `GeometryLimits`, `ApSchema`, `Rgba`) are still re-exported at the crate root.

### Added

- `ReadOptions::with_parse_limits` / `with_geometry_limits` / `with_tolerance` / `with_keep_invisible`, `Tolerance::with_relative` / `with_absolute` / `with_max_angle`, `GeometryLimits::with_max_triangles` / `with_max_curve_samples`.

### Changed

- edition 2024, MSRV 1.95

## [0.0.1](https://github.com/OxideAV/oxideav-step/compare/v0.0.0...v0.0.1) - 2026-10-04

### Other

- normalise CRLF before splicing the assembly fixture (Windows checkout)
- release v0.0.0 ([#1](https://github.com/OxideAV/oxideav-step/pull/1))
- context-dependent over-riding colours per assembly occurrence
- representation-only files skip mapped / component representations as roots
- clippy (type alias, entry API)
- Scene3D → AP242 tessellated STEP
- keep the test module last (clippy items_after_test_module)
- STEP-worded geometry error descriptions
- degenerate toroidal surfaces; seamed sphere / spindle-torus fixtures; clearer no-geometry error
- per-face vertex split with area-weighted normals (hard CAD edges)
- a colour on a solid's shell (or a surface model's shells) applies to the item
- fuzz target + workflow; fixtures for revolution, extrusion, sphere, trimmed arcs, offset, NURBS circles, voids, faceted, nested assembly
- cone density from the face extent; planar outer loop by area; NIST models watertight
- STEP AP203/AP214/AP242 reader: schema typing, units, product structure, B-rep + tessellated geometry, styles, Scene3D

## [0.0.0](https://github.com/OxideAV/oxideav-step/releases/tag/v0.0.0) - 2026-10-04

### Other

- Crate scaffold: Cargo.toml, README, CHANGELOG, CI + release-plz shims, LICENSE holder
- Initial commit

### Added

- Crate scaffold.
- STEP reader over `oxideav-ifc`'s ISO 10303-21 parser: `FILE_SCHEMA`
  detection (AP203 / AP203e2 / AP214 / AP242), EXPRESS typing of the
  consumed AP entity slice (attributes by name under internal and
  external mapping; cross-checked against the staged AP242 / AP214 /
  AP203 long-form schemas), SI / conversion-based length and angle
  units per representation context.
- Product structure → `StepModel`: products, shape-representation
  groups, assembly occurrences through `NEXT_ASSEMBLY_USAGE_OCCURRENCE`
  + `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION` (component side decided
  from the data) and `MAPPED_ITEM`, mixed-unit harmonisation.
- B-rep tessellation through the shared `oxideav_ifc::kernel`: solids,
  shells, faces (planar, cylindrical, conical, spherical, toroidal,
  B-spline, extrusion, revolution, offset), curves (lines, conics,
  B-splines, polylines, trimmed / composite / surface / p-curves),
  edges sampled once for watertight solids, chordal tolerance density.
- AP242 tessellated geometry (triangulated / complex triangulated
  faces and surface sets, tessellated solids / shells).
- Presentation: surface colours (RGB / pre-defined), transparency,
  per-face colours, invisibility, layers.
- `registry` feature: `StepDecoder` (`Mesh3DDecoder`),
  `scene_from_model`, `make_decoder`, `register_mesh3d` (`.step` /
  `.stp` / `.p21`): instanced part meshes, per-colour primitives,
  occurrence nodes, units, Z-up.
- `fuzz/` cargo-fuzz target `read_step` (whole reader on hostile bytes,
  fixtures as seeds) and the daily Fuzz workflow.
- Fixtures: surface of revolution of a B-spline profile, sphere from
  hemispheres, elliptic linear extrusion, degree-unit trimmed arcs, NURBS
  circle edges on an offset surface, `BREP_WITH_VOIDS`, faceted brep +
  open shell, nested assembly (parent-first relationship, cartesian-
  operator mapped item) — all watertight with exact volumes.
- `StepEncoder` / `encode_scene`: AP242 tessellated writer (registered
  under `"step"` for `.step` / `.stp` / `.p21`), round-trip tested.
- Shell-level colours, per-face vertex split + normals in the scene,
  `DEGENERATE_TOROIDAL_SURFACE`, STEP-worded warnings.
- Context-dependent over-riding colours (`StepModel::occurrence_colours`,
  `Occurrence::placed_by`): applied per occurrence in the scene through
  mesh variants.
