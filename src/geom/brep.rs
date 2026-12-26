//! Boundary-representation tessellation (ISO 10303-42 topology).
//!
//! Solids (`manifold_solid_brep`, `brep_with_voids`, `faceted_brep`),
//! surface models (`shell_based_surface_model`,
//! `face_based_surface_model`), shells (closed / open / oriented /
//! connected face sets) and faces (`advanced_face`, `face_surface`,
//! `oriented_face`, poly-loop `face`) are meshed into one shared
//! [`FaceMesher`]:
//!
//! * every `vertex_point` is one mesh vertex;
//! * every `edge_curve` is sampled **once** (between its vertices, in
//!   its own direction, at the context tolerance) and the run is reused
//!   — reversed per `oriented_edge.orientation` — by both faces that
//!   share it, so solids come out watertight;
//! * a face's loops (`face_bound.orientation` applied) are triangulated
//!   directly on a plane, or inverted into the face surface's `(u, v)`
//!   domain and trimmed there (the kernel's trimmed-face tessellator);
//!   `same_sense` relates the face normal to the surface normal, and a
//!   face reached through a reversed `oriented_face` / `oriented_*_shell`
//!   has its triangles flipped afterwards;
//! * a closed solid shell is re-oriented outward by its signed volume,
//!   voids inward.
//!
//! A face that cannot be meshed is skipped with a warning; the rest of
//! the shell is kept. A curved face whose refinement was stopped by a
//! triangle limit is kept, coarser than the tolerance, with a warning.

use std::collections::HashMap;

use oxideav_ifc::kernel::{FaceLimits, FaceMesher};
use oxideav_ifc::{GeometryError, TriMesh};

use super::curve::{Curve, trimmed};
use super::{GResult, Geo, cross, dist, dot, sub, surface};

/// Nesting bound for oriented-edge / subedge / oriented-face chains.
const MAX_TOPO_DEPTH: usize = 16;

// Metering of face triangulation. The boundary figures were measured on
// the kernel of `oxideav-ifc` 0.0.7, the refinement figures on 0.0.8
// (release build, one core); one unit of work is 17–32 ns in the metered
// paths that surround it (a shell that lists one face two million
// times). `n` is the number of boundary points of a face, holes
// included; every boundary figure was taken at 3 000, 20 000, 100 000
// and 400 000 points and none grows faster than `n`.
//
// * Plane faces: 0.5–1.3 µs per point when they mesh (comb, star,
//   spiral, a star hole in a circle, a grid of 100 000 holes; a convex
//   ring 0.02 µs), 0.4–1.3 µs when the kernel refuses them (random
//   points, a duplicated ring, a hole repeating, crossing or outside
//   the outer loop).
// * Curved faces (cylinder, sphere, torus) whose loops are refused:
//   0.05–3.0 µs per point (random points: 1.2–2.1 µs on a cylinder,
//   2.4–3.0 µs on a torus).
// * Curved faces that mesh: the boundary alone costs 0.2–0.4 µs per
//   point. Past that the time follows the triangles the surface
//   refinement produces, not the boundary: 0.2–0.9 µs a triangle (the
//   kernel's figure for circles, stars and combs of 1 000 to 100 000
//   points; whole reads here, T-junction repair included: 0.29 µs on a
//   spindle torus, 0.33 µs on a sphere, 0.82 µs on a torus patch).
//
// Both parts are charged. The boundary is charged up front, per point;
// a face the remaining budget cannot cover is skipped with a warning.
// The refinement of a curved face is charged afterwards, by the
// triangles `FaceMesher::last_face` reports, and bounded beforehand:
// the face's triangle limit (`FaceLimits`) is the smallest of the
// kernel's own 200 000, the room left under
// `GeometryLimits::max_triangles`, and the triangles the remaining
// budget pays for. A face cut short by the last of these has, as a
// rule, made more triangles than were paid for (the kernel finishes the
// round of subdivision it began: under eight times the larger of the
// limit and the boundary point count), so its charge fails, the face is
// dropped and the read ends with the work-budget error. One face can
// thus overspend what was left by that factor at most, once a read.
//
// A triangle count has no relation to the size of the file — one
// spindle torus written in 2 kB legitimately meshes to 72 000 triangles
// — and the allowance of the smallest file is a million units. The
// charge is therefore set below the measured cost: 4 units a triangle
// (0.07–0.13 µs at the cost of a unit, against 0.2–0.9 µs measured),
// which leaves a small file 250 000 triangles of refinement. Shares of
// the default allowance used by whole reads: spindle torus 30.5 %,
// sphere bounded by a seam 22.6 %, NIST FTC-11 (7.6 kB, 23 000
// triangles) 15.3 %, the other NIST models 0.1–13.2 %. A file that uses
// one sphere face 2 000 times (as a face of one shell, through 2 000
// shells or items, or as faces of their own on one loop) is refused in
// 0.06–0.11 s; before, 2 000 uses made 28 million triangles in 24 s.
//
// The count also follows the density the caller asked for, which is no
// doing of the file: a mesh finer than the default tolerance is charged
// proportionally less a triangle (down to a sixteenth), see
// `BrepMesher::new`.
//
// A face cut short by one of the other two limits (`within_steps()`
// false with its triangles paid for) is KEPT, with a warning: the mesh
// covers the face and is closed along its boundary, so the shell stays
// watertight, where dropping the face would open it; only its distance
// from the surface is not within the tolerance. No fixture meets this
// (the kernel's steps bottom out below 200 000 triangles for a face at
// any tolerance tried: a sphere at a relative tolerance of 1e-5 gives
// 129 000).
//
// Uses of one face are not meshed once and copied: a face listed twice
// in a shell is not a model anybody writes, each representation item
// has a vertex pool of its own, and the copies would still have to be
// charged as output.

/// Work charged per boundary point of a plane face that is triangulated
/// (1.1–2.0 µs at the measured cost of a unit).
const PLANE_UNITS_PER_POINT: usize = 64;

/// Work charged per boundary point of a curved face that is triangulated
/// (2.2–4.1 µs at the measured cost of a unit; refusing a loop costs up
/// to 3.0 µs per point).
const CURVED_UNITS_PER_POINT: usize = 128;

/// Work charged per triangle a curved face is refined into, at the
/// default tessellation density (0.07–0.13 µs at the measured cost of
/// a unit against 0.2–0.9 µs measured a triangle; see above for why it
/// is not more).
const CURVED_UNITS_PER_TRIANGLE: f64 = 4.0;

/// Smallest share of [`CURVED_UNITS_PER_TRIANGLE`] a caller asking for
/// a finer mesh than the default is charged.
const MIN_DENSITY_SHARE: f64 = 1.0 / 16.0;

/// Vertices a mesher may hold beyond three per budgeted triangle.
const MAX_SPARE_VERTICES: usize = 4096;

/// Most warnings one list keeps; one closing note follows the last.
pub const MAX_WARNINGS: usize = 1000;

/// Append a warning to a capped list.
pub fn push_warning(list: &mut Vec<String>, msg: impl FnOnce() -> String) {
    match list.len().cmp(&MAX_WARNINGS) {
        core::cmp::Ordering::Less => list.push(msg()),
        core::cmp::Ordering::Equal => list.push("further warnings suppressed".into()),
        core::cmp::Ordering::Greater => {}
    }
}

/// The meshed result of one or more B-rep items.
#[derive(Debug, Clone, Default)]
pub struct BrepMesh {
    /// The triangle mesh (model units).
    pub mesh: TriMesh,
    /// The `face` instance id each triangle belongs to.
    pub face_of_triangle: Vec<u64>,
}

/// Meshes topological items into one shared vertex pool.
#[derive(Debug)]
pub struct BrepMesher<'g, 'a> {
    geo: &'g mut Geo<'a>,
    m: FaceMesher,
    vertex: HashMap<u64, u32>,
    point: HashMap<u64, u32>,
    runs: HashMap<u64, Vec<u32>>,
    faces: Vec<u64>,
    /// Work charged per 1 024 triangles of curved-face refinement.
    units_per_1024_triangles: u64,
    /// Non-fatal problems (skipped faces / loops).
    pub warnings: Vec<String>,
}

impl<'g, 'a> BrepMesher<'g, 'a> {
    /// A mesher over `geo`.
    pub fn new(geo: &'g mut Geo<'a>) -> Self {
        // The triangle count of a curved face follows the density the
        // caller asked for (inversely the chordal tolerance, inversely
        // the square of the turning angle), which is no doing of the
        // file: a mesh finer than the default is charged less a
        // triangle, in that proportion.
        let defaults = super::Tolerance::default();
        let by_tolerance = if geo.size > 0.0 {
            geo.tol / (geo.size * defaults.relative)
        } else {
            1.0
        };
        let by_angle = (geo.max_angle / defaults.max_angle).powi(2);
        let share = by_tolerance.min(by_angle);
        let share = if share.is_finite() {
            share.clamp(MIN_DENSITY_SHARE, 1.0)
        } else {
            1.0
        };
        let units_per_1024_triangles = (CURVED_UNITS_PER_TRIANGLE * 1024.0 * share).ceil() as u64;
        Self {
            units_per_1024_triangles,
            geo,
            m: FaceMesher::new(),
            vertex: HashMap::new(),
            point: HashMap::new(),
            runs: HashMap::new(),
            faces: Vec::new(),
            warnings: Vec::new(),
        }
    }

    /// Triangles produced so far.
    pub fn triangle_count(&self) -> usize {
        self.m.triangle_count()
    }

    /// Finish into a mesh with per-triangle face ids.
    pub fn finish(self) -> BrepMesh {
        let (mesh, tags) = self.m.finish_tagged();
        let face_of_triangle = tags
            .into_iter()
            .map(|t| self.faces.get(t as usize).copied().unwrap_or(0))
            .collect();
        BrepMesh {
            mesh,
            face_of_triangle,
        }
    }

    fn budget(&self) -> GResult<()> {
        let max = self.geo.limits.max_triangles;
        // A mesh of `max` triangles uses at most three vertices each;
        // more than that are sampled boundary points no triangle can use.
        if self.m.triangle_count() > max
            || self.m.positions().len() > max.saturating_mul(3).saturating_add(MAX_SPARE_VERTICES)
        {
            return Err(GeometryError::Unsupported(
                "tessellation triangle budget exhausted".into(),
            ));
        }
        self.geo.charge(1)
    }

    /// Record a non-fatal problem (the list is capped: a hostile file
    /// can make every face of a huge shell fail).
    fn warn(&mut self, msg: impl FnOnce() -> String) {
        push_warning(&mut self.warnings, msg);
    }

    /// Mesh one topological representation item (solid, surface model,
    /// shell or face).
    pub fn item(&mut self, id: u64) -> GResult<()> {
        let e = self.geo.entity(id)?;
        if e.is_a("MANIFOLD_SOLID_BREP") {
            let start = self.m.triangle_count();
            let outer = e.reference("outer").ok_or(GeometryError::BadCoordinates)?;
            self.shell(outer, false, 0)?;
            self.orient_closed(start, true);
            if e.is_a("BREP_WITH_VOIDS")
                && let Some(voids) = e.list("voids")
            {
                self.geo.charge(voids.len())?;
                for v in voids {
                    let Some(vid) = v.as_reference() else {
                        continue;
                    };
                    let s = self.m.triangle_count();
                    self.shell(vid, false, 0)?;
                    self.orient_closed(s, false);
                }
            }
            return Ok(());
        }
        if e.is_a("SHELL_BASED_SURFACE_MODEL") {
            let shells = e.list("sbsm_boundary").unwrap_or(&[]);
            self.geo.charge(shells.len())?;
            for s in shells {
                if let Some(sid) = s.as_reference() {
                    self.shell(sid, false, 0)?;
                }
            }
            return Ok(());
        }
        if e.is_a("FACE_BASED_SURFACE_MODEL") {
            let sets = e.list("fbsm_faces").unwrap_or(&[]);
            self.geo.charge(sets.len())?;
            for s in sets {
                if let Some(sid) = s.as_reference() {
                    self.shell(sid, false, 0)?;
                }
            }
            return Ok(());
        }
        if e.is_a("CONNECTED_FACE_SET") {
            let start = self.m.triangle_count();
            self.shell(id, false, 0)?;
            if e.is_a("CLOSED_SHELL") {
                self.orient_closed(start, true);
            }
            return Ok(());
        }
        if e.is_a("FACE") {
            return self.face(id, false, 0);
        }
        Err(GeometryError::Unsupported(e.inst.keyword.clone()))
    }

    /// Re-orient the triangles from `start` on so their signed volume
    /// is positive (`outward`) or negative (a void).
    fn orient_closed(&mut self, start: usize, outward: bool) {
        let v = self.m.signed_volume_from(start);
        if (v < 0.0 && outward) || (v > 0.0 && !outward) {
            self.m.reverse_from(start);
        }
    }

    /// Mesh a shell (connected face set, possibly oriented).
    fn shell(&mut self, id: u64, flip: bool, depth: usize) -> GResult<()> {
        if depth > MAX_TOPO_DEPTH {
            return Err(GeometryError::BadCoordinates);
        }
        let e = self.geo.entity(id)?;
        if e.is_a("ORIENTED_CLOSED_SHELL") || e.is_a("ORIENTED_OPEN_SHELL") {
            let el = e
                .reference("closed_shell_element")
                .or_else(|| e.reference("open_shell_element"))
                .ok_or(GeometryError::BadCoordinates)?;
            let same = e.logical("orientation").unwrap_or(true);
            return self.shell(el, flip ^ !same, depth + 1);
        }
        if !e.is_a("CONNECTED_FACE_SET") {
            return Err(GeometryError::Unsupported(e.inst.keyword.clone()));
        }
        let faces = e.list("cfs_faces").ok_or(GeometryError::BadCoordinates)?;
        for f in faces {
            // Also stops the shell once the work budget is spent (every
            // remaining face would fail and only add a warning).
            self.budget()?;
            let Some(fid) = f.as_reference() else {
                continue;
            };
            if let Err(err) = self.face(fid, flip, 0) {
                self.warn(|| format!("face #{fid} skipped: {}", super::describe(&err)));
            }
        }
        Ok(())
    }

    /// Mesh one face.
    fn face(&mut self, id: u64, flip: bool, depth: usize) -> GResult<()> {
        if depth > MAX_TOPO_DEPTH {
            return Err(GeometryError::BadCoordinates);
        }
        let e = self.geo.entity(id)?;
        if e.is_a("ORIENTED_FACE") {
            let el = e
                .reference("face_element")
                .ok_or(GeometryError::BadCoordinates)?;
            let same = e.logical("orientation").unwrap_or(true);
            return self.face(el, flip ^ !same, depth + 1);
        }
        if !e.is_a("FACE") {
            return Err(GeometryError::Unsupported(e.inst.keyword.clone()));
        }
        let surface_id = if e.is_a("FACE_SURFACE") {
            Some(
                e.reference("face_geometry")
                    .ok_or(GeometryError::BadCoordinates)?,
            )
        } else {
            None
        };
        let same_sense = e.logical("same_sense").unwrap_or(true);
        let bounds = e.list("bounds").ok_or(GeometryError::BadCoordinates)?;
        let mut loops: Vec<(Vec<u32>, bool)> = Vec::new();
        for b in bounds {
            self.budget()?;
            let Some(bid) = b.as_reference() else {
                continue;
            };
            let be = self.geo.entity(bid)?;
            let lid = be.reference("bound").ok_or(GeometryError::BadCoordinates)?;
            let ori = be.logical("orientation").unwrap_or(true);
            let outer = be.is_a("FACE_OUTER_BOUND");
            match self.loop_ids(lid) {
                Ok(Some(mut ids)) => {
                    if !ori {
                        ids.reverse();
                    }
                    loops.push((ids, outer));
                }
                Ok(None) => {}
                Err(err) => {
                    self.warn(|| {
                        format!("face #{id}: loop #{lid} skipped: {}", super::describe(&err))
                    });
                }
            }
        }
        if loops.is_empty() {
            return Ok(());
        }
        let planar = match surface_id {
            None => true,
            Some(sid) => surface::is_plane(self.geo, sid),
        };
        let normal = surface_id.and_then(|sid| surface::plane_normal(self.geo, sid));
        // Outer loop first. On a plane it is the loop enclosing the
        // largest area (writers do mislabel a hole as the
        // FACE_OUTER_BOUND); on a curved surface the declared outer
        // bound, else the first.
        let outer_idx = if planar {
            let mut best = (0usize, -1.0f64);
            for (i, (l, _)) in loops.iter().enumerate() {
                let a = loop_area(&self.m, l, normal);
                if a > best.1 {
                    best = (i, a);
                }
            }
            best.0
        } else {
            loops.iter().position(|(_, o)| *o).unwrap_or(0)
        };
        let outer = loops.remove(outer_idx).0;
        let holes: Vec<Vec<u32>> = loops.into_iter().map(|(l, _)| l).collect();
        // Meter the triangulation (figures at the top of this file):
        // meshing or refusing a face costs time linear in its boundary
        // points, charged up front. A face the remaining budget cannot
        // cover is skipped (the caller reports it) instead of stalling
        // the read; the rest of the shell is still meshed.
        let points = holes
            .iter()
            .fold(outer.len(), |n, h| n.saturating_add(h.len()));
        let per_point = if planar {
            PLANE_UNITS_PER_POINT
        } else {
            CURVED_UNITS_PER_POINT
        };
        if !self.geo.afford(points.saturating_mul(per_point)) {
            return Err(GeometryError::Unsupported(
                "boundary loop too large to triangulate within the work budget".into(),
            ));
        }

        let tag = self.faces.len() as u32;
        self.faces.push(id);
        self.m.set_tag(tag);
        let start = self.m.triangle_count();
        // Refinement of a curved face is paid for after the fact, by the
        // triangles it made; until then it may make no more than what is
        // left of the work budget and of the triangle limit.
        let room = self.geo.limits.max_triangles.saturating_sub(start);
        let affordable = self.geo.remaining().saturating_mul(1024) / self.units_per_1024_triangles;
        let face_limit = FaceLimits::new()
            .max_triangles()
            .min(room)
            .min(usize::try_from(affordable).unwrap_or(usize::MAX))
            .max(1);
        self.m
            .set_face_limits(FaceLimits::new().with_max_triangles(face_limit));
        let result = if planar {
            self.m.add_planar_face(&outer, &holes).map(|()| {
                // Orient against the plane normal (× same_sense); a
                // surface-less (poly-loop) face keeps its loop winding.
                if let Some(n) = normal {
                    let want = if same_sense { n } else { super::scale(n, -1.0) };
                    let got = normal_sum(&self.m, start);
                    if dot(got, want) < 0.0 {
                        self.m.reverse_from(start);
                    }
                }
            })
        } else {
            let sid = surface_id.unwrap_or(0);
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for &v in outer.iter().chain(holes.iter().flatten()) {
                if let Some(p) = self.m.position(v) {
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
            }
            let extent = if lo[0] <= hi[0] { dist(lo, hi) } else { 0.0 };
            match self.geo.surface(sid, extent) {
                Ok(s) => {
                    let mut all = Vec::with_capacity(holes.len() + 1);
                    all.push(outer);
                    all.extend(holes);
                    let r = self.m.add_surface_face(&s, sid, &all, same_sense);
                    let report = self.m.last_face();
                    let made = report.triangles() as u64;
                    let units = made
                        .saturating_mul(self.units_per_1024_triangles)
                        .div_ceil(1024);
                    // A failed charge ends the read: the face took all
                    // that was left of the budget and was cut short.
                    let paid = self
                        .geo
                        .charge(usize::try_from(units).unwrap_or(usize::MAX));
                    if paid.is_err() {
                        paid
                    } else if r.is_ok() && !report.within_steps() {
                        // Kept: the mesh is closed along the face's
                        // boundary, so the shell stays watertight.
                        self.warn(|| {
                            format!(
                                "face #{id}: refinement stopped at {made} triangles, \
                                 the face is coarser than the tolerance"
                            )
                        });
                        r
                    } else {
                        r
                    }
                }
                Err(err) => Err(err),
            }
        };
        match result {
            Ok(()) => {
                if flip {
                    self.m.reverse_from(start);
                }
                Ok(())
            }
            Err(err) => {
                self.m.truncate(start);
                Err(err)
            }
        }
    }

    /// The vertex ids of a loop (`None` for a vertex loop, which bounds
    /// no area).
    fn loop_ids(&mut self, id: u64) -> GResult<Option<Vec<u32>>> {
        let e = self.geo.entity(id)?;
        if e.is_a("VERTEX_LOOP") {
            return Ok(None);
        }
        let mut out: Vec<u32> = Vec::new();
        if e.is_a("POLY_LOOP") {
            let polygon = e.list("polygon").ok_or(GeometryError::BadCoordinates)?;
            self.geo.charge(polygon.len())?;
            for p in polygon {
                let pid = p.as_reference().ok_or(GeometryError::BadCoordinates)?;
                let v = match self.point.get(&pid) {
                    Some(&v) => v,
                    None => {
                        let pt = self.geo.point(pid)?;
                        let v = self.m.add_vertex(pt);
                        self.point.insert(pid, v);
                        v
                    }
                };
                out.push(v);
            }
        } else if e.is_a("EDGE_LOOP") {
            for ed in e.list("edge_list").ok_or(GeometryError::BadCoordinates)? {
                let eid = ed.as_reference().ok_or(GeometryError::BadCoordinates)?;
                let mut run = self.edge_run(eid, 0)?;
                self.geo.charge(1 + run.len())?;
                // Chain head-to-tail; tolerate an edge listed backwards.
                if let Some(&last) = out.last()
                    && run.first() != Some(&last)
                    && run.last() == Some(&last)
                {
                    run.reverse();
                }
                let skip = usize::from(out.last().is_some() && run.first() == out.last());
                out.extend(run.into_iter().skip(skip));
                // Memory bound on one loop, not a triangulation bound:
                // at the default 400 000 points the boundary of a plane
                // or curved face was measured to triangulate, or to be
                // refused, in 0.1–1.2 s.
                if out.len() > self.geo.limits.max_curve_samples.saturating_mul(4) {
                    return Err(GeometryError::BadProfile);
                }
            }
        } else {
            return Err(GeometryError::Unsupported(e.inst.keyword.clone()));
        }
        out.dedup();
        while out.len() > 1 && out.first() == out.last() {
            out.pop();
        }
        if out.len() < 3 {
            return Err(GeometryError::IndexOutOfRange);
        }
        Ok(Some(out))
    }

    fn vertex(&mut self, id: u64) -> GResult<u32> {
        if let Some(&v) = self.vertex.get(&id) {
            return Ok(v);
        }
        let e = self.geo.entity(id)?;
        if !e.is_a("VERTEX_POINT") {
            return Err(GeometryError::Unsupported(e.inst.keyword.clone()));
        }
        let p = self.geo.point_ref(e.attr("vertex_geometry"))?;
        let v = self.m.add_vertex(p);
        self.vertex.insert(id, v);
        Ok(v)
    }

    /// The sampled vertex run of an edge in its own direction (start
    /// vertex first, end vertex last), cached per edge.
    fn edge_run(&mut self, id: u64, depth: usize) -> GResult<Vec<u32>> {
        if let Some(r) = self.runs.get(&id) {
            return Ok(r.clone());
        }
        if depth > MAX_TOPO_DEPTH {
            return Err(GeometryError::BadCoordinates);
        }
        let e = self.geo.entity(id)?;
        if e.is_a("ORIENTED_EDGE") {
            let el = e
                .reference("edge_element")
                .ok_or(GeometryError::BadCoordinates)?;
            let mut run = self.edge_run(el, depth + 1)?;
            if e.logical("orientation") == Some(false) {
                run.reverse();
            }
            return Ok(run);
        }
        if !e.is_a("EDGE") {
            return Err(GeometryError::Unsupported(e.inst.keyword.clone()));
        }
        let vs = self.vertex(
            e.reference("edge_start")
                .ok_or(GeometryError::BadCoordinates)?,
        )?;
        let ve = self.vertex(
            e.reference("edge_end")
                .ok_or(GeometryError::BadCoordinates)?,
        )?;
        let mut run = vec![vs];
        if e.is_a("EDGE_CURVE") {
            let gid = e
                .reference("edge_geometry")
                .ok_or(GeometryError::BadCoordinates)?;
            let same = e.logical("same_sense").unwrap_or(true);
            let (curve, sense) = self.edge_curve(gid, same, 0)?;
            let ps = self.m.position(vs).unwrap_or_default();
            let pe = self.m.position(ve).unwrap_or_default();
            let closed = vs == ve || dist(ps, pe) <= self.geo.tol * 1e-3;
            for p in edge_interior(self.geo, &curve, ps, pe, sense, closed) {
                run.push(self.m.add_vertex(p));
            }
        } else if e.is_a("SUBEDGE") {
            let parent = e
                .reference("parent_edge")
                .ok_or(GeometryError::BadCoordinates)?;
            let prun = self.edge_run(parent, depth + 1)?;
            self.geo.charge(prun.len())?;
            let pos: Vec<[f64; 3]> = prun
                .iter()
                .map(|&v| self.m.position(v).unwrap_or_default())
                .collect();
            let near = |p: [f64; 3]| {
                pos.iter()
                    .enumerate()
                    .min_by(|a, b| {
                        dist(*a.1, p)
                            .partial_cmp(&dist(*b.1, p))
                            .unwrap_or(core::cmp::Ordering::Equal)
                    })
                    .map_or(0, |(i, _)| i)
            };
            let a = near(self.m.position(vs).unwrap_or_default());
            let b = near(self.m.position(ve).unwrap_or_default());
            if a < b {
                run.extend(prun[a + 1..b].iter().copied());
            } else if b < a {
                run.extend(prun[b + 1..a].iter().rev().copied());
            }
        }
        run.push(ve);
        self.runs.insert(id, run.clone());
        Ok(run)
    }

    /// The curve an edge runs along and whether the edge follows the
    /// curve's parameter direction.
    fn edge_curve(&mut self, gid: u64, same: bool, depth: usize) -> GResult<(Curve, bool)> {
        if depth > MAX_TOPO_DEPTH {
            return Err(GeometryError::BadCoordinates);
        }
        let g = self.geo.entity(gid)?;
        if g.is_a("TRIMMED_CURVE") {
            let (basis, _, _) = trimmed(self.geo, g, 0)?;
            let agree = g
                .attr("sense_agreement")
                .and_then(crate::schema::logical)
                .unwrap_or(true);
            return Ok((basis, same == agree));
        }
        if g.is_a("SURFACE_CURVE")
            && let Some(c3) = g.reference("curve_3d")
        {
            let c3e = self.geo.entity(c3)?;
            if !c3e.is_a("PCURVE")
                && let Ok(r) = self.edge_curve(c3, same, depth + 1)
            {
                return Ok(r);
            }
        }
        let c = self.geo.curve(gid)?;
        Ok(((*c).clone(), same))
    }
}

/// Interior sample points of an edge from `ps` to `pe` along `curve`
/// (`sense`: in the curve's parameter direction).
fn edge_interior(
    geo: &Geo<'_>,
    curve: &Curve,
    ps: [f64; 3],
    pe: [f64; 3],
    sense: bool,
    closed: bool,
) -> Vec<[f64; 3]> {
    if matches!(curve, Curve::Line { .. }) {
        return Vec::new();
    }
    let ts = curve.param_of(ps);
    let mut te = curve.param_of(pe);
    if let Some(p) = curve.period() {
        let eps = 1e-9 * p;
        if sense {
            te = ts + (te - ts).rem_euclid(p);
            if te - ts <= eps || (closed && te - ts >= p - eps) {
                te = if closed { ts + p } else { ts };
            }
        } else {
            te = ts - (ts - te).rem_euclid(p);
            if ts - te <= eps || (closed && ts - te >= p - eps) {
                te = if closed { ts - p } else { ts };
            }
        }
    } else if closed {
        // A closed edge on an open curve: the whole domain.
        if let Some((a, b)) = curve.domain() {
            if sense {
                return interior_points(geo, curve, a, b);
            }
            return interior_points(geo, curve, b, a);
        }
    }
    interior_points(geo, curve, ts, te)
}

fn interior_points(geo: &Geo<'_>, curve: &Curve, t0: f64, t1: f64) -> Vec<[f64; 3]> {
    let ts = curve.sample(t0, t1, geo.tol, geo.max_angle, geo.limits.max_curve_samples);
    // Past the budget the samples are dropped: the edge degrades to a
    // chord and the next metered step ends the item.
    if ts.len() <= 2 || geo.charge(ts.len()).is_err() {
        return Vec::new();
    }
    ts[1..ts.len() - 1].iter().map(|&t| curve.eval(t)).collect()
}

/// Sum of the (area-weighted) normals of the triangles from `start` on.
fn normal_sum(m: &FaceMesher, start: usize) -> [f64; 3] {
    let pos = m.positions();
    let mut n = [0.0; 3];
    for t in m.triangles().iter().skip(start) {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        let c = cross(sub(b, a), sub(c, a));
        n = super::add(n, c);
    }
    n
}

/// Projected area of a loop (onto `normal` when given, else its Newell
/// normal's magnitude).
fn loop_area(m: &FaceMesher, ids: &[u32], normal: Option<[f64; 3]>) -> f64 {
    let pos = m.positions();
    let mut n = [0.0; 3];
    for i in 0..ids.len() {
        let a = pos.get(ids[i] as usize).copied().unwrap_or_default();
        let b = pos
            .get(ids[(i + 1) % ids.len()] as usize)
            .copied()
            .unwrap_or_default();
        n = super::add(n, cross(a, b));
    }
    match normal {
        Some(d) => dot(n, d).abs() * 0.5,
        None => dot(n, n).sqrt() * 0.5,
    }
}

/// True when a representation item is a topological / B-rep item this
/// module meshes.
pub fn is_brep_item(geo: &Geo<'_>, id: u64) -> bool {
    geo.entity(id).is_ok_and(|e| {
        e.is_a("MANIFOLD_SOLID_BREP")
            || e.is_a("SHELL_BASED_SURFACE_MODEL")
            || e.is_a("FACE_BASED_SURFACE_MODEL")
            || e.is_a("CONNECTED_FACE_SET")
            || e.is_a("FACE")
    })
}
