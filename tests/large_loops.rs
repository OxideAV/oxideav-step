//! Faces bounded by very large loops: legitimate ones are meshed, and
//! hostile ones still cost time in proportion to the file.

use oxideav_step::{Error, StepModel, read_step};

const HEAD: &str = "ISO-10303-21;HEADER;FILE_DESCRIPTION((''),'2;1');\
    FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;\n\
    #1=CARTESIAN_POINT('',(0.,0.,0.));#2=DIRECTION('',(0.,0.,1.));#3=DIRECTION('',(1.,0.,0.));\
    #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);#5=PLANE('',#4);#6=CYLINDRICAL_SURFACE('',#4,100.);\n\
    #7=CARTESIAN_POINT('',(0.,0.,-50.));#8=CARTESIAN_POINT('',(1.,0.,-50.));\
    #9=CARTESIAN_POINT('',(0.,1.,-50.));#10=POLY_LOOP('',(#7,#8,#9));\
    #11=FACE_OUTER_BOUND('',#10,.T.);#12=FACE('',(#11));\n";
const TAIL: &str = "ENDSEC;END-ISO-10303-21;\n";

/// Instance ids of the fixed head: the plane, the cylinder (radius 100
/// about +Z) and a unit-leg triangle face.
const PLANE: u32 = 5;
const CYLINDER: u32 = 6;
const TRIANGLE_FACE: u32 = 12;
const RADIUS: f64 = 100.0;

/// Append the points of `ring` and a `POLY_LOOP` over them; the loop id.
fn poly_loop(body: &mut String, next: &mut u32, ring: &[[f64; 3]]) -> u32 {
    let mut ids = Vec::with_capacity(ring.len());
    for p in ring {
        *body += &format!(
            "#{}=CARTESIAN_POINT('',({:?},{:?},{:?}));\n",
            *next, p[0], p[1], p[2]
        );
        ids.push(format!("#{}", *next));
        *next += 1;
    }
    *body += &format!("#{}=POLY_LOOP('',({}));\n", *next, ids.join(","));
    *next += 1;
    *next - 1
}

/// A file with one shell of `faces` (`(surface, loop ids)`, the first
/// loop being the outer bound) followed by the head's triangle face.
fn shell_file(mut body: String, mut next: u32, faces: &[(u32, Vec<u32>)]) -> Vec<u8> {
    let mut face_ids = Vec::new();
    for (surface, loops) in faces {
        let mut bounds = Vec::new();
        for (i, l) in loops.iter().enumerate() {
            let kind = if i == 0 {
                "FACE_OUTER_BOUND"
            } else {
                "FACE_BOUND"
            };
            body += &format!("#{next}={kind}('',#{l},.T.);\n");
            bounds.push(format!("#{next}"));
            next += 1;
        }
        body += &format!(
            "#{next}=ADVANCED_FACE('',({}),#{surface},.T.);\n",
            bounds.join(",")
        );
        face_ids.push(format!("#{next}"));
        next += 1;
    }
    face_ids.push(format!("#{TRIANGLE_FACE}"));
    body += &format!(
        "#{next}=OPEN_SHELL('',({}));#{}=SHELL_BASED_SURFACE_MODEL('',(#{next}));\
         #{}=SHAPE_REPRESENTATION('',(#{}),$);\n",
        face_ids.join(","),
        next + 1,
        next + 2,
        next + 1
    );
    format!("{HEAD}{body}{TAIL}").into_bytes()
}

/// A comb in the `(a, b)` plane: `n - 2` teeth points along `a` in
/// `[0, width]` alternating between `b = 5` and `b = 10`, closed along
/// `b = 1`.
fn comb(n: usize, width: f64) -> Vec<[f64; 2]> {
    let m = n - 2;
    let mut ring: Vec<[f64; 2]> = (0..m)
        .map(|i| {
            [
                width * i as f64 / (m - 1) as f64,
                if i % 2 == 0 { 5.0 } else { 10.0 },
            ]
        })
        .collect();
    ring.push([width, 1.0]);
    ring.push([0.0, 1.0]);
    ring
}

/// A star of `n` points alternating between radii `r` and `0.4 r`.
fn star(n: usize, r: f64) -> Vec<[f64; 2]> {
    (0..n)
        .map(|i| {
            let a = core::f64::consts::TAU * i as f64 / n as f64;
            let r = if i % 2 == 0 { r } else { r * 0.4 };
            [r * a.cos(), r * a.sin()]
        })
        .collect()
}

fn ring_area(ring: &[[f64; 2]]) -> f64 {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
        a += p[0] * q[1] - q[0] * p[1];
    }
    a.abs() * 0.5
}

fn on_plane(ring: &[[f64; 2]]) -> Vec<[f64; 3]> {
    ring.iter().map(|p| [p[0], p[1], 0.0]).collect()
}

/// `(a, b)` as arc length and height on the cylinder.
fn on_cylinder(ring: &[[f64; 2]]) -> Vec<[f64; 3]> {
    ring.iter()
        .map(|p| {
            let u = p[0] / RADIUS;
            [RADIUS * u.cos(), RADIUS * u.sin(), p[1]]
        })
        .collect()
}

/// Triangle count and total triangle area of the model.
fn mesh_area(model: &StepModel) -> (usize, f64) {
    let (mut count, mut area) = (0, 0.0);
    for shape in model.parts.iter().flat_map(|p| &p.shapes) {
        let pos = &shape.mesh.positions;
        for t in &shape.mesh.triangles {
            let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
            let (u, v) = (
                [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
            );
            let n = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            area += 0.5 * (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            count += 1;
        }
    }
    (count, area)
}

/// Area of the head's triangle face.
const TRIANGLE_AREA: f64 = 0.5;

#[test]
fn a_plane_face_with_a_60_000_point_loop_is_meshed() {
    let n = 60_000;
    let ring = comb(n, 30_000.0);
    let (mut body, mut next) = (String::new(), 1000);
    let l = poly_loop(&mut body, &mut next, &on_plane(&ring));
    let model = read_step(&shell_file(body, next, &[(PLANE, vec![l])])).unwrap();
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    let (count, area) = mesh_area(&model);
    assert_eq!(count, n - 2 + 1);
    let want = ring_area(&ring) + TRIANGLE_AREA;
    assert!((area - want).abs() <= 1e-9 * want, "{area} vs {want}");
}

#[test]
fn a_plane_face_with_a_large_hole_is_meshed() {
    // 100 000 points on the outer star, 100 000 on a star-shaped hole.
    let n = 100_000;
    let (outer, mut hole) = (star(n, 1000.0), star(n, 300.0));
    hole.reverse();
    let (mut body, mut next) = (String::new(), 1000);
    let lo = poly_loop(&mut body, &mut next, &on_plane(&outer));
    let lh = poly_loop(&mut body, &mut next, &on_plane(&hole));
    let model = read_step(&shell_file(body, next, &[(PLANE, vec![lo, lh])])).unwrap();
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    let (count, area) = mesh_area(&model);
    assert_eq!(count, 2 * n + 1);
    let want = ring_area(&outer) - ring_area(&hole) + TRIANGLE_AREA;
    assert!((area - want).abs() <= 1e-9 * want, "{area} vs {want}");
}

/// A circle of radius 40 drawn on the unrolled cylinder (it spans
/// 0.8 rad), counter-clockwise seen from outside.
fn circle_on_cylinder(n: usize) -> Vec<[f64; 2]> {
    (0..n)
        .map(|i| {
            let a = core::f64::consts::TAU * i as f64 / n as f64;
            [120.0 + 40.0 * a.cos(), 40.0 * a.sin()]
        })
        .collect()
}

#[test]
fn a_cylinder_face_with_a_50_000_point_loop_is_meshed() {
    let n = 50_000;
    let ring = circle_on_cylinder(n);
    let (mut body, mut next) = (String::new(), 1000);
    let l = poly_loop(&mut body, &mut next, &on_cylinder(&ring));
    let model = read_step(&shell_file(body, next, &[(CYLINDER, vec![l])])).unwrap();
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    let (count, area) = mesh_area(&model);
    assert!(count >= n - 2, "{count}");
    let want = ring_area(&ring) + TRIANGLE_AREA;
    // Every boundary point lies on the surface and the triangles follow
    // the cylinder's rulings (measured: 8e-11 under).
    assert!((area - want).abs() <= 1e-9 * want, "{area} vs {want}");
}

#[test]
fn a_cylinder_face_with_a_hole_is_meshed() {
    // 20 000 points on the outer circle, 20 000 on a star-shaped hole.
    let n = 20_000;
    let outer = circle_on_cylinder(n);
    let mut hole: Vec<[f64; 2]> = star(n, 15.0).iter().map(|p| [p[0] + 120.0, p[1]]).collect();
    hole.reverse();
    let (mut body, mut next) = (String::new(), 1000);
    let lo = poly_loop(&mut body, &mut next, &on_cylinder(&outer));
    let lh = poly_loop(&mut body, &mut next, &on_cylinder(&hole));
    let model = read_step(&shell_file(body, next, &[(CYLINDER, vec![lo, lh])])).unwrap();
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    let (count, area) = mesh_area(&model);
    assert!(count >= 2 * n, "{count}");
    let want = ring_area(&outer) - ring_area(&hole) + TRIANGLE_AREA;
    // Measured: 1.1e-5 under.
    assert!((area - want).abs() <= 1e-4 * want, "{area} vs {want}");
}

/// Uniform values in `[0, 1)` (a fixed linear congruential sequence).
fn noise(state: &mut u64) -> f64 {
    *state = state
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    (*state >> 11) as f64 / (1u64 << 53) as f64
}

#[test]
fn a_large_self_crossing_cylinder_loop_is_rejected_and_the_rest_kept() {
    // 60 000 random points on the cylinder: the loop crosses itself
    // everywhere. Refusing it is linear in its size (25 ms measured), so
    // it is attempted, and the rest of the shell is kept.
    let mut state = 99;
    let ring: Vec<[f64; 2]> = (0..60_000)
        .map(|_| [noise(&mut state) * 600.0, noise(&mut state) * 30.0])
        .collect();
    let (mut body, mut next) = (String::new(), 1000);
    let l = poly_loop(&mut body, &mut next, &on_cylinder(&ring));
    let model = read_step(&shell_file(body, next, &[(CYLINDER, vec![l])])).unwrap();
    assert_eq!(model.triangle_count(), 1);
    assert_eq!(model.warnings.len(), 1, "{:?}", model.warnings);
    assert!(
        !model.warnings[0].contains("too large to triangulate"),
        "{:?}",
        model.warnings
    );
}

#[test]
fn a_large_self_crossing_plane_loop_is_rejected_and_the_rest_kept() {
    // Rejecting a plane loop is linear in its size, so it is attempted.
    let mut state = 7;
    let ring: Vec<[f64; 2]> = (0..60_000)
        .map(|_| [noise(&mut state) * 1000.0, noise(&mut state) * 1000.0])
        .collect();
    let (mut body, mut next) = (String::new(), 1000);
    let l = poly_loop(&mut body, &mut next, &on_plane(&ring));
    let model = read_step(&shell_file(body, next, &[(PLANE, vec![l])])).unwrap();
    assert_eq!(model.triangle_count(), 1);
    assert_eq!(model.warnings.len(), 1, "{:?}", model.warnings);
}

#[test]
fn a_plane_face_with_a_hole_outside_its_outer_loop_is_rejected_and_the_rest_kept() {
    let (outer, mut hole) = (star(64, 100.0), star(64, 10.0));
    for p in &mut hole {
        p[0] += 500.0;
    }
    hole.reverse();
    let (mut body, mut next) = (String::new(), 1000);
    let lo = poly_loop(&mut body, &mut next, &on_plane(&outer));
    let lh = poly_loop(&mut body, &mut next, &on_plane(&hole));
    let model = read_step(&shell_file(body, next, &[(PLANE, vec![lo, lh])])).unwrap();
    assert_eq!(model.triangle_count(), 1);
    assert_eq!(model.warnings.len(), 1, "{:?}", model.warnings);
}

/// The read of `faces` over one shared loop must hit the work budget.
fn assert_stopped(body: String, next: u32, faces: &[(u32, Vec<u32>)]) {
    match read_step(&shell_file(body, next, faces)) {
        Err(Error::LimitExceeded(m)) => assert!(m.contains("work budget"), "{m}"),
        other => panic!("expected the work budget to stop the read, got {other:?}"),
    }
}

#[test]
fn faces_with_a_hole_repeating_the_outer_loop_are_stopped() {
    // 2 000 faces over one 512-point comb used as outer bound and as
    // hole: each refusal costs 0.3 ms, far more than the 60 bytes a face
    // adds to the file, and the boundary points charged add up.
    let ring = comb(512, 512.0);
    let (mut body, mut next) = (String::new(), 1000);
    let l = poly_loop(&mut body, &mut next, &on_plane(&ring));
    assert_stopped(body, next, &vec![(PLANE, vec![l, l]); 2000]);
}

#[test]
fn curved_faces_sharing_a_self_crossing_loop_are_stopped() {
    // 2 000 cylinder faces over one loop of 1 024 random points (0.3 ms
    // a refusal).
    let mut state = 5;
    let ring: Vec<[f64; 2]> = (0..1024)
        .map(|_| [noise(&mut state) * 600.0, noise(&mut state) * 30.0])
        .collect();
    let (mut body, mut next) = (String::new(), 1000);
    let l = poly_loop(&mut body, &mut next, &on_cylinder(&ring));
    assert_stopped(body, next, &vec![(CYLINDER, vec![l]); 2000]);
}
