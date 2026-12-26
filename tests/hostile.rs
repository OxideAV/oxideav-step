//! Hostile inputs: small files that reference the same instances over
//! and over must be refused (or read) in time and memory proportional
//! to their size. Each case used to hang, or to allocate without bound,
//! before the reader metered its work.

use oxideav_step::geom::brep::{BrepMesher, MAX_WARNINGS};
use oxideav_step::geom::{Geo, GeometryLimits, WorkBudget};
use oxideav_step::units::ContextUnits;
use oxideav_step::{Error, read_step};

const HEAD: &str = "ISO-10303-21;HEADER;FILE_DESCRIPTION((''),'2;1');\
    FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;\n";
const TAIL: &str = "ENDSEC;END-ISO-10303-21;\n";

/// One triangle as a surface model: instances `#100..=#107`, item `#107`.
const TRIANGLE: &str = "#100=CARTESIAN_POINT('',(0.,0.,0.));#101=CARTESIAN_POINT('',(1.,0.,0.));\
    #102=CARTESIAN_POINT('',(0.,1.,0.));#103=POLY_LOOP('',(#100,#101,#102));\
    #104=FACE_OUTER_BOUND('',#103,.T.);#105=FACE('',(#104));#106=OPEN_SHELL('',(#105));\
    #107=SHELL_BASED_SURFACE_MODEL('',(#106));\n";

fn file(body: &str) -> Vec<u8> {
    format!("{HEAD}{TRIANGLE}{body}{TAIL}").into_bytes()
}

/// `#id` repeated `n` times, comma separated.
fn refs(id: u32, n: usize) -> String {
    vec![format!("#{id}"); n].join(",")
}

fn assert_work_limit(bytes: &[u8]) {
    match read_step(bytes) {
        Err(Error::LimitExceeded(m)) => assert!(m.contains("work budget"), "{m}"),
        other => panic!("expected the work budget to stop the read, got {other:?}"),
    }
}

#[test]
fn style_lists_naming_one_nested_assignment_do_not_explode() {
    // 14 nested style assignments, each naming the next one 8 times:
    // 8^12 visits without a per-item step cap (a 1.5 kB file).
    let mut body =
        String::from("#1=SHAPE_REPRESENTATION('',(#107),$);#2=STYLED_ITEM('',(#10),#107);\n");
    for d in 0..14u32 {
        body += &format!(
            "#{}=PRESENTATION_STYLE_ASSIGNMENT(({}));\n",
            10 + d,
            refs(11 + d, 8)
        );
    }
    let model = read_step(&file(&body)).expect("the geometry is fine");
    assert_eq!(model.triangle_count(), 1);
    assert_eq!(model.parts[0].shapes[0].colour, None);
}

#[test]
fn a_real_style_chain_still_resolves_next_to_a_hostile_one() {
    let mut body = String::from(
        "#1=SHAPE_REPRESENTATION('',(#107),$);#2=STYLED_ITEM('',(#10,#40),#107);\n\
         #30=COLOUR_RGB('',0.5,0.25,1.);#31=FILL_AREA_STYLE_COLOUR('',#30);\
         #32=FILL_AREA_STYLE('',(#31));#33=SURFACE_STYLE_FILL_AREA(#32);\
         #34=SURFACE_SIDE_STYLE('',(#33));#35=SURFACE_STYLE_USAGE(.BOTH.,#34);\
         #40=PRESENTATION_STYLE_ASSIGNMENT((#35));#3=STYLED_ITEM('',(#40),#105);\n",
    );
    for d in 0..14u32 {
        body += &format!(
            "#{}=PRESENTATION_STYLE_ASSIGNMENT(({}));\n",
            10 + d,
            refs(11 + d, 8)
        );
    }
    let model = read_step(&file(&body)).expect("the geometry is fine");
    // #2 spends its steps in the hostile chain; #3 (a face style) is
    // looked up with its own allowance.
    let shape = &model.parts[0].shapes[0];
    assert_eq!(shape.triangle_colours, vec![Some([0.5, 0.25, 1.0, 1.0])]);
}

#[test]
fn nested_tessellated_shells_fanning_out_are_stopped() {
    // 7 levels × 16 references each = 16^7 visits of an empty shell.
    let mut body = String::from("#1=SHAPE_REPRESENTATION('',(#107,#10),$);\n");
    for d in 0..7u32 {
        body += &format!(
            "#{}=TESSELLATED_SHELL('',({}),$);\n",
            10 + d,
            refs(11 + d, 16)
        );
    }
    body += "#17=TESSELLATED_SHELL('',(),$);\n";
    assert_work_limit(&file(&body));
}

#[test]
fn a_degenerate_face_listed_through_three_levels_is_stopped() {
    // 80 shells × 80 faces × 80 bounds of one 200-point degenerate loop:
    // 10^8 point visits and 512 000 warnings from 2.5 kB.
    let body = format!(
        "#1=SHAPE_REPRESENTATION('',(#107,#10),$);#10=SHELL_BASED_SURFACE_MODEL('',({}));\
         #11=OPEN_SHELL('',({}));#12=FACE('',({}));#13=FACE_BOUND('',#14,.T.);\
         #14=POLY_LOOP('',({}));\n",
        refs(11, 80),
        refs(12, 80),
        refs(13, 80),
        refs(100, 200)
    );
    assert_work_limit(&file(&body));
}

#[test]
fn nested_composite_curves_fanning_out_are_stopped() {
    // 11 composite levels × 8 segments each naming the next level.
    let mut body = String::from(
        "#1=SHAPE_REPRESENTATION('',(#107,#10),$);#10=SHELL_BASED_SURFACE_MODEL('',(#11));\
         #11=OPEN_SHELL('',(#12));#12=FACE('',(#13));#13=FACE_BOUND('',#14,.T.);\
         #14=EDGE_LOOP('',(#15));#15=ORIENTED_EDGE('',*,*,#16,.T.);\
         #16=EDGE_CURVE('',#17,#18,#200,.T.);#17=VERTEX_POINT('',#100);#18=VERTEX_POINT('',#101);\n",
    );
    for d in 0..11u32 {
        body += &format!(
            "#{}=COMPOSITE_CURVE('',({}),.F.);#{}=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#{});\n",
            200 + 2 * d,
            refs(201 + 2 * d, 8),
            201 + 2 * d,
            202 + 2 * d
        );
    }
    body += "#222=POLYLINE('',(#100,#101,#102));\n";
    assert_work_limit(&file(&body));
}

#[test]
fn warnings_are_capped() {
    // One shell listing a face that cannot be meshed 5 000 times: within
    // the work budget, but every use used to add a warning string.
    let body = format!(
        "#1=SHAPE_REPRESENTATION('',(#107,#11),$);#11=OPEN_SHELL('',({}));\
         #12=FACE('',(#13));#13=FACE_BOUND('',#14,.T.);#14=POLY_LOOP('',(#100,#100,#100));\n",
        refs(12, 5000)
    );
    let model = read_step(&file(&body)).expect("the triangle is still read");
    assert_eq!(model.triangle_count(), 1);
    assert_eq!(model.warnings.len(), MAX_WARNINGS + 1);
    assert_eq!(model.warnings[MAX_WARNINGS], "further warnings suppressed");
}

#[test]
fn layer_names_are_not_copied_without_bound() {
    // 2 000 uses of one item × 20 layers with 2 000-byte names: 80 MB of
    // copies from a 45 kB file.
    let mut body = format!("#1=SHAPE_REPRESENTATION('',({}),$);\n", refs(107, 2000));
    for i in 0..20u32 {
        body += &format!(
            "#{}=PRESENTATION_LAYER_ASSIGNMENT('{}','',(#107));\n",
            10 + i,
            "y".repeat(2000)
        );
    }
    assert_work_limit(&file(&body));
}

#[test]
fn representations_sharing_one_large_shell_are_stopped() {
    // 1 000 representations each holding the same 1 000-face shell whose
    // faces all fail: a million face visits (and warnings) from 70 kB.
    let mut body = String::from(
        "#1=SHAPE_REPRESENTATION('',(#107),$);#13=FACE_BOUND('',#14,.T.);\
         #14=POLY_LOOP('',(#100,#100,#100));\n",
    );
    let faces: Vec<String> = (0..1000).map(|i| format!("#{}", 1000 + i)).collect();
    body += &format!("#10=OPEN_SHELL('',({}));\n", faces.join(","));
    for i in 0..1000u32 {
        body += &format!(
            "#{}=FACE('',(#13));#{}=SHAPE_REPRESENTATION('',(#10),$);\n",
            1000 + i,
            100_000 + i
        );
    }
    assert_work_limit(&file(&body));
}

#[test]
fn a_loop_too_costly_to_triangulate_is_skipped_not_fatal() {
    // Triangulating a plane face is metered at 64 units per boundary
    // point; a face the budget cannot cover is skipped, the rest is kept.
    let n = 2000u32;
    let mut body = String::new();
    let mut ids = Vec::new();
    for i in 0..n {
        body += &format!(
            "#{}=CARTESIAN_POINT('',({}.,{}.,0.));\n",
            1000 + i,
            i,
            (i % 2) * 5
        );
        ids.push(format!("#{}", 1000 + i));
    }
    body += &format!(
        "#{}=CARTESIAN_POINT('',({n}.,-9.,0.));#{}=CARTESIAN_POINT('',(0.,-9.,0.));\n",
        1000 + n,
        1001 + n
    );
    ids.push(format!("#{}", 1000 + n));
    ids.push(format!("#{}", 1001 + n));
    body += &format!(
        "#11=OPEN_SHELL('',(#12,#105));#12=FACE('',(#13));#13=FACE_OUTER_BOUND('',#14,.T.);\
         #14=POLY_LOOP('',({}));\n",
        ids.join(",")
    );
    let step = oxideav_ifc::parse_step(&file(&body)).unwrap();
    let run = |units: u64| {
        let work = WorkBudget::new(units);
        let mut geo = Geo::new(
            &step,
            &ContextUnits::default(),
            1e-3,
            0.2,
            GeometryLimits::default(),
        )
        .with_work(work.clone());
        let mut m = BrepMesher::new(&mut geo);
        m.item(11).expect("the shell itself is fine");
        let warnings = std::mem::take(&mut m.warnings);
        (m.finish().mesh.triangles.len(), warnings, work.exhausted())
    };
    // 64 (n + 2) ≈ 128 000 units for the big face alone.
    let (triangles, warnings, exhausted) = run(20_000);
    assert_eq!(triangles, 1, "only the small face fits the budget");
    assert_eq!(warnings.len(), 1);
    assert!(
        warnings[0].contains("too large to triangulate"),
        "{warnings:?}"
    );
    assert!(!exhausted);
    let (triangles, warnings, _) = run(1_000_000);
    assert_eq!(triangles, n as usize + 1);
    assert!(warnings.is_empty());
}

/// A whole sphere of radius 3 bounded by one seam meridian: the face
/// `#223` on the surface `#218`, bounded by `#222`.
const SPHERE_FACE: &str = "#206=CARTESIAN_POINT('',(0.,0.,3.));#207=VERTEX_POINT('',#206);\
    #208=CARTESIAN_POINT('',(0.,0.,-3.));#209=VERTEX_POINT('',#208);\
    #210=CARTESIAN_POINT('',(0.,0.,0.));#211=DIRECTION('',(0.,-1.,0.));\
    #212=DIRECTION('',(1.,0.,0.));#213=AXIS2_PLACEMENT_3D('',#210,#211,#212);\
    #214=CIRCLE('',#213,3.);#215=EDGE_CURVE('',#207,#209,#214,.F.);\
    #216=DIRECTION('',(0.,0.,1.));#217=AXIS2_PLACEMENT_3D('',#210,#216,#212);\
    #218=SPHERICAL_SURFACE('',#217,3.);#219=ORIENTED_EDGE('',*,*,#215,.T.);\
    #220=ORIENTED_EDGE('',*,*,#215,.F.);#221=EDGE_LOOP('',(#219,#220));\
    #222=FACE_OUTER_BOUND('',#221,.T.);#223=ADVANCED_FACE('',(#222),#218,.T.);\n";

/// The sphere face used `n` times: listed by one shell (`0`), through
/// `n` uses of one shell (`1`), as `n` uses of one representation item
/// (`2`), or as `n` faces of their own sharing the loop (`3`).
fn sphere_file(n: usize, how: u8) -> Vec<u8> {
    let mut body = String::from(SPHERE_FACE);
    match how {
        0 => {
            body += &format!(
                "#224=OPEN_SHELL('',({}));#225=SHELL_BASED_SURFACE_MODEL('',(#224));\
                 #1=SHAPE_REPRESENTATION('',(#225),$);\n",
                refs(223, n)
            );
        }
        1 => {
            body += &format!(
                "#224=OPEN_SHELL('',(#223));#225=SHELL_BASED_SURFACE_MODEL('',({}));\
                 #1=SHAPE_REPRESENTATION('',(#225),$);\n",
                refs(224, n)
            );
        }
        2 => {
            body += &format!(
                "#224=OPEN_SHELL('',(#223));#225=SHELL_BASED_SURFACE_MODEL('',(#224));\
                 #1=SHAPE_REPRESENTATION('',({}),$);\n",
                refs(225, n)
            );
        }
        _ => {
            let mut faces = Vec::new();
            for i in 0..n {
                body += &format!("#{}=ADVANCED_FACE('',(#222),#218,.T.);\n", 1000 + i);
                faces.push(format!("#{}", 1000 + i));
            }
            body += &format!(
                "#224=OPEN_SHELL('',({}));#225=SHELL_BASED_SURFACE_MODEL('',(#224));\
                 #1=SHAPE_REPRESENTATION('',(#225),$);\n",
                faces.join(",")
            );
        }
    }
    file(&body)
}

#[test]
fn a_sphere_read_once_fits_the_default_budget() {
    // 53 000 triangles from 1.4 kB: under a quarter of the allowance of
    // the smallest file (the refinement of a curved face is charged 4
    // units a triangle).
    let bytes = sphere_file(1, 0);
    let model = read_step(&bytes).expect("one sphere is an ordinary model");
    assert!(
        model.triangle_count() > 20_000,
        "{}",
        model.triangle_count()
    );
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);

    let step = oxideav_ifc::parse_step(&bytes).unwrap();
    let work = WorkBudget::for_file(&step);
    let allowance = work.remaining();
    let mut geo = Geo::new(
        &step,
        &ContextUnits::default(),
        6e-3,
        oxideav_step::Tolerance::default().max_angle,
        GeometryLimits::default(),
    )
    .with_work(work.clone());
    geo.size = 6.0;
    let mut m = BrepMesher::new(&mut geo);
    m.item(225).unwrap();
    let triangles = m.triangle_count() as u64;
    let spent = allowance - work.remaining();
    assert!(spent >= 4 * triangles, "{spent} units for {triangles}");
    assert!(spent < allowance / 3, "{spent} of {allowance}");
}

#[test]
fn a_sphere_face_used_many_times_is_stopped() {
    // Refining a curved face costs time by the triangle and the file
    // pays nothing for another use of it: 2 000 uses made 28 million
    // triangles in 24 s before the refinement was charged.
    for how in 0..4 {
        for n in [20, 2000] {
            let bytes = sphere_file(n, how);
            assert_work_limit(&bytes);
        }
    }
}

#[test]
fn a_curved_face_the_budget_cannot_pay_for_ends_the_read() {
    // With little budget left the face is limited to the triangles that
    // budget pays for; it may finish the round of subdivision it began
    // (under eight times the limit), and the charge then ends the read.
    let bytes = sphere_file(1, 0);
    let step = oxideav_ifc::parse_step(&bytes).unwrap();
    for units in [20_000u64, 50_000, 200_000] {
        let work = WorkBudget::new(units);
        let mut geo = Geo::new(
            &step,
            &ContextUnits::default(),
            6e-3,
            oxideav_step::Tolerance::default().max_angle,
            GeometryLimits::default(),
        )
        .with_work(work.clone());
        geo.size = 6.0;
        let mut m = BrepMesher::new(&mut geo);
        // The shell reports the face and goes on; the read ends at the
        // next metered step.
        m.item(225).unwrap();
        assert!(work.exhausted(), "{units} units");
        assert_eq!(m.warnings.len(), 1, "{:?}", m.warnings);
        assert!(m.warnings[0].contains("work budget"), "{:?}", m.warnings);
        // The face that ran out is not kept.
        assert_eq!(m.triangle_count(), 0, "{units} units");
    }
}

#[test]
fn a_face_cut_short_by_the_triangle_limit_is_kept_with_a_warning() {
    // The triangle limit leaves this face 2 000 triangles: it is meshed
    // over its whole boundary but not to the tolerance, and says so.
    let bytes = sphere_file(1, 0);
    let step = oxideav_ifc::parse_step(&bytes).unwrap();
    let mut geo = Geo::new(
        &step,
        &ContextUnits::default(),
        6e-3,
        oxideav_step::Tolerance::default().max_angle,
        GeometryLimits::default().with_max_triangles(2_000),
    );
    geo.size = 6.0;
    let mut m = BrepMesher::new(&mut geo);
    m.item(225).unwrap();
    let triangles = m.triangle_count();
    assert!(triangles > 0 && triangles < 16_000, "{triangles}");
    assert_eq!(m.warnings.len(), 1, "{:?}", m.warnings);
    assert!(
        m.warnings[0].contains("coarser than the tolerance"),
        "{:?}",
        m.warnings
    );
}

#[test]
fn a_finer_mesh_asked_for_by_the_caller_is_not_charged_to_the_file() {
    // A caller asking for a denser mesh than the default gets more
    // triangles from the same file; the charge a triangle shrinks with
    // the density asked for, so the read still fits the allowance.
    let bytes = sphere_file(1, 0);
    let coarse = read_step(&bytes).unwrap().triangle_count();
    let opts = oxideav_step::ReadOptions::default().with_tolerance(
        oxideav_step::Tolerance::default()
            .with_relative(1e-4)
            .with_max_angle(0.02),
    );
    let model = oxideav_step::read_step_with(&bytes, &opts).expect("still within the budget");
    assert!(model.triangle_count() > coarse * 3 / 2, "{coarse}");
}

/// A shell whose every face has its own colour maps to one primitive
/// and one material per colour (grouping is by hash, not by a scan of
/// the groups found so far).
#[cfg(feature = "registry")]
#[test]
fn one_colour_per_face_maps_to_one_primitive_each() {
    let n = 300u32;
    let mut body =
        String::from("#1=SHAPE_REPRESENTATION('',(#3),$);#3=SHELL_BASED_SURFACE_MODEL('',(#4));\n");
    let mut faces = Vec::new();
    for i in 0..n {
        let b = 1000 + 10 * i;
        faces.push(format!("#{b}"));
        body += &format!(
            "#{b}=FACE('',(#104));#{}=COLOUR_RGB('',{:.6},0.5,0.5);#{}=FILL_AREA_STYLE_COLOUR('',#{});\
             #{}=FILL_AREA_STYLE('',(#{}));#{}=SURFACE_STYLE_FILL_AREA(#{});\
             #{}=SURFACE_SIDE_STYLE('',(#{}));#{}=SURFACE_STYLE_USAGE(.BOTH.,#{});\
             #{}=PRESENTATION_STYLE_ASSIGNMENT((#{}));#{}=STYLED_ITEM('',(#{}),#{b});\n",
            b + 1,
            f64::from(i) / f64::from(n),
            b + 2,
            b + 1,
            b + 3,
            b + 2,
            b + 4,
            b + 3,
            b + 5,
            b + 4,
            b + 6,
            b + 5,
            b + 7,
            b + 6,
            b + 8,
            b + 7,
        );
    }
    body += &format!("#4=OPEN_SHELL('',({}));\n", faces.join(","));
    let model = read_step(&file(&body)).unwrap();
    assert_eq!(model.triangle_count(), n as usize);
    let scene = oxideav_step::scene_from_model(&model);
    assert_eq!(scene.materials.len(), n as usize);
    assert_eq!(scene.meshes.len(), 1);
    let prims = &scene.meshes[0].primitives;
    assert_eq!(prims.len(), n as usize);
    // Groups keep first-use order: primitive k carries material k.
    for (k, p) in prims.iter().enumerate() {
        assert_eq!(p.material.map(|m| m.0 as usize), Some(k));
    }
}
