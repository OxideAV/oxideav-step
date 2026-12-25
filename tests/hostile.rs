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
    // Triangulating a loop is metered by the square of its vertex count;
    // a face the budget cannot cover is skipped and the rest is kept.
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
    // (n + 2)² / 128 ≈ 31 000 units for the big face alone.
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
