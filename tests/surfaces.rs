//! Small, independent STEP surfaces in radians and millimetres.
use oxideav_step::{
    GeometryLimits,
    geom::{Geo, surface},
    units::ContextUnits,
};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::rc::Rc;

fn sample() -> oxideav_step::StepFile {
    oxideav_ifc::parse_step(
        br#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('surface tests'),'2;1');
FILE_NAME('surfaces','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=DIRECTION('',(0.,0.,1.));
#3=DIRECTION('',(1.,0.,0.));
#4=DIRECTION('',(0.,1.,0.));
#5=AXIS2_PLACEMENT_3D('',#1,#2,#3);
#6=AXIS1_PLACEMENT('',#1,#2);
#7=CARTESIAN_POINT('',(3.,0.,0.));
#8=AXIS2_PLACEMENT_3D('',#7,#4,#3);
#9=AXIS2_PLACEMENT_3D('',#1,#4,#3);
#10=TOROIDAL_SURFACE('',#5,3.,2.);
#11=OFFSET_SURFACE('',#10,1.,.F.);
#12=OFFSET_SURFACE('',#10,2.,.T.);
#13=DEGENERATE_TOROIDAL_SURFACE('',#5,3.,4.,.T.);
#14=OFFSET_SURFACE('',#13,-2.,.F.);
#15=OFFSET_SURFACE('',#10,-2.,.F.);
#16=PLANE('',#5);
#17=OFFSET_SURFACE('',#16,5.,.F.);
#18=RECTANGULAR_TRIMMED_SURFACE('',#17,0.,1.,0.,1.,.T.,.T.);
#20=VECTOR('',#2,1.);
#21=VECTOR('',#3,1.);
#22=DIRECTION('',(1.,0.,1.));
#23=VECTOR('',#22,1.);
#24=VECTOR('',#4,1.);
#25=LINE('',#7,#20);
#26=LINE('',#7,#21);
#27=LINE('',#7,#23);
#28=LINE('',#7,#24);
#30=SURFACE_OF_REVOLUTION('',#25,#6);
#31=SURFACE_OF_REVOLUTION('',#26,#6);
#32=SURFACE_OF_REVOLUTION('',#27,#6);
#33=SURFACE_OF_REVOLUTION('',#28,#6);
#34=OFFSET_SURFACE('',#32,1.,.F.);
#35=RECTANGULAR_TRIMMED_SURFACE('',#32,0.,1.,0.,1.,.T.,.T.);
#36=SURFACE_OF_LINEAR_EXTRUSION('',#26,#20);
#37=SURFACE_OF_LINEAR_EXTRUSION('',#25,#20);
#38=CONICAL_SURFACE('',#5,1.,0.5);
#39=OFFSET_SURFACE('',#38,1.,.F.);
#40=CIRCLE('',#8,4.);
#41=CIRCLE('',#8,2.);
#42=CIRCLE('',#9,2.);
#43=CIRCLE('',#5,2.);
#44=SURFACE_OF_REVOLUTION('',#40,#6);
#45=SURFACE_OF_REVOLUTION('',#41,#6);
#46=SURFACE_OF_REVOLUTION('',#42,#6);
#47=SURFACE_OF_LINEAR_EXTRUSION('',#43,#20);
#48=SURFACE_OF_LINEAR_EXTRUSION('',#43,#23);
#50=CYLINDRICAL_SURFACE('',#5,2.);
#51=OFFSET_SURFACE('',#50,-1.,.F.);
#52=SPHERICAL_SURFACE('',#5,2.);
#53=OFFSET_SURFACE('',#52,1.,.F.);
#54=OFFSET_SURFACE('',#54,1.,.F.);
#60=CARTESIAN_POINT('',(0.,4.,0.));
#61=CARTESIAN_POINT('',(3.,4.,2.));
#62=BEZIER_SURFACE('',1,1,((#1,#60),(#7,#61)),.UNSPECIFIED.,.F.,.F.,.F.);
#63=QUASI_UNIFORM_SURFACE('',1,1,((#1,#60),(#7,#61)),.UNSPECIFIED.,.F.,.F.,.F.);
#64=UNIFORM_SURFACE('',1,1,((#1,#60),(#7,#61)),.UNSPECIFIED.,.F.,.F.,.F.);
#65=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#60),(#7,#61)),.UNSPECIFIED.,.T.,.T.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
#66=BEZIER_SURFACE('',2,2,((#1,#60),(#7,#61)),.UNSPECIFIED.,.F.,.F.,.F.);
#67=(BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#1,#60),(#7,#61)),.UNSPECIFIED.,.F.,.F.,.F.)
 B_SPLINE_SURFACE_WITH_KNOTS((2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.)
 GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(((1.,1.),(1.,3.)))
 REPRESENTATION_ITEM('weighted') SURFACE());
ENDSEC;
END-ISO-10303-21;"#,
    )
    .unwrap()
}

fn geo(step: &oxideav_step::StepFile) -> Geo<'_> {
    Geo::new(
        step,
        &ContextUnits::default(),
        1e-3,
        0.35,
        GeometryLimits::default(),
    )
}

fn near(p: [f64; 3], q: [f64; 3]) {
    assert!(
        p.iter().zip(q).all(|(a, b)| (a - b).abs() < 1e-9),
        "{p:?} != {q:?}"
    );
}

#[test]
fn offsets_across_the_axis_keep_the_analytic_torus() {
    let step = sample();
    let mut g = geo(&step);
    for (id, minor) in [
        (10, 2.),
        (11, 3.),
        (12, 4.),
        (13, 4.),
        (14, 2.),
        (44, 4.),
        (45, 2.),
    ] {
        let torus = g
            .surface(id, 10.)
            .unwrap_or_else(|e| panic!("#{id}: {e:?}"));
        assert_eq!(torus.periods(), (Some(TAU), Some(TAU)), "#{id}");
        near(torus.point_at([0., 0.]), [3. + minor, 0., 0.]);
        near(torus.point_at([FRAC_PI_2, FRAC_PI_2]), [0., 3., minor]);
        assert!(Rc::ptr_eq(&torus, &g.surface(id, 20.).unwrap()));
    }
    assert!(g.surface(15, 0.).is_err());
}

#[test]
fn cone_refinement_tracks_each_face_extent() {
    let step = sample();
    let mut g = geo(&step);
    for id in [32, 34, 35, 38, 39] {
        let small = g.surface(id, 2.).unwrap().param_steps().0.unwrap();
        let large = g.surface(id, 200.).unwrap().param_steps().0.unwrap();
        assert!(small > large, "#{id}: {small} vs {large}");
        assert_eq!(g.surface(id, 2.).unwrap().param_steps().0, Some(small));
    }
}

#[test]
fn analytic_planes_cylinders_and_spheres() {
    let step = sample();
    let mut g = geo(&step);
    for id in [16, 17, 18, 31, 36] {
        assert!(g.surface(id, 1.).unwrap().is_plane());
    }
    near(g.surface(18, 1.).unwrap().point_at([1., 2.]), [1., 2., 5.]);
    assert!(surface::is_plane(&g, 18));
    for (id, r) in [(30, 3.), (47, 2.), (50, 2.), (51, 1.)] {
        let cylinder = g.surface(id, 5.).unwrap();
        near(cylinder.point_at([0., 4.]), [r, 0., 4.]);
        assert!(Rc::ptr_eq(&cylinder, &g.surface(id, 20.).unwrap()));
    }
    for (id, r) in [(46, 2.), (52, 2.), (53, 3.)] {
        near(
            g.surface(id, 5.).unwrap().point_at([0., FRAC_PI_2]),
            [0., 0., r],
        );
    }
    assert!(g.surface(48, 1.).is_ok());
}

#[test]
fn unsupported_or_invalid_profiles_report_consistent_errors() {
    let step = sample();
    let mut g = geo(&step);
    for id in [1, 33, 37, 54, 999] {
        let first = g.surface(id, 1.).err().unwrap();
        let second = g.surface(id, 100.).err().unwrap();
        assert_eq!(first.to_string(), second.to_string());
    }
}

#[test]
fn implicit_and_explicit_knots_preserve_the_same_bilinear_patch() {
    let step = sample();
    let mut g = geo(&step);
    for id in [62, 63, 64, 65] {
        let patch = g.surface(id, 1.).unwrap();
        assert_eq!(patch.periods(), (None, None), "#{id}");
        near(patch.point_at([0.5, 0.5]), [1.5, 2., 0.5]);
        near(patch.point_at([0.25, 0.75]), [0.75, 3., 0.375]);
        assert!(Rc::ptr_eq(&patch, &g.surface(id, 100.).unwrap()));
    }
    assert!(g.surface(66, 1.).is_err());
    let weighted = g.surface(67, 1.).unwrap();
    near(weighted.point_at([0.5, 0.5]), [2., 8. / 3., 1.]);
}
