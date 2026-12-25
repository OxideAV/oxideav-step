//! Decode an arbitrary byte string through the registry front end: the
//! reader, then the model → scene mapping (assembly expansion into
//! nodes, per-colour primitives, per-occurrence colour variants). It
//! must never panic, loop or allocate without bound on hostile input.

#![no_main]

use libfuzzer_sys::fuzz_target;
use oxideav_mesh3d::Mesh3DDecoder;
use oxideav_step::{GeometryLimits, ReadOptions, StepDecoder, StepLimits, Tolerance};

fuzz_target!(|data: &[u8]| {
    let opts = ReadOptions::default()
        .with_parse_limits(
            StepLimits::default()
                .with_max_input_len(64 * 1024)
                .with_max_instances(4096)
                .with_max_depth(16)
                .with_max_string_len(1024),
        )
        .with_geometry_limits(
            GeometryLimits::default()
                .with_max_triangles(100_000)
                .with_max_curve_samples(4096)
                .with_max_nodes(20_000),
        )
        .with_tolerance(Tolerance::default().with_relative(1e-2));
    // Results are irrelevant; only the absence of panics / runaway work
    // matters.
    let _ = StepDecoder::with_options(opts).decode(data);
});
