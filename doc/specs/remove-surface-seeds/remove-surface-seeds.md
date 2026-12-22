# Remove the per-face surface seed points (OPE-281)

**Status: done.** Merged in PR #90 on 2026-12-22. Section 10 records where the implementation departed from this plan.

Stop seeding each CAD face with interior points from a UV grid, and delete the setting and data that carry them. On clip-4 the one seed per face landed exactly where two protecting balls touch, leaving the two one-triangle holes that make `meshVolume()` refuse the part.

## 1. Context

`BoundaryDiscretizer3D` adds an (n−1)² grid of interior points to every face (n = `numberOfSamplesPerSurfaceDirection`, 2 almost everywhere, so one point at the centre of the face's UV range). On clip-4 the band face_0 (z 1 to 1.6) has balls of radius 0.3 at the midpoints of its top and bottom circles, which touch at mid-height. The face's UV centre is exactly that touching point, so the seed sits on the chord between the two balls, a straight line lying in the cylinder. The facet it needs (seed, 117, 335) has zero area and is never restricted, and smoothing opens the gap. face_32 has the mirror case. The seed predates the CGAL pipeline (OPE-186), and nothing records that it is still needed.

## 2. Goal

1. No 3D code path creates surface-interior seed points: the initial triangulation contains corners and curve points only.
2. `DiscretizationSettings3D` has no surface-sample setting, and `DiscretizationResult3D` no `surfaceIdToPointIndicesMap`.
3. clip-4 meshes with 0 missing faces, and `MeshStepFile3DVolume` meshes it.
4. No 3D example gains a boundary defect.
5. The torus slowdown (0.46 s to 1.9 s) is explained in the PR before it lands.

## 3. Non-goals

1. Ball sizing: `SURFACE_DISTANCE_DIVISOR` and the repair pass's handling of touching balls stay as they are. Measured at 2.1: SteppedCylinder gains 4 excess faces and OPE-280 doubles.
2. OPE-280 (the unattributed top-corner mismatches) and OPE-279 (the crash at finer widths).
3. Making the torus faster, unless the investigation finds a defect caused by this change (decided in section 8).
4. 2D discretization (`DiscretizationSettings2D`, `BoundaryDiscretizer2D`).
5. `doc/History/` and earlier specs.

## 4. Current state

1. `src/Meshing/Core/3D/General/BoundaryDiscretizer3D.cpp`: `addSurfaceSamples` (declared at line 41, defined at line 172, called at line 82) fills `points`, `geometryIds` (a seed has only its surface's id) and `surfaceIdToPointIndicesMap`.
2. `src/Meshing/Data/3D/DiscretizationResult3D.h:35`: `surfaceIdToPointIndicesMap`.
3. `src/Meshing/Core/3D/RCDT/ProtectingBallPlacer.cpp:650,667` (`keepUnprotected`): keeps the seeds and remaps their indices.
4. `src/Export/TsvExporter.cpp:272`: writes them as `surface_points` rows in the `*Edges` goldens.
5. `src/Meshing/Core/3D/RCDT/RCDTMesher.cpp:222-223`: logs the sample count.
6. `src/Geometry/3D/Base/DiscretizationSettings3D.h`: the sample count is the last parameter of both constructors (`(optional<size_t>, optional<double>, size_t)` and the fixed-count `(size_t, size_t)`), plus a getter. There are about 50 constructions across `src/Examples/3D/` and `tests/Meshing/Core/`. ThinFin passes 4, which gives 9 seeds per face. Several tests already pass 0.
7. `tests/Meshing/Core/test_BoundaryDiscretizer3D.cpp:355`: `SurfaceInterior_NonzeroSamples_SurfaceMapIsPopulated` tests the seeds.
8. Docs: `doc/RCDT_Current.md:64` (R1.1), `doc/RCDT_Techniques.md:92`, `doc/Example_Authoring_3D_Surface.md:148,154`, `doc/Terminology.md:626` ("Samples Per Surface", describing an older API).

## 5. Design

1. **Delete, don't disable.** Remove `addSurfaceSamples`, the map, its two readers and the setting. A setting nobody should use is not left behind.
2. **Two steps, so the behaviour change is isolated.** Step A removes the seeds, the map and its readers, and re-blesses the goldens. Step B removes the now-unread setting from `DiscretizationSettings3D` and every call site. Step B is a refactor: goldens must not move.
3. **One constructor in step B:** `DiscretizationSettings3D(std::optional<size_t> numberOfSegmentsPerEdge, std::optional<double> maxAngleBetweenSegments)`, plus the default constructor. The fixed-count `(size_t, size_t)` constructor goes, and its sites become `(n, std::nullopt)`. Leaving a `(size_t)` form beside the two-parameter one is a trap: an unedited `(1, 2)` would still compile, silently meaning 1 segment and a 2-radian angle. With one constructor, every remaining call names both arguments. *As built:* that was not enough, because `std::optional<double>` accepts an `int`, so `(3, 2)` still compiled as a 2-radian angle; three call sites using named constants did. A deleted constructor template for an integral angle now makes it a compile error.
4. **Invariant:** every point in the discretization lies on a corner or a curve, so `geometryIds[i]` never names only a surface.
5. **A surface left unmeshed is still caught.** Every face reaching the mesher is bounded by curves, so an unmeshed face shows up as missing faces along all of them in `RestrictedFaceAudit`, and `meshVolume()` refuses. No new guard is added. *Disproved:* a torus discretized one segment per edge collapses both curves onto its single corner, so no curve edge reaches the mesh, and `meshSurface()` returned 0 triangles with 0 defects. The input is now refused (section 10), and the gap in the audit is OPE-284.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` and `cmake --build build-release -j$(nproc)`: no errors.
2. `ctest --test-dir build/tests -j$(nproc) --output-on-failure`: all pass.
3. `grep -rnE "SamplesPerSurface|surfaceIdToPointIndicesMap|addSurfaceSamples|surface_points" src tests doc --exclude-dir=History --exclude-dir=specs`: no output.
4. `grep -rnE "DiscretizationSettings3D[ a-zA-Z]*\([0-9]+, *[0-9]+" src tests`: no output.
5. In a scratch folder, `SPDLOG_LEVEL=info build-release/src/Examples/3D/Surface/MeshStepFile3DSurface src/Examples/3D/STEP/clip-4.stp` (local file, not committed) logs `0 missing face, 6 excess face, 118 surface mismatch, 120 at features below the minimum feature width`.
6. `build-release/src/Examples/3D/Volume/MeshStepFile3DVolume src/Examples/3D/STEP/clip-4.stp` exits 0 and prints a `VolumeMesh3D:` line.
7. Every 3D example except the `MeshStepFile` ones is run from `build-release` and its `boundary defects` log lines are compared with main. Only ZFoldSurface has any (`0 missing face, 0 excess face, 104 surface mismatch, 104 at features below the minimum feature width`); every other example has none.
8. After step A's re-bless: `TIER=full ./scripts/refactor-check.sh` reports OK. After step B, before any `--accept`: it reports OK, unchanged.
9. `./scripts/check-docs.sh` and `./scripts/check-layers.sh`: OK.

## 7. Assumptions

1. Every face reaching the mesher has at least one boundary curve. OCC's closed sphere and torus carry seam edges, so protection reaches every surface.
2. The measurements in the summary were taken by forcing the call site to 1 sample, i.e. no seeds. Deleting the function behaves identically.
3. The timings come from one serial Release run per model, so the size of the run-to-run noise is unknown.
4. ThinFin's 4 samples served only as seeds, and its changed mesh is accepted.
5. The `*Edges` goldens lose their `surface_points` rows; this format change is part of step A's re-bless.
6. `SurfaceInterior_NonzeroSamples_SurfaceMapIsPopulated` is deleted, not rewritten. No test asserts the absence of seeds, because one would only restate the deletion. *As built:* the two hole-in-boundary tests in `test_RCDTMesherBox.cpp` depended on the seeds for their holes, and without them the unrefined box minus cylinder closed. They now mesh a sphere, whose seam points are coplanar, so its unrefined boundary cannot close.
7. No regression test covers the clip-4 hole: no small example reproduces it and clip-4.stp is not committed. Criteria 5 and 6 are a local check.
8. Work happens on branch `ope-281`.
9. `LocalFeatureSize3D`'s `FeatureSample` surface samples are its own sampling and are unaffected.
10. The 2D settings and discretizer share no code with this and are untouched.
11. The memory note `reference_example_authoring_3d_surface.md` points at `doc/Example_Authoring_3D_Surface.md`, which is updated in step C.

## 8. Open questions

None left. Decided:

1. A pathological cause of the torus slowdown is fixed in OPE-281 only if seed removal itself introduces it; anything else gets a new ticket (one change at a time).
2. OPE-281 gets a Plane comment recording the measured cause at the start of implementation (step 1).

## 9. Implementation steps

1. Create branch `ope-281`; OPE-281 is already In Progress. Add a comment to OPE-281 recording the cause: the face's UV-centre seed sits on the touching point of the 0.3 balls on edge_1 and edge_3, and no seeds gives 0 missing faces. Check: `git branch --show-current` prints `ope-281`, and the comment shows on the ticket.
2. Investigate the torus slowdown, with no commit. In a local edit, pass 0 samples at `BoundaryDiscretizer3D.cpp:82`. Profile `TorusSurfaceMesh` from `build-release` under callgrind, with and without the edit, and compare insertion counts and hot spots. Revert the edit. Check: a written cause, to be pasted into the PR, and `git status` clean.
3. Step A, the behaviour change: delete `addSurfaceSamples` and its call, `surfaceIdToPointIndicesMap`, the readers in `ProtectingBallPlacer::keepUnprotected` and `TsvExporter`, the test at `test_BoundaryDiscretizer3D.cpp:355` and the count in the `RCDTMesher` log line. Run criteria 1, 2 and 5 to 7, then `TIER=full ./scripts/refactor-check.sh --accept`, and offer a commit.
4. Step B, the refactor: remove the sample parameter and getter from `DiscretizationSettings3D`, delete the fixed-count constructor and update every call site. Check: criteria 1, 2, 4 and 8 (goldens unchanged). Offer a commit.
5. Step C, docs: update `doc/RCDT_Current.md` R1.1, `doc/RCDT_Techniques.md:92`, `doc/Example_Authoring_3D_Surface.md`, `doc/Terminology.md` and the `BoundaryDiscretizer3D` row of the CLAUDE.md Key Modules table (it says "samples corners, edges and surfaces"). Check: criteria 3 and 9. Offer a commit.
6. Review: `/review-code` and `/code-review`, then the full criteria list, then a PR that carries the torus finding from step 2.

## 10. As built

The implementation added two behaviour steps between A and B, and a review step after C:

1. **Step A2, default sizes from the model's bounding box.** `ProtectingBallPlacer::defaultMinimumSize` took 1e-3 of the box around the discretization points. Without seeds that box can be far smaller than the model, and on the one-segment torus it was a single point, so the feature width was 0 and `NarrowSurfaceFinder` threw. `GeometryCollection3D` now carries the model's box, computed by `TopoDS_ShapeConverter` with `BRepBndLib::AddOptimal`. No golden moved.
2. **Step A3, refuse a closed edge given one segment.** `BoundaryDiscretizer3D` throws for a closed, non-degenerate edge with no interior point. A first attempt, capping `MinimumEdgeLengthEstimator`'s nearest-neighbour distance at the model diagonal, still left the torus empty and was reverted.
3. **Review fixes:** the deleted integral-angle overload (design 3), a throw on an empty bounding box, and comments that still credited the seeds.

Measured results, all in the PR: clip-4 went from 6 to 0 missing faces and its volume meshes. No other example gained a defect. The worst sliver angle after exudation improved on BoxWithHole (2.2° → 5.4°) and ThinCapBoxVolume (6.8° → 11.6°). The torus slowdown comes from the median in `MinimumEdgeLengthEstimator::fromPointSpacing` flipping between the two seam circles' spacings.

Follow-ups: OPE-282 (that median), OPE-283 (clip-4's volume mesh keeps a 0° sliver), OPE-284 (an empty surface mesh reports no defects).
