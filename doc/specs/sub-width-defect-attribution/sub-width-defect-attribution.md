# Attribute boundary defects to features below the minimum feature width (OPE-278)

Mark each boundary defect that sits on a protecting ball the surface cap held at the floor, so a caller can tell "the mesh does not resolve a feature narrower than the width you asked for" from a mesher failure. Meshes do not change; only the report and its log line do.

**Implemented 2026-12-21 (OPE-278).** Criteria 1–8 met with the predicted counts. Where the code differs from the design below, after review:

1. The concept is named `flooredBySurfaceCap` (`ProtectingBalls`) and `nodesBelowMinimumFeatureWidth` (`toReport`), not `heldBySurfaceFloor`.
2. The flag is recorded in `markBallsAtSurfaceCap()` (was `countBallsAtCap()`), from the distance query it already made, so no ball pays a second query; `isHeldBySurfaceFloor()` does not exist.
3. The shape builder is `ExampleShapes3D::buildZFoldPrism()`; the reporter test is `FlagsDefectsTouchingANodeBelowMinimumFeatureWidth`; the placer tests are `ZFoldCurvesAreFlooredBySurfaceCap` and `PlainBoxHasNoBallFlooredBySurfaceCap`.
4. The example line is printed by `BoundaryDefectPrinter::printDefectCount`, and only shows the flagged count when it is above 0.
5. `RCDTMesherZFoldTest` takes 6.2 s in Debug, so it carries the `slow` label (assumption 6).

## 1. Context

1. clip-4's face_17 wing is a 0.0132 strip folded at 17.5° between two parallel faces 0.004 apart, narrower than the 0.0273 ball floor. The mesh irons the Z into a step within 0.004 of the CAD, and every fold-curve edge is reported as a surface mismatch (114). The wing's corner, 0.004 off face_5, also leaves 6 excess faces on edge_61/63.
2. Resolving the fold was measured and dropped: CGAL's adjacency check runs away while the floor is above the gap, and floors below it crash (OPE-279). Option 3 was chosen: accept the step and attribute the defects. Illustrated: https://claude.ai/artifact/6DXnZUNZKyBSys2Z3abGNX

## 2. Goal

1. `BoundaryDefect3D::belowMinimumFeatureWidth` is true exactly when either node of the defect's edge is a protecting ball whose surface cap fell below the floor: `NonIncidentSurfaceDistance::distance(point, cornerIds) / SURFACE_DISTANCE_DIVISOR < minimumSize`.
2. On clip-4 (default settings), 120 defects are flagged (114 mismatches + 6 excess faces), and 10 are not (6 missing faces at z ≈ 1.2, 4 mismatches at (±1.25, 1.243, 18.57)).
3. Meshes, goldens and `meshVolume()`'s refusal are unchanged.

## 3. Non-goals

1. Changing placement, restriction, refinement or the audit.
2. Exempting flagged missing faces from `meshVolume()`'s refusal: a hole breaks the flood fill whatever caused it.
3. Balls repair stopped at the floor (`Ball::atMinimumSize`, curve against curve, OPE-249). They are unmeasured.
4. The 4 top-corner mismatches (OPE-280) and the 6 missing faces on clip-4, and the OPE-279 crash.
5. Splitting `BoundaryDefectPrinter::printCompositeDefectCounts` by the flag.
6. Committing `clip-4.stp`.

## 4. Current state

1. `ProtectingBallPlacer::place()` (`src/Meshing/Core/3D/RCDT/ProtectingBallPlacer.{h,cpp}`) returns `std::unordered_map<std::size_t, double>`, the weights by discretization index, built in the file-local `rebuild()`. File-local `capAt()` compares `distance / SURFACE_DISTANCE_DIVISOR` (2.0) with `SurfaceCap::floor` (= `minimumSize`) and warns when it floors. `countBallsAtCap()` calls `capAt()` on every final ball, so the warnings list every floored ball.
2. `RCDTMesher.cpp`, file-local `buildInitialTriangulation()`, passes the weights to `Delaunay3D::triangulate`, whose result has `pointIndexToNodeIdMap`. `meshSurface()` calls `BoundaryDefectReporter::toReport` once; `meshVolume()` calls it twice, before refusing and after renumbering.
3. `BoundaryDefectReporter::toReport(defects, meshData, renumbering)` builds `BoundaryDefect3D` (`src/Meshing/Data/3D/BoundaryDefectReport3D.h`); `logSummary()` writes one warning with the counts per kind.
4. Callers of `place()`: `RCDTMesher.cpp` and 4 in `tests/Meshing/Core/test_ProtectingBallPlacer.cpp`. Report readers: `SurfaceMeshExample.cpp`, `BoundaryDefectPrinter.cpp`, the STEP examples, `SaddleSurfaceMesh.cc` and tests (`test_BoundaryDefectReporter.cpp`, `test_RCDTMesherBox.cpp`, `test_RCDTMesherOffsetCylinders.cpp`, `test_RCDTMesherSteppedCylinder.cpp`). The goldens hold no defect data.

## 5. Design

1. `ProtectingBallPlacer.h`: `struct ProtectingBalls { std::unordered_map<std::size_t, double> weights; std::unordered_set<std::size_t> heldBySurfaceFloor; };`, which `place()` returns. `rebuild()` fills both from one file-local `isHeldBySurfaceFloor(const SurfaceCap&, const Point3D&, const std::vector<std::string>& cornerIds)`, which `capAt()` also uses for its branch. Corner balls use `{cornerId}`, curve balls `curve.cornerIds`, as `countBallsAtCap()` does.
2. `buildInitialTriangulation()` returns `std::unordered_set<NodeId>` mapped through `pointIndexToNodeIdMap`. Node ids never change after insertion, so the set stays valid through refinement and exudation.
3. `toReport(defects, meshData, heldBySurfaceFloor, renumbering)` sets the flag when either node of `defect.edge` is in the set. The test is on the working-mesh ids, before renumbering.
4. `BoundaryDefect3D` gains `bool belowMinimumFeatureWidth = false;`, documented as "an edge node is a protecting ball the surface cap held at the floor: a feature narrower than the minimum feature width". `NarrowSurface3D`'s comment points to the flag.
5. `logSummary` appends ", N at features below the minimum feature width" when N > 0. `SurfaceMeshExample::meshAndExport` prints `Boundary defects: T (N below the minimum feature width)`.
6. `ExampleShapes3D::zFoldPrism()`: the profile (0,−5), (0,0), (s·sin 17.5°, −s·cos 17.5°), (s·sin 17.5°, 5), (1,5), (1,−5) in the y-z plane, s = 0.0132, extruded 2 along x. It is meshed by the new example `src/Examples/3D/Surface/ZFoldSurface.cc` and by the test, both with `minimumFeatureWidth = 0.0573` (clip-4's).

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` succeeds; `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure` passes.
2. New test `RCDTMesherZFoldTest.FlagsEveryFoldDefectBelowMinimumFeatureWidth`: the Z-fold surface mesh reports at least one defect, and every defect has `belowMinimumFeatureWidth == true`.
3. New test `BoundaryDefectReporterTest.FlagsDefectsWithANodeHeldBySurfaceFloor`, on the `OpenSquare` fixture with `n0` held: exactly the 2 defects touching `n0` are flagged.
4. New test `ProtectingBallPlacerTest` case: a box with a curve 0.004 from a face it shares no corner with (built like the Z-fold) puts that curve's ball indices in `heldBySurfaceFloor`; a plain box has an empty set.
5. `./scripts/refactor-check.sh` and `TIER=full ./scripts/refactor-check.sh` report no golden change.
6. `build-release/src/Examples/3D/Surface/MeshStepFile3DSurface src/Examples/3D/STEP/clip-4.stp` logs "6 missing face, 6 excess face, 118 surface mismatch, 120 at features below the minimum feature width" (only where the untracked file is present).
7. `./build/src/Examples/3D/Surface/ZFoldSurface` prints `Boundary defects: 104 (104 below the minimum feature width)`.
8. `./scripts/check-docs.sh` passes with `ZFoldSurface` in CLAUDE.md's Examples list.

## 7. Assumptions

1. "One of its edge's nodes" is the rule. Measured on clip-4 and the Z-fold, every flagged defect has both nodes held, so "both" would flag the same set.
2. The predicted counts (120/10 on clip-4, 104 on the Z-fold) come from matching defect endpoints to the placer's floor warnings on 2026-12-14. Criterion 6/7 numbers are that prediction; a difference means stop and report.
3. One extra `NonIncidentSurfaceDistance::distance` call per final ball costs too little to measure. `countBallsAtCap()` already makes one per ball.
4. The flag field name `belowMinimumFeatureWidth`, the log wording and the example line are mine.
5. The Z-fold shape goes into `ExampleShapes3D`, and the test target links `ExampleShapes`, rather than duplicating the profile in the test.
6. The Z-fold test is fast enough for the fast tier (0.4 s Release; Debug not measured). If it exceeds ~5 s Debug it gets the `slow` label.
7. `ZFoldSurface` is not added to a golden tier: the guard is the test, and its mesh is a known-defective one.
8. The STEP examples print nothing new; the log line carries the count for them.

## 8. Open questions

None left. Decided 2026-12-21:

1. OPE-278 closes once this lands; the 4 top-corner mismatches are filed as OPE-280, as they have no held ball nearby.
2. `BoundaryDefectPrinter::printCompositeDefectCounts` does not split by the flag; no caller needs it.

## 9. Implementation steps

1. `ProtectingBallPlacer` returns `ProtectingBalls`; update the 4 test callers and `RCDTMesher`. Check: build, fast tests, `refactor-check.sh` unchanged. Add criterion 4's test.
2. `buildInitialTriangulation()` returns the held node set; `toReport` takes it and sets the flag; `BoundaryDefect3D` gains the field. Check: criterion 3's test, fast tests, goldens unchanged.
3. `logSummary` and `SurfaceMeshExample` print the count. Check: criterion 6 on clip-4.
4. `ExampleShapes3D::zFoldPrism()`, the `ZFoldSurface` example, CLAUDE.md Examples entry, and `RCDTMesherZFoldTest`. Check: criteria 2, 7, 8.
5. Docs: `doc/RCDT_Current.md` (boundary audit item) and `doc/RCDT_Techniques.md` (minimum size) mention the flag. Check: criteria 1 and 5, full tier, full ctest.
