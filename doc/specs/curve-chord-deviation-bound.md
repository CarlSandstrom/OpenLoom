# Bound curve segments by the chord tolerance (OPE-255)

Port CGAL's `approx_is_too_large` into `ProtectingBallPlacer`'s repair loop. A pair of neighbouring balls whose chord strays from the curve by more than `chordDeviationTolerance` is shrunk and repopulated like an intersecting pair, so the final curve segments obey the same tolerance as the surface beside them.

Explainer (true-scale drawing of the problem): https://claude.ai/artifact/81cnjN463Voc9GE2P6J1s1

## 1. Context

1. The examples discretize curves with `DiscretizationSettings3D(nullopt, π/8, 2)`. A π/8 span of an arc of radius R sags about 0.0192·R, which is 1.25 at R = 65, against the surface's `chordDeviationTolerance` of 0.1. Facets touching a protecting ball are exempt from the facet criteria (`ProtectionExemption`), so the surface cannot pull such a curve finer.
2. Measured on Flanged_Housing (Release, `main` at 23fc5dc): 7,930 curve segments, 386 with L/s > 2, 109 with L/s > 3, max 5.51. Of the 386, 332 lie on curved creases.
3. The first attempt, a chord criterion in `BoundaryDiscretizer3D`'s walk, was measured and reverted:
   1. Max L/s only fell to 4.61, with 299 segments still over 2.
   2. The placer uses the spacing as a ball's *radius* and spaces neighbours `NEIGHBOUR_SPACING_FACTOR` = 1.8 radii apart, so the final segments come out about 1.8× the spacing (SteppedCylinder, R = 10: spacing 2.83, segments up to 5.0).
   3. It also moved SaddleSurfaceMesh without changing a single ball, because `MinimumEdgeLengthEstimator::fromPointSpacing` reads the discretization's points.
4. CGAL does not size for the distance bound. It checks it in `refine_balls` (`Mesh_3/Protect_edges_sizing_field.h`: `approx_is_too_large`, called beside `non_adjacent_but_intersect`). For a neighbour pair (a, b), it compares the chord midpoint with the curve point at their geodesic midpoint. If they are more than `edge_distance` apart, both radii go to min(r, |ab| / 2.1) under the same `minimal_size` rule as intersecting pairs, and `check_and_repopulate_edges` fills the gap.
5. `Flanged_Housing.step` is an open shell: one face is missing, and its loop (`edge_4`, `edge_6`, `edge_214`, `edge_217`) gives 12 open edges. Defects there are CAD defects.

## 2. Goal

1. After `place()`, every pair of neighbouring protected points on a curve (corners included) has chord midpoint within `chordDeviationTolerance` of the curve point at their mid-arc, unless one of the two balls is at the minimum size.
2. `RCDTMesher` passes `SurfaceMesh3DQualitySettings::chordDeviationTolerance`, so the curve and the surface share one number. A tolerance of 0 disables the check.
3. On Flanged_Housing no curve segment exceeds 2× the surface beside it. Open edges are measured and reported separately.

## 3. Non-goals

1. `BoundaryDiscretizer3D`, the size function (`sizeAt`) and `NEIGHBOUR_SPACING_FACTOR`.
2. `MinimumEdgeLengthEstimator`, the size floor.
3. `ProtectionExemption` and the facet criteria.
4. Straight creases beside a curved surface (θ = 0, so the check cannot fire). They are reported and become a separate ticket if they remain.
5. Fixing the Flanged_Housing boundary defects (OPE-257).

## 4. Current state

1. `src/Meshing/Core/3D/RCDT/ProtectingBallPlacer.{h,cpp}`:
   1. `ProtectingBallPlacer::place(discretization, topology, geometry)` builds the `Curve`s, places corners (`placeCorners`) and balls (`insertBalls`), then calls `repairBalls`.
   2. `repairBalls` loops up to `MAXIMUM_REPAIR_ROUNDS` (29). Each round calls `shrinkIntersectingBalls(balls, neighbours, minimumSize)` and then `repopulate` per curve, and it stops when neither changes anything.
   3. `shrinkIntersectingBalls` computes, against the radii at the start of the round, `newRadius` (the neighbour-hide rule) and `nonNeighbourTarget` (distance / `DISTANCE_DIVISOR`). A target below `minimumSize` sets the radius to exactly `minimumSize` and marks `atMinimumSize`, which freezes the ball against later targets.
   4. `repopulate` refills between neighbours whose arc gap exceeds the sum of their radii. `withCorners` gives a curve's balls end to end, with `cornerBall` setting each corner's arc to 0 or the curve's length.
   5. `pointAt(curve, arc)` evaluates the curve. `BallEntry` / `ballKey` / `collectBalls` / `neighbourKeys` index balls across curves and corners.
2. `src/Meshing/Core/3D/RCDT/RCDTMesher.cpp`, `buildAmbientTriangulation(context, discretizationResult, geometry, topology)`, is the only production caller of `place()`. It is a file-local free function called from `RCDTMesher::buildInitialTriangulation`, where `qualitySettings_` is available.
3. `tests/Meshing/Core/test_ProtectingBallPlacer.cpp` has `protect()` and `expectCgalProtectionConditions(protection, minimumSize)`, and 7 tests, one of them slow (Flanged_Housing).

## 5. Design

1. Signature: `place(discretization, topology, geometry, double chordDeviationTolerance = 0.0)`. 0 means off, so the existing test calls keep their meaning.
2. New file-local `std::vector<double> approximationTargets(const std::vector<BallEntry>& balls, const std::vector<Curve>& curves, const std::vector<CurveEnds>& ends, double chordDeviationTolerance)`:
   1. It returns, per entry of `balls`, the smallest |ab| / `DISTANCE_DIVISOR` over the curve-neighbour pairs that ball belongs to whose chord is too far from the curve, and +∞ elsewhere.
   2. Per curve, walk the chain start corner → interior balls → end corner, with arcs 0, `ball.arc`, length.
   3. A pair is too far when |(a + b)/2 − pointAt(curve, (arcA + arcB)/2)| > tolerance. Here a and b are the balls' own points, so a corner sitting off its curve's end (OPE-250) is measured where it really is, as CGAL measures vertex points.
   4. With a tolerance of 0 or less, every target is +∞.
3. `shrinkIntersectingBalls` gains a `const std::vector<double>& approximationTarget` and starts its per-ball shrink target from it rather than from +∞. Rename `nonNeighbourTarget` to `shrinkTarget`, since it now carries both conditions. The minimum-size rule then covers both conditions unchanged, as in CGAL, where both feed one `new_sizes` map.
4. `repairBalls` takes the tolerance and computes `approximationTargets` each round after `collectBalls`, so a repopulated pair is checked again in the next round.
5. `RCDTMesher`: `buildAmbientTriangulation` gains a `double chordDeviationTolerance` parameter, passed from `buildInitialTriangulation` as `qualitySettings_.chordDeviationTolerance`.
6. Invariants:
   1. Straight curves never trigger the check (their chord midpoint lies on the curve).
   2. Repair still settles. A shrink target below the minimum size freezes the ball, so each pair can trigger only finitely often.
   3. The three CGAL conditions still hold.
7. Documentation: the class comment in `ProtectingBallPlacer.h` gains an "Approximation (CGAL's edge_distance)" bullet. `doc/RCDT_Techniques.md` and `doc/RCDT_Current.md` get a line where they describe protection and repair.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` builds with no new warnings in the touched files.
2. New test `ProtectingBallPlacerTest.LargeArcSegmentsStayWithinChordTolerance`. Protect `BRepPrimAPI_MakeCylinder(65, 10)` with `(nullopt, π/8, 2)` and tolerance 0.1. For every consecutive pair on each circle's chain, the sag R − √(R² − (c/2)²) must be ≤ 0.1, and `expectCgalProtectionConditions` must pass. It fails before step 2 of the implementation.
3. New test `ProtectingBallPlacerTest.WithoutChordToleranceLargeArcSegmentsSagFurther`: the same shape at tolerance 0 has at least one pair sagging more than 0.1. This shows the model actually exercises the bound.
4. `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure`: all pass.
5. `TIER=full ./scripts/refactor-check.sh`: report every moved model, with curve point counts and triangle-angle stats (min, 5th percentile, crease 5th percentile) before and after. `--accept` waits for approval.
6. `MeshStepFile3DSurface Flanged_Housing.step` (Release), timed after against the 524.5 s baseline (that run overlapped Debug builds): above 1.5× means stop and report. Record in OPE-255 the `ProtectingBallPlacer` line, the `SurfaceDelaunayRefiner` summary and the defect line (baseline: 8,445 curve points, 4 rounds; 24,643 insertions; 230 missing, 2,307 mismatch).
7. L/s with the scratchpad scripts (`curve_ratio.py`, `classify.py`): curve segments max L/s ≤ 2. Report open edges, and straight versus curved residues, separately.
8. `./scripts/check-docs.sh` and `./scripts/check-layers.sh` pass.
9. `ctest --test-dir build/tests -j$(nproc) --output-on-failure`: all pass, including the slow Flanged_Housing protection test.

## 7. Assumptions

1. The check uses the balls' own points and the mid-arc point (CGAL's geodesic midpoint). For a circle that equals the true sag.
2. The shrink goes to |ab| / 2.1, CGAL's `distance_divisor`, the same divisor as for intersecting pairs.
3. Balls frozen at the minimum size are exempt, so a segment between two such balls may exceed the tolerance. This is CGAL's behaviour.
4. The tolerance defaults to 0 in `place()`, so the existing placer tests are unchanged. Only `RCDTMesher` and the new tests enable it.
5. Every model meshed through `RCDTMesher` gets the check at its quality tolerance, so any golden whose final curve segments sag past it will move. A model can opt out only by setting the tolerance to 0, which also disables the facet chord criterion.
6. The check runs every round over every curve, at the cost of one curve evaluation per neighbour pair. On Flanged_Housing that is about 8.7k evaluations per round, small next to the O(N²) intersection pass.
7. Measurement scripts stay in the scratchpad. Results go into OPE-255.
8. Work happens on branch `ope-255`. Nothing is committed without your request.

## 8. Open questions

1. Decided: L/s > 2 residues on straight creases become a new ticket.
2. Decided: worse defect counts block only if missing faces rise, excluding the missing face's loop and `face_1` / `face_83`.

## 9. Implementation steps

1. Add both tests and the `place()` parameter (wired through nothing yet). See 6.2 fail and 6.3 pass.
2. Add `approximationTargets`, feed it into `shrinkIntersectingBalls` and `repairBalls`, and do the rename. Check: 6.1 through 6.4.
3. Pass the tolerance from `RCDTMesher`. Check: 6.4 and 6.5, with moved goldens reported.
4. Flanged_Housing: 6.6 and 6.7, recorded in OPE-255.
5. Documentation (5.7), then 6.8 and 6.9.
