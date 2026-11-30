# Size surface tessellations by their real extent (OPE-254)

`SurfaceTessellation::build` sizes its sampling grid from the four corners of the parameter rectangle. That estimate collapses on closed surfaces, so a 627-long cylinder band gets 11 samples per direction. Size the grid from the longer of that corner diameter and the surface's longest measured iso-line instead.

## 1. Context

1. On `Flanged_Housing.step`, `face_57` is a full cylinder band: radius 99.8666, u ∈ [0, 2π], height 1.44. Its corners at u = 0 and u = 2π coincide, so `estimateDiameter` returns 1.44. That gives 11 samples per direction against a target cell size of 0.141, and the tessellation is roughly an 11-sided prism. Measured at (90.80, −1.44, 40.35), its crossing sits 0.507 inside the true surface.
2. `SurfaceDelaunayRefiner` inserts points taken from that tessellation as `face_57` points. They land on the plane `face_63`, the facets there fail the shape criterion, and refinement runs away: the bad count bottoms out at 3,576 after 40k insertions and reaches 233,770 by 1M. No warning fires, because the computed count is small rather than capped.
3. The same corner estimate undersizes any closed or strongly curved surface. A torus, for example, whose four corners all coincide, falls back to 1.0.

## 2. Goal

1. Each tessellation is sampled for the larger of its corner diameter and its longest iso-line, so a closed band is sampled for its circumference.
2. A surface whose corner diameter already dominates keeps exactly its current sampling.
3. On Flanged_Housing, `face_57`'s tessellation lies within the sample-cap sag of the true surface (about 0.003), and the runaway on `face_63` no longer happens.

## 3. Non-goals

1. Separate sample counts for u and v. One count is still shared by both directions.
2. Changing `MAXIMUM_SAMPLES_PER_DIRECTION` (400). `face_57` will hit it, with the existing warning.
3. The periodicity tolerance in `detectPeriodicity`. It stays tied to the corner diameter.
4. `WeightedDualRestriction`'s acceptance rules: `isWithinTrimmedPatch` not checking a point's distance from the surface, and `refineAlongDualSegment` falling back to the tessellation crossing. These were the secondary fix direction in OPE-254.
5. Making Flanged_Housing converge overall, if anything else stands in the way.

## 4. Current state

1. `src/Meshing/Core/3D/General/SurfaceTessellation.cpp`, inside `SurfaceTessellation::build(surface, targetCellSize)`:
   1. `estimateDiameter(surface, bounds)` is the largest distance between the four corners of `getParameterBounds()`, with 1.0 when that is zero.
   2. `samplesPerDirectionFor(diameter, targetCellSize)` returns `clamp(ceil(diameter / target), 2, 400)` and warns when the cap binds. The warning reports `diameter / 400` as the cell size.
   3. `detectPeriodicity(surface, bounds, diameter)` uses a tolerance of `1e-6 × diameter`.
   4. `sampledDirection(...)` uses the same `samplesPerDirection` for u and v.
2. The only caller is `WeightedDualRestriction`'s constructor (`src/Meshing/Core/3D/RCDT/WeightedDualRestriction.cpp`), once per surface, with `cellSize_ = minimumEdgeLength * 0.5`.
3. Tests live in `tests/Meshing/Core/test_SurfaceTessellation.cpp`: 13 tests, the mocks `MockPlanarSurface`, `MockPlanarSurfaceWithHole` and `MockSpikeSurface`, and the two spike-resolution tests `Crosses_CoarseTargetCellSizeMissesNarrowSpike` and `Crosses_FineTargetCellSizeFindsNarrowSpike`.
4. The comment above `estimateDiameter` points at `computeSurfaceDiameter()` in `SurfaceProjector.cpp`, which no longer exists.

## 5. Design

1. A new file-local `double estimateExtent(const Geometry3D::ISurface3D& surface, const Common::BoundingBox2D& bounds, double cornerDiameter)` returns `max(cornerDiameter, longestIsoLine)`.
   1. `longestIsoLine` is the largest chord-polyline length over `ISO_LINES_PER_DIRECTION = 5` u-lines and 5 v-lines.
   2. The lines sit at the other parameter's fractions `(i + 0.5) / 5`. Interior fractions avoid degenerate pole edges, as `detectPeriodicity` already probes at the midpoint.
   3. Each line has `ISO_LINE_SEGMENTS = 64` segments spanning the full parameter interval.
2. `build` computes `diameter = estimateDiameter(...)` once. It passes `estimateExtent(surface, bounds, diameter)` to `samplesPerDirectionFor`, and the unchanged `diameter` to `detectPeriodicity`. Rename `samplesPerDirectionFor`'s parameter to `extent`, so the cap warning reports `extent / 400`.
3. Invariants:
   1. The extent is never below the corner diameter, so no surface's sample count decreases. This is goal 2.
   2. The periodicity tolerance is unchanged.
   3. The cost is 650 `getPoint` calls per surface, independent of the target cell size.
4. A chord polyline underestimates the true length. At 64 segments the error on a full circle is below 0.05%, which is negligible for a sample count.
5. Fix the stale `computeSurfaceDiameter` reference in the comment.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` builds with no new warnings in the touched files.
2. New test `SurfaceTessellationTest.ClosedBandIsSampledForItsCircumference`. It uses a new mock `MockCylinderBand`: radius 100, u ∈ [0, 2π], v ∈ [0, 1.44], trimmed to its bounds. Build the tessellation with target 0.141, then probe radial segments from r = 99 to r = 101 at 8 angles and at v = 0.72. Every crossing must lie at a radius within 0.01 of 100. It fails before step 2 (11 samples per direction) and passes after.
3. `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure`: all tests pass, including both spike tests.
4. `TIER=full ./scripts/refactor-check.sh`: report every moved model with its surfaces' old and new sample counts. `--accept` each one only after approval.
5. `time TIER=full ./scripts/refactor-check.sh`, `time ./build-release/src/Examples/3D/Surface/SaddleSurfaceMesh` and `time ./build-release/src/Examples/3D/Surface/TorusSurfaceMesh`, before and after. Any of them above 1.25× its baseline is reported before going further.
6. `./build-release/src/Examples/3D/Surface/MeshStepFile3DSurface src/Examples/3D/STEP/Flanged_Housing.step` exits 0. Record in OPE-254 its `SurfaceDelaunayRefiner` summary line (insertions, still bad, dropped) and its boundary-defect line, against the baseline of 50,000 / 5,553 / 24 and 4,074 missing / 3,750 mismatch.
7. `./scripts/check-docs.sh` and `./scripts/check-layers.sh` pass.
8. `ctest --test-dir build/tests -j$(nproc) --output-on-failure`: all tests pass.

## 7. Assumptions

1. One count is shared by both directions (your choice), so a long, thin band gets 400 × 400 samples where 400 × 11 would do. Memory is bounded by the existing cap.
2. 5 iso-lines per direction and 64 segments per line are my numbers. They are enough for the circular bands measured here. A surface whose extreme curvature lies between the sampled lines could still be underestimated, though never below today's estimate.
3. Iso-lines span the full parameter rectangle, as the sampling grid does, and ignore the trim.
4. The periodicity tolerance stays on the corner diameter, so this change is not also a tolerance change (non-goal 3).
5. The spike tests keep passing. `Crosses_CoarseTargetCellSizeMissesNarrowSpike` may now see a larger extent if an iso-line hits the spike, but the count stays coarse (about 6 samples at target 5), far wider than the 0.1 spike. If it fails, stop and report rather than retune the test.
6. Goldens are expected to move for curved and closed models, likely the cylinder, torus, saddle and hex nut examples. This is a behaviour change, not a refactor, so `refactor-check` serves only as the inventory for approval.
7. The 1.25× bound applies per model and is measured on the Release build for the examples, and on the Debug build for the golden tier, which is what the script uses.
8. Per `CLAUDE.md`: no commits, and a branch only if you ask. The work starts from `main` after PR #81 is merged, because Flanged_Housing needs the OPE-251 fix to get this far.

## 8. Open questions

1. Decided: a separate ticket covers acceptance in `WeightedDualRestriction` (non-goal 4). It is filed after this lands, once Flanged_Housing has been re-measured, because a correct tessellation may make the fallback path rare enough that it no longer matters.
2. Decided: whether the next ticket starts from the surfaces that hit the 400 cap is settled after reading the measurement in 6.6. With the corner bug fixed, the cap warnings are the remaining known source of tessellation error.

## 9. Implementation steps

1. Baselines, no code changes: record the `time` figures for 6.5 and the Flanged_Housing figures for 6.6 on current `main`. Check: the numbers are written down.
2. Add `MockCylinderBand` and the test from 6.2, and see it fail. Then add `estimateExtent`, wire it into `build`, rename the parameter and fix the comment. Check: 6.1, 6.2 and 6.3.
3. Golden inventory per 6.4, and the timing per 6.5. Check: you approve each model before any `--accept`.
4. Flanged_Housing measurement per 6.6, recorded in OPE-254. Check: the numbers are in the ticket.
5. Follow-up tickets (open questions 1 and 2): file the `WeightedDualRestriction` acceptance ticket with the re-measured Flanged_Housing figures. If refinement still does not converge, report whether the cap-limited surfaces are where it fails. Check: the ticket exists, and the convergence result is stated in OPE-254.
6. Final checks 6.7 and 6.8.
