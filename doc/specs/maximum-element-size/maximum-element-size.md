# Maximum element size (OPE-289)

Add an optional maximum element size to the 3D mesher that bounds curve segments, surface triangles and tetrahedra. Expose it, the chord tolerance and the insertion cap as command-line options of the STEP examples.

## 1. Context

Refinement checks only shape and chord deviation on surfaces, and the radius-edge ratio in the volume, so a caller cannot ask for a finer mesh. The chord tolerance is settable in code but not from the STEP examples, and its default is 0.1 model units whatever the part's size. This is step 2 of the usable-mesher plan.

## 2. Goal

1. With `maximumElementSize = h` set, every protecting ball has radius at most h/2, except at G1-tangent corners. Every refined restricted facet and inside tetrahedron has weighted radius at most h/2, except those refinement could not split, which are counted in the log.
2. Before smoothing, that gives: edges between unweighted nodes ≤ h, between an unweighted node and a ball centre ≤ 1.21h, between two non-neighbouring ball centres ≤ 1.42h, and curve segments ≤ h.
3. With it unset, output is byte-identical.

## 3. Non-goals

1. Scaling the default chord tolerance with the model (a separate step; it moves goldens).
2. Making meshes coarser than the shape, chord and discretization rules give. `h` only adds points.
3. A size that varies in space, or per face; any link to `SizingField3D`.
4. Speeding up `Delaunay3D` or ball placement (OPE-293, OPE-294, OPE-252).
5. Any 2D change.

## 4. Current state

Paths are under `src/Meshing/Core/3D/RCDT/` unless given.

1. `src/Meshing/Data/3D/SurfaceMesh3DQualitySettings.h`: `chordDeviationTolerance`, `minimumEdgeLength`, `minimumFeatureWidth`, `maxRefinementIterations` (50,000).
2. `ProtectingBallPlacer.cpp`: radii come from `sizeAt`, `spacedBalls` and `placeCorners`; `repairBalls` only shrinks them, or sets them to the minimum size. `repopulate` fills any gap wider than the sum of two neighbouring radii. `tangentCornerFloor` enlarges G1-tangent corners (OPE-218).
3. `SurfaceFacetCriteria::findBadness`: criteria in order shape, distance, same patch. `SurfaceDelaunayRefiner::findEncroachedFacet` already computes a facet's weighted squared radius, `|surfaceCenter - vertex|² - weight`.
4. `TetrahedronDelaunayRefiner::refineRound` sorts bad tetrahedra by `squaredRadiusEdgeRatio`, worst first.
5. `RCDTMesher.cpp`: `resolveMinimumEdgeLength` sizes the surface tessellation (cells of half of it); `resolveMinimumSizes` gives the ball floor; `refineSurface` and `refineVolume` run refinement. Reaching the insertion cap only logs a warning.
6. `src/Examples/3D/MeshingOptions.{h,cpp}`: parses `--composite` and `--minimum-feature-width`. `MeshStepFile3DSurface`, `MeshStepFile3DVolume` and `SteppedCylinderSurfaceMesh` each copy the width into the quality settings.
7. Existing bug: the settings header says a chord tolerance of 0 disables the check. `SurfaceFacetCriteria` honours that, but `ProtectingBallPlacer` flags every curved pair and shrinks it to the minimum size.

## 5. Design

1. **Settings.** Add `std::optional<double> maximumElementSize` to `SurfaceMesh3DQualitySettings`. The `RCDTMesher` constructor validates it with `requirePositiveIfSet`.
2. **Conflict with the ball floor.** `prepareBoundary` throws a `MeshException` before discretizing when h/2 is below `resolveMinimumSizes(...).ballSize`. The message states both values.
3. **Curves.** Replace the last two parameters of `ProtectingBallPlacer::place` with a struct:
   ```cpp
   struct ProtectingBallBounds
   {
       double minimumSize;
       double chordDeviationTolerance = std::numeric_limits<double>::infinity();
       double maximumRadius = std::numeric_limits<double>::infinity();
   };
   ```
   1. `RCDTMesher` sets `maximumRadius` to h/2.
   2. `sizeAt` and `spacedBalls` take the minimum with it, as does `cornerSize` in `placeCorners` *before* `tangentCornerFloor` is applied. A tangent corner therefore keeps its floor; every other ball obeys the cap.
   3. Neighbours are at most the sum of their radii apart along the curve, hence segments ≤ h. Do not cap the discretization instead: OPE-255 measured final segments at about 1.8 times its spacing.
   4. Log the number of curve segments longer than 2 × `maximumRadius`.
4. **Facets.** Add a size criterion between shape and distance (CGAL's order): bad when the weighted squared radius exceeds h²/4, with quality `bound² / radius²`. There is no protection exemption.
   1. CGAL compares the *unweighted* radius and exempts small facets beside balls. With balls of radius h/2, the unweighted test would flag nearly every facet touching a curve.
   2. The weighted test terminates: each inserted point is outside every ball and more than h/2 from every unweighted node.
   3. Put the weighted squared radius of a facet in one shared function, used here and by `findEncroachedFacet`.
5. **Tetrahedra.** Split `squaredRadiusEdgeRatio` so it yields the squared weighted radius and the squared shortest edge. A tetrahedron is also bad when its squared radius exceeds h²/4. Process ratio failures first in today's order, then size-only failures, largest radius first. Unset, the order is exactly today's.
6. **Tessellation.** When h is set and `minimumEdgeLength` is not, use `min(derived value, h / 10)`, so cells stay finer than the facets being classified. An explicit `minimumEdgeLength` is left alone.
7. **Insertion cap.** With h set, `refineSurface` and `refineVolume` throw a `MeshException` naming the cap and h when refinement stopped at the cap with a facet or inside tetrahedron still waiting to be refined that is larger than h allows, before sliver exudation. Otherwise: the warning, as today.
8. **Chord tolerance of 0.** `RCDTMesher` passes infinity to the placer when the tolerance is 0. Its constructor refuses a negative or non-finite tolerance.
9. **Options.** Add `--maximum-element-size <size>`, `--chord-tolerance <distance>` and `--maximum-insertions <count>`. Add `MeshingOptions::qualitySettings() const`, returning settings with the given options applied, and use it in all three examples in place of the copied assignment.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc) && TIER=full ./scripts/refactor-check.sh`: no golden changes, after every step.
2. `ctest --test-dir build/tests -j$(nproc) --output-on-failure`: all pass.
3. New `ProtectingBallPlacerTest.MaximumRadiusBoundsSegments` (box 10×10×10, `maximumRadius` 0.5): every radius ≤ 0.5, every segment ≤ 1.0, and `expectCgalProtectionConditions` holds.
4. New `ProtectingBallPlacerTest.MaximumRadiusKeepsTangentCornersWide` (the prism of `ChordCheckKeepsTangentCornersWide`): no ball is at the minimum size.
5. New `SurfaceDelaunayRefinerTest` case on the sampled sphere with a size set: `getDroppedCount()` is 0 and every restricted facet's circumradius is ≤ h/2 (no node there is weighted).
6. New `RCDTMesherMaximumElementSizeTest` (box 10×10×10, h = 2): `meshSurface()` and `meshVolume()` succeed with no boundary defects, and no output edge exceeds 1.5h.
7. In the same file, each of these throws `MeshException`: h of 0, negative, infinite or NaN; h/2 below the ball floor; h = 2 with `maxRefinementIterations = 1`; a chord tolerance of -1. The last-but-one without h does not throw from `meshSurface()`.
8. New `RCDTMesherSettingsTest.ZeroChordToleranceDisablesTheCheck` (cylinder): the same number of curve nodes as with a tolerance of 1e6.
9. New `MeshingOptionsTest`: the three options parse; a missing or non-numeric value, or a fractional or negative count, gives `nullopt`; with no options, `qualitySettings()` equals the defaults.
10. `cmake --build build-release -j$(nproc)`, then `MeshStepFile3DVolume src/Examples/3D/STEP/PartDesignExample-Body.step --maximum-element-size 5`: exits 0 with more than the 2,483 nodes it gives without the option.

## 7. Assumptions

1. The weighted radius is the right measure, departing from CGAL (design 4).
2. One size covers curves, surfaces and volume; there are no separate settings.
3. The derived tessellation floor is capped at h/10. The 10 matches `MINIMUM_EDGE_LENGTH_DIVISOR`; it was not measured for this use. The 400-sample cap per direction still applies, so a very small h on a large face can exceed it (it warns).
4. The passes after refinement (exudation, smoothing, perturbation, swapping) do not check h. The 1.5h in criterion 6 allows for them; it is my estimate, not a measurement.
5. Facets and tetrahedra that refinement cannot split may stay larger than h. The existing "dropped" and "left unrefined" log counts cover them; they do not make meshing fail.
6. Reaching the cap with only shape, chord or ratio failures left is still a warning, h set or not. (Corrected in review: the first version threw whenever the cap was reached.)
7. An h too large to bind changes nothing beyond the h/10 floor, and is not an error.
8. The chord-tolerance-0 fix belongs in this ticket because the new option exposes it. It is its own commit.
9. Refusing a negative chord tolerance is new; today a negative value turns the facet check off.
10. Option names are mine. Invalid numeric ranges are caught by `RCDTMesher`, not by the parser, as for `--minimum-feature-width`.
11. `SteppedCylinderSurfaceMesh` gets the options too, since it shares the parser.
12. Small sizes will be slow, because curve points multiply: OPE-294 records 6.5 min for 2,722 points in `Delaunay3D`. No time limit is set here.

## 8. Open questions

None remain. Decided by the user on 2026-12-27:

1. If criterion 6 finds edges over 1.5h, do not change the later passes: report the measured maximum and file a ticket. They trade edge length for element quality, and changing them would mix two concerns.
2. No sized model joins the goldens in this ticket; the new tests check the property directly. Reconsider when OPE-291 settles which sized runs matter.
3. Over-long segments at tangent corners are logged only, not added to `BoundaryDefectReport3D`: they are intended behaviour, not defects.

## 9. Implementation steps

Each step ends with a build, the fast tests and `./scripts/refactor-check.sh` with no golden change, plus the check named. The work fits one PR.

1. Introduce `ProtectingBallBounds` with the two existing values; pure refactor. Check: existing placer tests.
2. Fix the chord tolerance of 0 and refuse invalid tolerances. Check: criterion 8 and the tolerance case of 7.
3. Add `maximumElementSize`, its validation and the floor conflict. Check: the first two cases of criterion 7.
4. Cap the ball radii and log over-long segments. Check: criteria 3 and 4.
5. Extract the shared facet radius function; pure refactor. Check: existing refiner tests.
6. Add the facet criterion, the tessellation floor and the surface cap failure. Check: criterion 5 and the surface half of 6 and 7.
7. Split the tetrahedron radius measure; pure refactor. Check: full golden tier.
8. Add the tetrahedron criterion and the volume cap failure. Check: the rest of criteria 6 and 7.
9. Add the options and `qualitySettings()`, and link `ExampleSupport3D` into `runTests`. Check: criteria 9 and 10.
10. Update `CLAUDE.md` (options sentence), `doc/RCDT_Current.md`, `doc/RCDT_Techniques.md` and `doc/Meshing_Walkthrough.md`. Check: `./scripts/check-docs.sh`, then criteria 1 and 2 in full.
