# Narrow surfaces: Stage 01

## Metadata

- Status: implemented 2026-12-12, all acceptance criteria met; uncommitted, awaiting review
- Stage: 01 of 03, setting and narrow-surface report
- Created: 2026-12-12 (content from spec A, written 2026-12-09 and edited by the owner)

## Parent Plan

[narrow-surfaces-plan.md](narrow-surfaces-plan.md)

## Stage Goal

1. `SurfaceMesh3DQualitySettings::minimumFeatureWidth` (`std::optional<double>`).
   - Set: the ball floor is `minimumFeatureWidth / DISTANCE_DIVISOR`.
   - Unset: the floor is computed exactly as today, and the width threshold is `DISTANCE_DIVISOR` × that floor.
2. A new `NarrowSurfaceFinder` in `Meshing/Core/3D/General/` measures each surface's width in the topology the mesher uses (composites included) and returns the surfaces narrower than the threshold.
3. `BoundaryDefectReport3D` gains `std::vector<NarrowSurface3D> narrowSurfaces`: surface id, width, and the two points that realise it. `RCDTMesher` fills it, logs one warning per narrow surface, and `getBoundaryDefects()` returns it.
4. Both STEP examples and `SteppedCylinderSurfaceMesh` accept `--minimum-feature-width <w>` and print the narrow surfaces.

Nothing about meshing changes by default.

## Context

1. The defects that remain sit on faces narrower than the protecting balls can resolve:
   - Flanged_Housing: the face_52 strip (0.133 wide) holds 1,283 of 1,515 defects.
   - clip-4: face_17's wings (0.0132 wide, floor 0.0273) hold 124 of 134.
   - SteppedCylinder 10.02: the 0.02 step ring holds all 1,500 missing faces.
2. The floor is `MINIMUM_CAP_FRACTION` (1e-3) × the bounding-box diagonal, set inside `ProtectingBallPlacer::place`. Callers can neither see nor set it. A smaller floor alone made every model worse (clip-4 134 → 604; stepped 1,500 → 5,241).
3. Stage 02 uses this stage's narrow list to build automatic composites. Stage 03 doesn't depend on it.

## Scope

In scope:
- the settings field, the floor wiring and `DISTANCE_DIVISOR` made public;
- `NarrowSurfaceFinder` and its tests;
- `NarrowSurface3D`, the report list and the warnings;
- the example flags and printing;
- docs.

Out of scope:
- changes to restriction (stage 03) or composites (stage 02);
- refusing a mesh because of a narrow surface;
- a narrow region bounded by a single edge;
- the other `ProtectingBallPlacer` constants.

## Assumptions

1. The default threshold is 2.1 × 1e-3 × the diagonal, so goldens don't move.
2. Narrow surfaces go in their own list, not as a fourth `BoundaryDefectKind3D`. The edge kinds carry endpoints and node ids, which a surface doesn't have.
3. Narrow surfaces get a warning only. The defects they cause are already counted, and refused as today.
4. Edge sampling uses the CAD curve, not `DiscretizationResult3D`, whose curve points are spaced far wider than a 0.02 gap.
5. `CORNER_EXCLUSION_FACTOR` = 6 is chosen to agree with the 10° tangent cutoff. It is not measured.
6. The threshold follows the curve balls' `DISTANCE_DIVISOR` (2.1), not `SurfaceCap`'s 2.0. 2.1 gives the larger threshold, so a surface is reported whenever either rule could fail to resolve it.
7. Both long strips and sub-threshold corner wedges (below 9.6°) are reported. Wedges may get separate handling later.

## Current State

1. `ProtectingBallPlacer::place(discretization, topology, geometry, chordDeviationTolerance)` computes `minimumSize` at `ProtectingBallPlacer.cpp:728`. It reaches `SurfaceCap`, `repairBalls` and `shrinkConflictingBalls`. A ball shrinks to distance / `DISTANCE_DIVISOR` (2.1), so faces narrower than 2.1 × floor can't be resolved.
2. `RCDTMesher::buildAmbientTriangulation` passes only `chordDeviationTolerance` through from the settings.
3. `BoundaryDefectReport3D` holds edge defects only.
4. `IEdge3D` offers `getPoint` and `getParameterAtArcLengthFraction` but no projection.
5. `DISTANCE_DIVISOR` (2.1) is a file-local constant in `ProtectingBallPlacer.cpp:27`. `SurfaceCap` uses a second one, `SURFACE_DISTANCE_DIVISOR` (2.0, line 38).
6. A periodic face lists its seam twice among its boundary edges: the original, and a twin with no 3D geometry of its own (`SeamCollection`). The two coincide in 3D.

## Design

1. **Width.** The width of surface S is the minimum distance between two of its boundary edges A ≠ B.
   - Seam twins are mapped to their original edge (`SeamCollection::getOriginalEdgeId`) before pairing, so a seam is never paired with itself and a cylinder doesn't measure 0.
   - Each boundary edge is sampled by arc length at spacing ≤ threshold / 2.
   - The distance is point-to-segment, from the samples of A to the polyline of B, so the result doesn't depend on where the samples fall.
   - The samples of one surface are binned in a uniform grid with cell = threshold, and only pairs closer than the threshold are tested.
2. **Shared corners.** If A and B share a corner c, samples within `CORNER_EXCLUSION_FACTOR` (6) × threshold of c are not paired across c.
   - Any wedge has width 0 at its tip. With the factor 6, a corner is reported only if it is sharper than about 9.6° (2·asin(1/12)), in line with `TANGENT_COSINE` (10°).
   - The crescents face_6 and face_13, whose two edges share both tip corners, are still found away from their tips.
   - Corners joined along the surface's boundary by curves no longer than 6 × threshold in all count as shared (added 2026-12-12 after `/code-review`). Without it, a wide face with one short edge, such as a small chamfer, measured as narrow as that edge is long. A strip whose long sides are joined by short ends is still measured away from the ends.
3. **Floor wiring.**
   - `DISTANCE_DIVISOR` becomes a public static constant of `ProtectingBallPlacer`, so the placer and `RCDTMesher` share one value. `SURFACE_DISTANCE_DIVISOR` stays file-local.
   - `RCDTMesher` resolves `minimumSize` and the threshold once, from the settings or from the diagonal default, and passes `minimumSize` to `ProtectingBallPlacer::place`.
   - `MINIMUM_CAP_FRACTION` moves out of `place` into that resolution, and the floor stays the primary quantity in the default path. Computing it as (2.1 × 1e-3 × d) / 2.1 could change the last bit, and with it the full-precision goldens.
4. **Run order.** `NarrowSurfaceFinder` runs once, right after the initial triangulation (it needs the resolved width), on `topology_` and `geometry_`. It reads only geometry and topology, so its place in the run does not change its result. Composite members are measured as their composite, so internal edges never count.

## Acceptance Criteria

1. `TIER=full ./scripts/refactor-check.sh` prints `OK: 60 outputs unchanged (tier=full)`, and `ctest --test-dir build/tests -j$(nproc)` passes everything.
2. `build-release/src/Examples/3D/Surface/MeshStepFile3DSurface src/Examples/3D/STEP/clip-4.stp`:
   - the defects stay at 6 / 6 / 122;
   - face_17 is printed as narrow, with a width within 10% of 0.0132;
   - every other surface printed is listed in the PR.
3. The same example on `Flanged_Housing.step --composite bore=face_1,face_6,face_12,face_13`:
   - the defects stay at 152 / 0 / 1,363;
   - face_52 is printed at about 0.133;
   - `bore` is not printed.
4. `SteppedCylinderSurfaceMesh 10.02`: the as-modelled run prints the step face at width 0.02 ± 10%; the composite run prints nothing for it.
5. New `tests/Meshing/Core/test_NarrowSurfaceFinder.cpp`, passing:
   - two coaxial cylinders 0.02 apart report one surface;
   - a plain box reports none;
   - a plain cylinder (one seam) reports none;
   - a 5° wedge face is reported, and a 30° wedge is not. The wedge edges must be longer than `CORNER_EXCLUSION_FACTOR` × threshold, or the 5° wedge falls entirely inside the corner exclusion and isn't found.
6. The log line timing `NarrowSurfaceFinder` on Flanged_Housing shows under 1% of the run.
7. `./scripts/check-docs.sh` passes. `doc/RCDT_Current.md:71`, `doc/RCDT_Techniques.md:227`, the `ProtectingBallPlacer.h` class comment and the CLAUDE.md General row name the setting and the finder.

## Open Questions

None. Settled 2026-12-09:
- both strips and sub-threshold corner wedges are reported (assumption 7);
- stage 03 (formerly spec B) no longer needs this finder.

## Implementation Steps

1. Add `minimumFeatureWidth` to the settings and make `DISTANCE_DIVISOR` a public constant of `ProtectingBallPlacer`. Resolve the floor and threshold in `RCDTMesher`, pass the floor into `place`, and remove `MINIMUM_CAP_FRACTION` from `place`. Build, run the fast tests, then `refactor-check.sh`, with goldens unchanged.
2. Add `NarrowSurfaceFinder` with its tests.
3. Add `NarrowSurface3D` and `narrowSurfaces` to the report, fill them in `RCDTMesher`, and log a warning for each.
4. Add the example flag and printing. Run acceptance 2–4 and record the numbers on OPE-257.
5. Update the docs, then run the full tier and the full ctest.

## Validation

- After each step: Debug build, `ctest -LE slow`, `./scripts/refactor-check.sh` (unchanged).
- After step 4: acceptance 2–4 in Release (`build-release/`). Model output goes to `build-release/scratch-*`.
- At the end: acceptance 1 and 7, and the Behavior Baseline table in the plan re-measured. Every number except the new narrow-surface lines must match.

## Handoff Notes

- When this stage is merged, write `narrow-surfaces-stage-02.md` in full. It consumes `NarrowSurface3D` (surface id, width, points).
- Record in the plan's Behavior Baseline which surfaces of the golden models are reported as narrow. If there are any, stage 02 will move those goldens.
