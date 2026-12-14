# Narrow surfaces

## Metadata

- Status: stages 01 and 02 merged (PRs #86, #87); stage 03 implemented on `ope-257-stage-03`, awaiting review
- Created: 2026-12-12
- Owner: Carl Sandström
- Area: `Meshing/Core/3D/RCDT/`, `Meshing/Core/3D/General/`, `Geometry/3D/`, `Topology/`
- Plane ticket: OPE-257 (Flanged_Housing: find the cause of the remaining boundary defects)
- Delivery: one branch and PR per stage (`ope-257-stage-02`, `ope-257-stage-03`), each reviewed (`/review-code` + `/code-review`) before the next

## Goal

1. Make the smallest feature the mesh resolves a quality setting, `minimumFeatureWidth`, and derive the protecting-ball floor from it instead of a hidden fraction of the diagonal.
2. Report every surface narrower than that setting.
3. Merge a narrow surface into a neighbour that meets it within 10° of flat, as an automatic composite, by default.
4. Make restriction see narrow faces: a trim-following triangulation added to the jittered grid that stands in for each surface.

Acceptance across the plan:
- SteppedCylinder 10.02: 0 defects, from stage 03.
- Flanged_Housing face_52: not a defect source any more, from stage 02.
- No regression on any valid model in the Behavior Baseline.

## Current Problem

1. Boundary defects that remain are on faces narrower than the protecting balls can resolve. Measured (memory `project_ope257_thin_strip_faces`):
   - Flanged_Housing: face_52 (0.133 wide) holds 1,283 of 1,515 defects.
   - clip-4: face_17's wings (0.0132 wide, floor 0.0273, folds of 17.5°) hold 124 of 134.
   - SteppedCylinder 10.02: the 0.02 step ring holds all 1,500 missing faces.
2. The floor, `MINIMUM_CAP_FRACTION` (1e-3) × the bounding-box diagonal, is set inside `ProtectingBallPlacer::place` (`ProtectingBallPlacer.cpp:728`). Callers can neither see nor set it. A smaller floor alone made things worse: clip-4 134 → 604, stepped 1,500 → 5,241.
3. On the stepped cylinder the cause is restriction's stand-in mesh, not the floor.
   - `SurfaceTessellation` samples a jittered UV grid over the whole parameter square: 28.3 wide for the step face, with cell 0.17 against a 0.02 ring.
   - A finer grid fixes it (cell 0.014 → 0), but a uniform fine grid ran out of memory on clip-4 (about 11 GB).
4. Composites exist (OPE-259, `CompositeTopologyBuilder`), but only when the caller names them.

## Target Design

1. **Stage 01: setting and report.**
   - `SurfaceMesh3DQualitySettings::minimumFeatureWidth` (optional). When set, floor = width / `DISTANCE_DIVISOR`. When unset, the floor is exactly as today, and the threshold is 2.1 × floor.
   - `NarrowSurfaceFinder` in `Meshing/Core/3D/General/` measures surface width as the minimum distance between two different boundary edges. Seam twins count as one edge, and points near a shared corner are excluded.
   - `BoundaryDefectReport3D::narrowSurfaces` lists the narrow surfaces.
2. **Stage 02: automatic composites.**
   - Before protection, `RCDTMesher` groups each narrow surface with every neighbour that meets it within 10° of flat, measured by stepping into each face from the shared edge.
   - A neighbour already in a caller composite takes the narrow surface into that composite.
   - The topology is rebuilt with `CompositeTopologyBuilder`. Ids are `auto_<narrow face id>`, and the automatic composites are listed in the report.
   - Narrow surfaces with no flat neighbour stay as they are and are reported.
   - `compositeNarrowSurfaces` (default true) switches it off.
3. **Stage 03: trim-following stand-in mesh.**
   - A new `ISurface3D` method returns a triangulation of the trimmed patch at a given deflection, or nothing; `OpenCascadeSurface` implements it with `BRepMesh_IncrementalMesh`.
   - `SurfaceTessellation` adds those triangles to its jittered grid, at deflection ≤ 0.03 × cell. When the method returns nothing, it uses the grid alone and warns.

## Agreed Semantics

1. The threshold defaults to 2.1 × 1e-3 × the diagonal, so default runs keep today's floor bit for bit (2026-12-09, Q2 b).
2. Width = the minimum distance between two different boundary edges of a surface. Samples within 6 × threshold of a shared corner are not paired across it, so only corners sharper than about 9.6° count. Both strips and sharp wedges are reported (2026-12-09). Corners joined through boundary curves no longer than 6 × threshold in all count as shared, so a short edge such as a chamfer doesn't make a wide face narrow (2026-12-12).
3. A narrow surface is reported, never refused. `meshVolume()` still refuses missing faces only (Q5 a).
4. Narrow surfaces live in their own list in the report, not as a fourth edge-defect kind.
5. Automatic composite: the narrow surface plus every neighbour within 10° of flat (`TANGENT_COSINE`). It is on by default (2026-12-12, Q4 a, Q5 a).
6. Stage 03 combines the grid and the trim-following triangulation; neither replaces the other (2026-12-12, measured).
7. Stage 03 is an intended behaviour change. Goldens are re-blessed only after showing the per-model numbers and asking (2026-12-12, Q3 a).

## Scope

In scope:
- the setting and floor wiring, `NarrowSurfaceFinder`, and the report list;
- automatic composites in `RCDTMesher`;
- the `ISurface3D` triangulation method, its OCC implementation, and `SurfaceTessellation` using it;
- example flags (`--minimum-feature-width`) and printing;
- docs (`doc/RCDT_Current.md`, `doc/RCDT_Techniques.md`, CLAUDE.md Key Modules) and tests.

Out of scope:
- narrow faces at sharp folds with no flat neighbour, such as clip-4 face_17; reported only, a follow-up ticket;
- narrow regions bounded by a single edge;
- the other `ProtectingBallPlacer` constants;
- CAD repair or defeaturing (standing rule);
- Flanged_Housing as a test body: it is missing 3 faces, so use clip-4 and the valid models instead;
- the restriction illustration (OPE-266).

## Constraints

1. `Meshing/Core/3D/General/` must not include `RCDT/` (`./scripts/check-layers.sh`) and must not depend on OpenCascade. It reaches the triangulation through `ISurface3D` only.
2. No change to CAD geometry. Composites leave the geometry untouched (OPE-259).
3. No identifier abbreviations. Microsoft/Allman style.
4. Each stage ends green: Debug build, `ctest -LE slow`, `./scripts/refactor-check.sh`. Before a stage is finished: the full tier and the full ctest.
5. Stages 01 and 02 must leave goldens unchanged unless a golden model has a narrow surface; if one moves, stop and report it. Stage 03 moves goldens by design and is re-blessed only with approval.
6. Don't use the non-manifold count as a metric or sweep parameters for defect counts (OPE-186 memory).
7. No restriction resolution that changes during a run. `ensureResolution` (OPE-172) was reverted for that. Stage 03 triangulates once, at build time.

## Assumptions

1. A deflection of 0.03 × the tessellation cell is enough everywhere. It is measured on 9 surface examples, the stepped cylinder and 4 STEP models, not on a large valid part.
2. BRepMesh's symmetric-touch failure (ThinCap 28, SharpCrease 4, Enclosure 8–12 missing when used alone) is covered by the grid. That is measured, but the mechanism (OPE-169 exact touch) isn't proven directly.
3. `BRepMesh_IncrementalMesh` on a single face, after `BRepTools::Clean`, is acceptable even though it stores a triangulation on the shared `TopoDS` data. Nothing else in the mesher reads OCC triangulations. Stage 03 must confirm that.
4. No golden model has a surface narrower than the default threshold, so stages 01–02 don't move goldens. This is unverified; stage 01's report shows it.
5. The 10° flatness rule is enough for face_52 (179.8° to face_83 and face_84) and correctly leaves out face_17 (17.5°).

## Behavior Baseline

Measured 2026-12-12 at `b6f670f`, clean tree.
- `TIER=full ./scripts/refactor-check.sh`: 60 outputs unchanged; docs and layer checks OK.
- `ctest -LE slow`: 286/286 passed.
- Release, `MeshStepFile3DSurface`, default settings:

| Model | Time | Defects (missing/excess/mismatch) | Insertions | Nodes / triangles | Sample-cap warnings |
|---|---|---|---|---|---|
| clip-4 | 10 s | 6 / 6 / 122 | 2,248 | 3,399 / 6,812 | 0 |
| Enclosure | 11 s | 0 | 6,130 | 8,591 / 17,178 | 21 |
| CylinderWithThinBottom | 2 s | 0 | 3,418 | 3,740 / 7,476 | 2 |
| PartDesignExample-Body | 2 s | 0 | 1,861 | 2,299 / 4,594 | 0 |
| SteppedCylinder 10.02 (as modelled / composite) | 26 s | 1,500 / 0 | 6,932 / 340 | – | – |

- Flanged_Housing with `bore` (from 2026-12-08, not re-measured): 464 s, 152 / 0 / 1,363.

Narrow surfaces reported by stage 01 (default threshold), measured 2026-12-12:
- Golden models (all 11 3D examples in `refactor-check.sh`): none. Stage 02 should not move a golden.
- clip-4: face_17 0.0132.
- Flanged_Housing with `bore`: 8 surfaces. face_52 0.133; face_22 0.0017; face_21 0.029; face_16 0.098; face_20 0.118; face_33/34 0.898; face_56 1.10 (threshold 1.30). The finder takes 3.5 s of about 460 s.
- Short-edge false reports, removed by the corner-link rule: clip-4 face_19/28 (0.00396), Flanged face_8–11 (0.78–0.83).
- PartDesignExample-Body: face_21 0.132 (threshold 0.398), with 0 defects.
- SteppedCylinder 10.02: the step face_2 at 0.01998 as modelled; nothing in the composite run.
- Enclosure, CylinderWithThinBottom: none.

Stage 02 measured 2026-12-12 on branch `ope-257-stage-02` (after `22eef58`), Release, `MeshStepFile3DSurface`, default settings:
- `TIER=full ./scripts/refactor-check.sh`: 60 outputs unchanged. `ctest -LE slow`: 308/308.
- clip-4, Enclosure, CylinderWithThinBottom, PartDesignExample-Body: every row above unchanged (defects, insertions, nodes / triangles, sample-cap warnings). Nothing merges: clip-4 face_17 (17.5° folds) and PartDesignExample-Body face_21 have no flat neighbour and stay reported.
- SteppedCylinder 10.02: unchanged, 1,500 / 0 and 6,932 / 340 insertions. The step meets both sides at 90°, so it is stage 03's.
- Flanged_Housing with `bore`: 415 s, 89 / 0 / 145 (from 152 / 0 / 1,363), 21,045 insertions, 27,569 / 54,523, 74 sample-cap warnings; `bore` holds 112 of the 234. Five automatic composites: `auto_face_52` (face_52, face_83, face_84), `auto_face_16` (face_16, face_17), `auto_face_20` (face_19, face_20), `auto_face_22` (face_22, face_23, face_25), `auto_face_56` (face_50, face_56). Still narrow: face_21 0.029, face_33/34 0.898.
- `ThinStripBoxSurface`: merging off, 0 defects with 4 narrow strips (6,793 insertions, 8,963 / 17,922); default, 0 defects with 4 automatic composites (504 insertions, 622 / 1,240). Off shows no defects, so it is a merge example only and is not in the golden tier.

Stage 03 measured 2026-12-14 on branch `ope-257-stage-03`, Release, before (`af6b613`, output identical to main) → after, run back to back:

| Model | Time (s) | Defects (missing / excess / mismatch) | Insertions | Nodes / triangles |
|---|---|---|---|---|
| CylinderSurfaceMesh, HexNutSurfaceMesh, ThinCapBoxSurface, CreateBox, ThinCapBoxVolume, TorusSurfaceMesh, SharpCreaseBracket, HexNutChamferedSurfaceMesh | within 0.2 s | 0 → 0 | unchanged | unchanged |
| BoxWithHoleSurface | 0.7 → 0.7 | 0 → 0 | 167 → 175 | 248 / 496 → 256 / 512 |
| BoxWithHole (volume) | 1.4 → 1.3 | 0 → 0 | 236 → 234 | 377 / 1,087 tets → 375 / 1,079 |
| SaddleSurfaceMesh | 1.18 → 1.90 | 0 → 0 | 330 → 330 | unchanged |
| SteppedCylinder 10.02 (as modelled / composite) | 26.5 → 28.0 | 1,500 → **0** / 0 → 0 | 6,932 / 340 → 6,964 / 340 | 9,082 / 16,794 → 9,114 / 18,224 |
| clip-4 | 9.3 → 9.5 | 6 / 6 / 122 → 6 / 6 / 118 | 2,248 → 2,248 | unchanged |
| Enclosure | 11.1 → 11.1 | 0 → 0 | 6,130 → 6,130 | unchanged |
| CylinderWithThinBottom | 2.3 → 2.4 | 0 → 0 | 3,418 → 3,386 | 3,740 / 7,476 → 3,708 / 7,412 |
| PartDesignExample-Body | 1.9 → 2.0 | 0 → 0 | 1,861 → 1,864 | 2,299 / 4,594 → 2,302 / 4,600 |

- No BRepMesh failure on any model; sample-cap warnings unchanged.
- The saddle's +0.7 s is BRepMesh itself, about 30% of the run (perf): its B-spline surface at the tight deflection. It is not a baseline model, so the 1.5× budget does not apply to it.
- Goldens of the 10 3D models with OpenCascade surfaces re-blessed (approved); the 2D goldens and `CreateBox` did not move.

What must not change:
- Stages 01–02: all goldens and every row above, except the narrow surfaces now reported and the defects stage 02 removes.
- Stage 03: no valid model gains defects.

## Code Reading Notes

- Floor: `ProtectingBallPlacer.cpp`
  - `DISTANCE_DIVISOR` 2.1 (line 27), `SURFACE_DISTANCE_DIVISOR` 2.0 (line 38), `MINIMUM_CAP_FRACTION` 1e-3 (line 45);
  - `minimumSize` at line 728, used by `SurfaceCap`, `repairBalls`, `shrinkConflictingBalls`;
  - `place(...)` is called from `RCDTMesher.cpp` `buildAmbientTriangulation`, which receives only `chordDeviationTolerance`.
- Settings: `src/Meshing/Data/3D/SurfaceMesh3DQualitySettings.h` (`minimumEdgeLength` optional, `chordDeviationTolerance` 0.1).
- Report: `src/Meshing/Data/3D/BoundaryDefectReport3D.h` (edge-shaped `BoundaryDefect3D`). `BoundaryDefectReporter::toReport` and `logSummary` are filled at `RCDTMesher.cpp` `meshSurface()` and `meshVolume()`; `requireClosedBoundary` refuses missing faces only.
- Composites: `src/Topology/CompositeTopologyBuilder.h`. `build(topology, composites)` throws on a surface in two groups, a group under 2 members, disconnected members, or a clashing id. `CompositeSurfaceCollection` is read by `NonIncidentSurfaceDistance`, `RestrictedFaceAudit` and `SurfaceFacetCriteria`. Callers build composites in `src/Examples/3D/MeshingOptions.cpp`.
- Stand-in mesh: `src/Meshing/Core/3D/General/SurfaceTessellation.cpp`
  - `build(surface, targetCellSize)`, `samplesPerDirectionFor` capped at 400;
  - jitter `GRID_JITTER_U/V` 0.37/0.61, which avoids the OPE-169 exact touch;
  - cells kept if any corner is inside the trim;
  - triangles in a `TriangleSoupIndex` (`build(std::vector<Triangle>)`), with UV per triangle in `triangleParameters_`.
  - Cell size = `TESSELLATION_CELL_SIZE_FACTOR` 0.5 × minimum edge length, in `WeightedDualRestriction`.
- OCC: `src/Geometry/3D/OpenCascade/OpenCascadeSurface.h` holds the `TopoDS_Face face_`. TKMesh is not linked yet (`src/Geometry/3D/OpenCascade/CMakeLists.txt`). OCC is 7.9.2 under `~/lib/opencascade`.
- Seams: a periodic face lists the seam edge and its twin (`SeamCollection`). Twin ids end in `_seam` and have no 3D geometry in `GeometryCollection3D`.
- Edge geometry: `IEdge3D` has `getPoint`, `getParameterBounds`, `getParameterAtArcLengthFraction`, and no projection.
- Measurement method used during the investigation: wedge angle = the angle between the directions stepping into each face from the shared edge. OCC normals ignore face orientation and can't be compared.

## Stage Plan

1. **Stage 01: setting and narrow-surface report.**
   - Purpose: name the threshold, derive the floor from it, and measure surface width.
   - Changes: settings field; floor resolved in `RCDTMesher` and passed into `place`; `DISTANCE_DIVISOR` made a public constant; `NarrowSurfaceFinder` with tests; `NarrowSurface3D` list in the report; example flag; docs.
   - Read it as: a wiring step that must not move goldens, then one new self-contained class.
   - Spec: `narrow-surfaces-stage-01.md` (complete).
   - Validation: goldens unchanged; widths correct on the stepped cylinder, clip-4 and the test shapes; measurement under 1% of run time.
2. **Stage 02: automatic composites for narrow surfaces.**
   - Purpose: by default, a narrow surface next to a flat neighbour stops producing defects.
   - Changes: flatness measurement across a shared edge; a grouper turning stage 01's narrow list into composites (joining caller composites); `RCDTMesher` rebuilding its topology with them; `compositeNarrowSurfaces` setting; report list; tests.
   - Read it as: a topology step before protection, with no change to the meshing algorithm.
   - Spec: `narrow-surfaces-stage-02.md` (complete, 2026-12-12).
   - Validation: face_52 merged in a valid test; clip-4 face_17 not merged; goldens unchanged.
3. **Stage 03: trim-following stand-in mesh.**
   - Purpose: restriction sees narrow faces without fine sampling.
   - Changes: `ISurface3D` triangulation method; `OpenCascadeSurface` BRepMesh implementation (TKMesh link); `SurfaceTessellation` adding its triangles to the grid's; fallback warning; tests; golden re-bless after approval.
   - Read it as: an intended behaviour change in restriction, with the per-model numbers in the PR.
   - Spec: `narrow-surfaces-stage-03.md` (complete, 2026-12-13).
   - Validation: stepped cylinder at 0 defects; no valid model gains defects; run time on the baseline models.

## Validation Strategy

- Every step: Debug build, `ctest --test-dir build/tests -j$(nproc) -LE slow`, `./scripts/refactor-check.sh`.
- End of each stage: `TIER=full ./scripts/refactor-check.sh`, full `ctest`, and the Behavior Baseline table re-measured in Release (`build-release/`). Stage-specific runs are named in each stage file.
- Model runs write to `build-release/scratch-*` (git-ignored), never to the source tree.
- The numbers from each stage go on OPE-257.

## Open Questions

1. Answered 2026-12-13: a fixed 0.03 × cell.
2. Answered 2026-12-14: within 1.06× on every baseline model, Enclosure the largest (11 s). No larger valid part exists to time.
3. Should a sharp corner wedge (below 9.6°) with a flat neighbour also be merged in stage 02, or only strips?
4. Should stage 02 re-measure a composite after merging, in case the merged surface is itself narrow? The current plan measures once.
5. Should the defect-location dump used during the investigation (nearest CAD curve per defect) become a permanent diagnostic? Not planned.

## Decision Log

- 2026-12-08: no smaller floor alone; measured worse (clip-4 134 → 604, stepped 1,500 → 5,241).
- 2026-12-08: features below the threshold default to a composite (user direction).
- 2026-12-09: work split into A (setting and report), B (sampling), C (composite). Threshold default 2.1 × 1e-3 × diagonal. Flatness 10°. Narrow surfaces warned, not refused.
- 2026-12-09: both strips and sharp wedges are reported; seam twins map to their original (user edits to spec A).
- 2026-12-12: B's fine-band grid (old Q2/Q3) dropped. A trim-following stand-in measured clean on all valid models when combined with the grid at deflection ≤ 0.03 × cell. BRepMesh alone fails on symmetric planar faces; grid alone misses the stepped ring. B no longer needs A.
- 2026-12-12: Flanged_Housing dropped as a test body (missing faces); clip-4 and the valid models used instead.
- 2026-12-12: order A, C, B. The triangulation goes through `ISurface3D`. B re-blesses goldens with approval. C groups with every neighbour within 10°, runs inside `RCDTMesher`, and is on by default.
- 2026-12-12: `/code-review` found that a wide face with one short edge was reported as narrow. Corners joined through short boundary curves now count as shared (user approved). It removed 2 reports on clip-4 and 4 on Flanged_Housing.
- 2026-12-12: spec A moved from `doc/specs/narrow-surface-report/` into this plan as stage 01, unchanged in content.
- 2026-12-13: stage 03 design: deflection 0.03 × cell; BRepMesh meshes a copy of the face; `OpenCascadeSurface` warns when BRepMesh fails and the grid falls back silently; at most 1.5× Release time per baseline model.
- 2026-12-14: stage 03 goldens re-blessed (approved). The stepped cylinder is guarded by a `slow` ctest (`RCDTMesherSteppedCylinderTest`, length 1, 1,086 missing faces before the change) instead of a golden: the example takes ~340 s in Debug, and a shorter cylinder costs as much, because the step ring's circumference sets the cost.

## Handoff Notes

- Read first: this file, then the stage spec in hand, then memory `project_ope257_thin_strip_faces`.
- Next: review stage 03 (`/review-code`, `/code-review`), then its PR. All three stages are then done; what remains on OPE-257 is clip-4 face_17 (no flat neighbour) and follow-up OPE-276.
- The untracked files `clip-4.stp` and `Flanged_Housing_vFULL.stp` (with its `:Zone.Identifier`) are not part of any stage; decide separately whether clip-4 is committed as a test model.
