# Narrow surfaces: Stage 02

- Status: spec complete, not started (written 2026-12-12; stage 01 is PR #86)
- Stage: 02 of 03, automatic composites for narrow surfaces
- Parent plan: [narrow-surfaces-plan.md](narrow-surfaces-plan.md)

By default, `RCDTMesher` merges each narrow surface that stage 01 finds with every neighbour meeting it within 10° of flat, as a composite surface, before it discretizes and protects the boundary. The CAD geometry is untouched. A narrow surface with no flat neighbour stays as it is and stays reported.

## Context

1. Flanged_Housing face_52 (0.133 wide) holds 1,283 of 1,515 defects. It meets face_83 and face_84 at 179.8° and face_57 at 90° (memory `project_ope257_thin_strip_faces`).
2. Caller-named composites (OPE-259) already remove such defects: with `bore`, face_6 and face_13 contribute none. Stage 02 makes the merge automatic for narrow surfaces.
3. clip-4 face_17 meets its neighbours at 17.5° and has no safe partner, so it stays reported. SteppedCylinder's step meets both sides at 90°, so stage 02 does not fix it either; stage 03 does.

## Goal

1. `SurfaceMesh3DQualitySettings::compositeNarrowSurfaces` (default `true`) turns the merge on or off.
2. A narrow surface joins every neighbour that is flat across all the edges they share, plus at most one caller composite. Caller composites never merge with each other.
3. `BoundaryDefectReport3D::narrowSurfaces` lists only the narrow surfaces left unmerged. A new `automaticComposites` list gives each composite the merge created or extended, with its id and members. The examples print it.
4. A run that merges nothing is identical to stage 01 (goldens bit for bit).

## Non-goals

1. Re-measuring a composite after merging (plan Open Question 4). Measured once, on the caller's topology.
2. Narrow surfaces at sharp folds (clip-4 face_17). These are reported only, with a follow-up ticket.
3. Any change to restriction, protection or `NarrowSurfaceFinder`.
4. Telling strips from corner wedges. Every reported narrow surface follows the same rule.

## Current state

1. `RCDTMesher` (`src/Meshing/Core/3D/RCDT/RCDTMesher.cpp`) has `meshSurface()`/`meshVolume()`, which build `MeshingContext3D(*geometry_, *topology_)` first. Then `buildInitialTriangulation` discretizes (`BoundaryDiscretizer3D::discretize`, with an optional `SizingFieldBuilder3D::build(geometry, topology)`), runs `resolveMinimumSizes`, places the balls and triangulates. Then `findNarrowSurfaces` runs. `topology_` is used 16 times, for refinement, the audit, extraction and the output labels.
2. `CompositeTopologyBuilder::build(topology, composites)` (`src/Topology/CompositeTopologyBuilder.cpp`) replaces the collection with `makeCollection(composites)`. `requireConnected` checks connectivity only through edges internal to the new groups. On a topology that already has composites, a caller composite's internal edges are already gone, so its members look disconnected.
3. `CompositeSurfaceCollection` (`src/Topology/CompositeSurfaceCollection.h`) maps member to composite only. It cannot list a composite's members.
4. `ISurface3D` has `getNormal(u, v)` (the sign ignores the face's orientation), `projectPointToUnderlyingSurface` and `isUVWithinTrimmedBoundary`. `IEdge3D` has `getPoint`, `getTangent` and `getParameterBounds`.
5. `src/Meshing/Data/` includes nothing from `Topology/`.
6. `ProtectingBallPlacer.cpp` defines `TANGENT_COSINE = 0.9848` (cos 10°), file-local.

## Design

1. **`CompositeSurfaceCollection::getMembersByComposite()`** returns `std::map<std::string, std::vector<std::string>>`, composite id to member ids, sorted.
2. **`CompositeTopologyBuilder::build` accepts a topology that already has composites.**
   - The given groups replace the existing composites.
   - Every existing composite must lie whole inside one new group, or the builder throws `INCONSISTENT_TOPOLOGY`.
   - In `requireConnected`, the members of one existing composite count as connected.
   - A topology without composites behaves exactly as today.
3. **`EdgeWedgeAngle`** (`Meshing/Core/3D/General/`):
   - Signature: `static std::optional<double> measure(const IEdge3D& edge, const ISurface3D& surface0, const ISurface3D& surface1, double stepLength)`.
   - It measures at 5 interior points, edge parameter fractions 1/6 … 5/6. At a point P with unit tangent T, each surface's inward direction is D = ±normalize(N × T), with N the normal where P projects. The sign is the one for which the projection of P + stepLength·D lies inside the trim. Exactly one sign must land inside.
   - The wedge angle is acos(D0·D1): 180° is flat. The result is the smallest angle over the samples.
   - It returns nullopt if any sample fails (projection, normal, or not exactly one inside), and that neighbour then counts as not flat.
4. **`NarrowSurfaceGrouper`** (`Meshing/Core/3D/General/`):
   - Signature: `static NarrowSurfaceGrouping group(const GeometryCollection3D&, const Topology3D&, const std::vector<NarrowSurface3D>&)`, returning `{std::vector<CompositeSurface> composites; std::vector<CompositeSurface> automaticComposites; std::vector<NarrowSurface3D> unmergedNarrowSurfaces;}`.
   - **Units:** a unit is a surface or a caller composite (`getCompositeId`), the same ids the narrow list uses.
   - **Neighbours:** for each narrow unit U, every unit V across a kept boundary edge of U's members (seam twins skipped). V is flat when every shared edge's wedge angle is at least 180° − 10°, with `stepLength = 0.25 × U's width`.
   - **Choice:** U joins all its flat plain-surface neighbours, plus its flattest flat caller composite (largest smallest-angle, ties by id).
   - **Unions:** done in narrow-id order. A union is skipped if it would put two caller composites in one group, with a warning naming the narrow surface and both composites.
   - **Ids:** a group keeps its caller composite's id, or else becomes `auto_<smallest narrow id in it>`. Members are units expanded to surface ids.
   - **Output:**
     - `composites` is every group of two or more units, plus every untouched caller composite;
     - `automaticComposites` is the groups the merge created or extended;
     - `unmergedNarrowSurfaces` is the narrow units left alone.
5. **`RCDTMesher` run order.** The steps are:
   1. Discretize with `*topology_`.
   2. Resolve the minimum sizes.
   3. Find the narrow surfaces.
   4. If `compositeNarrowSurfaces` is set and the grouping changes anything, store `CompositeTopologyBuilder::build(*topology_, grouping.composites)` in a new member `std::optional<Topology3D::Topology3D> compositeTopology_`. Then discretize again with it, rebuilding the sizing field with it if one is configured.
   5. Build the context, the protection and everything after on the merged topology.

   The floor and width always come from the first discretization. With no merge, step 4 does nothing, so the run matches stage 01. `buildInitialTriangulation` takes the discretization and the sizes instead of producing them.
6. **Report:** `struct AutomaticComposite3D { std::string id; std::vector<std::string> surfaceIds; }` and `std::vector<AutomaticComposite3D> automaticComposites` go in `BoundaryDefectReport3D.h`. `narrowSurfaces` holds the unmerged list. `RCDTMesher` logs one info line per automatic composite, and `BoundaryDefectPrinter::printAutomaticComposites` prints them.

## Acceptance criteria

1. `TIER=full ./scripts/refactor-check.sh` prints `OK: 60 outputs unchanged (tier=full)`, and `ctest --test-dir build/tests -j$(nproc)` passes everything.
2. `tests/Meshing/Core/test_EdgeWedgeAngle.cpp` passes. Planar face pairs meeting at 180°, 90° and 17.5° are measured within 0.5°, and a pair whose projection fails gives nullopt.
3. `tests/Topology/test_CompositeTopologyBuilder.cpp` gains passing tests for three cases on an already-composite topology:
   - extending a caller composite succeeds;
   - splitting one throws;
   - a topology without composites is unchanged.
4. `tests/Meshing/Core/test_NarrowSurfaceGrouper.cpp` passes on four cases:
   - a 0.01 strip between two coplanar box tops (fused boxes) is merged with both;
   - a strip at a 90° step is not merged;
   - a strip between two caller composites joins one, and the other stays as it was;
   - two narrow strips sharing a flat neighbour end in one composite.
5. A new example `ThinStripBoxSurface` (three fused boxes 10 / 0.01 / 10 wide):
   - with `compositeNarrowSurfaces = false`, the strips are reported;
   - by default, it prints the automatic composites and no more defects than the run with merging off.
6. Release, `MeshStepFile3DSurface`, default settings:
   - clip-4: 6 / 6 / 122, and face_17 is still listed as narrow.
   - Flanged_Housing with `--composite bore=…`: face_52 is in an automatic composite with face_83 and face_84; missing face drops by at least the 38 attributed to face_52; mismatch drops below 1,363.
   - PartDesignExample-Body: 0 defects.
   - Enclosure and CylinderWithThinBottom: unchanged.
7. `./scripts/check-docs.sh` passes, with `EdgeWedgeAngle` and `NarrowSurfaceGrouper` in the CLAUDE.md General row.

## Assumptions

1. 10° is the flatness tolerance, the same as `TANGENT_COSINE`. Stage 02 defines its own constant rather than sharing the file-local one in `ProtectingBallPlacer.cpp`.
2. 5 interior samples per shared edge, and a step of 0.25 × the narrow surface's measured width. Neither number is measured. The step must stay inside the narrow surface, whose width is known.
3. The neighbour must be flat on every edge it shares with the narrow surface; the worst sample decides.
4. Composite ids are `auto_<narrow id>`, using the smallest narrow id in the group. They can't clash with CAD ids (`face_<n>`), and the builder rejects a clash anyway.
5. The narrow-id order of unions makes the result deterministic. It is not optimal: a different order could join a different caller composite.
6. The report defines `AutomaticComposite3D` rather than reusing `Topology3D::CompositeSurface`, so `Meshing/Data/` stays free of `Topology/` includes.
7. With a sizing field configured, the second discretization rebuilds the field from the merged topology. The width still comes from the first discretization.
8. An automatic composite replaces its members' face ids in the output labels, as caller composites do. A model that merges may change its mesh; only its defect counts must not grow (user, 2026-12-12).
9. No golden model has a narrow surface (measured in stage 01), so no golden moves.
10. Flanged_Housing serves only as a before/after check, not as a test body (plan decision).
11. The examples and their output names come from the plan's validation, not from a request.

## Open questions

None. Settled 2026-12-12 (the recommendations were accepted):
1. `ThinStripBoxSurface` is built first (step 3) and checked for defects with merging off. If it shows none, it stays as a merge test only, and the PR says so.
2. It joins the fast golden tier only if it shows defects with merging off.
3. A skipped caller-to-caller union is logged as a warning (Design 4).

## Implementation steps

1. Add `CompositeSurfaceCollection::getMembersByComposite()` and extend `CompositeTopologyBuilder::build` (Design 2), with the tests of acceptance 3. Check: fast ctest green, `refactor-check.sh` unchanged.
2. Add `EdgeWedgeAngle` and its test (acceptance 2). Check: the same.
3. Add `NarrowSurfaceGrouper` and its test (acceptance 4). Build the `ThinStripBoxSurface` shape and confirm Open question 1. Check: the same.
4. Reorder `RCDTMesher` (Design 5) with `compositeNarrowSurfaces = false` hard-wired. This step is a pure refactor. Check: `TIER=full ./scripts/refactor-check.sh` unchanged.
5. Add the setting (default true), wire the grouper in, fill `automaticComposites`, and log. Check: fast ctest green and goldens unchanged.
6. Add the printer, the `ThinStripBoxSurface` example (in the fast golden tier if it shows defects with merging off) and the example output. Run acceptance 5–6 in Release, and record the numbers in the plan's Behavior Baseline and on OPE-257.
7. Update the docs (`doc/RCDT_Current.md` R1.2, `doc/RCDT_Techniques.md`, the CLAUDE.md General and Topology rows, the Examples list). Finish with the full tier and the full ctest.
