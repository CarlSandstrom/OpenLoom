# Narrow surfaces: Stage 02

## Metadata

- Status: skeleton; write in full after stage 01 is merged
- Stage: 02 of 03, automatic composites for narrow surfaces
- Created: 2026-12-12

## Parent Plan

[narrow-surfaces-plan.md](narrow-surfaces-plan.md)

## Stage Goal

By default, each narrow surface that stage 01 reports joins every neighbour meeting it within 10° of flat, as one composite surface. The CAD geometry stays untouched. Narrow surfaces with no such neighbour stay as they are and stay reported.

## Context

1. Flanged_Housing face_52 (0.133 wide) holds 1,283 of 1,515 defects. Its wedge to face_83 and face_84 is 179.8° (flat), and to face_57 90°. Merging it is safe.
2. clip-4 face_17 meets its neighbours at 17.5° folds, so it has no safe partner. It stays reported, with a follow-up ticket.
3. Caller-named composites (OPE-259) already remove these defects. With `bore` on Flanged_Housing, the crescents face_6 and face_13 contribute none.

## Scope

In scope:
- the flatness measure across a shared edge;
- the grouping rule, including joining caller composites;
- rebuilding `RCDTMesher`'s topology with `CompositeTopologyBuilder`;
- the `compositeNarrowSurfaces` setting (default true);
- the report list of automatic composites;
- tests.

Out of scope:
- narrow surfaces at sharp folds;
- re-measuring a composite after merging (plan Open Question 4);
- any change to restriction or protection.

## Assumptions

1. Flatness is measured by stepping into each face from the shared edge, at a few points along it, taking the worst. OCC normals ignore face orientation and can't be compared.
2. The tolerance is 10°, matching `ProtectingBallPlacer`'s `TANGENT_COSINE`.
3. Automatic composite ids are `auto_<narrow face id>`. They can't clash with CAD ids, which are `face_<n>`.
4. If two narrow surfaces share a flat neighbour, they end up in one composite. Groups are merged transitively before `CompositeTopologyBuilder::build`, which rejects a surface in two groups.
5. No golden model has a narrow surface (to be confirmed by stage 01's report).

## Current State

- `CompositeTopologyBuilder::build(topology, composites)` in `src/Topology/CompositeTopologyBuilder.h`. It throws on an unknown surface, a surface in two groups, a group under 2 members, disconnected members, and clashing ids.
- Callers build composites in `src/Examples/3D/MeshingOptions.cpp`, and `RCDTMesher` receives the resulting topology.
- TODO: trace with the LSP where `RCDTMesher` stores `topology_`, and whether the original (pre-composite) topology is still reachable for joining caller composites.

## Design

TODO, after stage 01. To decide:
1. Where the grouper lives. A candidate is `Topology/` or `Meshing/Core/3D/General/`; it needs geometry for flatness, so probably General.
2. How a caller composite is extended, since `RCDTMesher` gets a topology that already has composites.
3. What the report lists: composite id and member ids.

## Acceptance Criteria

TODO; candidates:
1. `TIER=full ./scripts/refactor-check.sh` → `OK: 60 outputs unchanged`, unless stage 01 found narrow surfaces in golden models.
2. A new small example or test, two coplanar planar faces with a 0.1 strip between them (shaped like face_52), meshes with 0 defects by default, and with the strip's defects when `compositeNarrowSurfaces = false`.
3. clip-4: face_17 is not merged and stays reported; defects 6 / 6 / 122.
4. Unit tests for the flatness measure: 180°, 90° and 17.5° wedges, measured within 0.5°.

## Open Questions

1. Should a sharp corner wedge with a flat neighbour also be merged? (plan Open Question 3)
2. Should a composite be re-measured after merging? (plan Open Question 4)
3. Is face_52's case reproducible as a small example, as the debugging rules require, before checking Flanged_Housing?

## Implementation Steps

TODO; rough order:
1. Flatness measure and its tests.
2. Grouper from the narrow list to composite groups, with tests.
3. `RCDTMesher` applies the groups, plus the setting.
4. Report list and example printing.
5. Docs and the full tier.

## Validation

- Every step: build, `ctest -LE slow`, `refactor-check.sh`.
- End: the plan's Behavior Baseline re-measured. Only the merged narrow surfaces' defects may change, and only downwards.

## Handoff Notes

- Consumes stage 01's `NarrowSurface3D`. Doesn't touch `SurfaceTessellation`, which is stage 03.
