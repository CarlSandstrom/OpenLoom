# Narrow surfaces: Stage 03

## Metadata

- Status: skeleton; write in full when this stage is next
- Stage: 03 of 03, trim-following stand-in mesh for restriction
- Created: 2026-12-12

## Parent Plan

[narrow-surfaces-plan.md](narrow-surfaces-plan.md)

## Stage Goal

Restriction sees narrow faces without fine sampling. `SurfaceTessellation` adds a triangulation that follows the trim curves, from OCC BRepMesh through `ISurface3D`, to its jittered UV grid. The deflection is ≤ 0.03 × the tessellation cell. SteppedCylinder 10.02 goes from 1,500 missing faces to 0, and no valid model gains defects.

## Context

Measured 2026-12-09/12 with temporary code, since reverted (memory `project_ope257_thin_strip_faces`):

| Model | Grid (today) | BRepMesh alone | Grid + BRepMesh, 0.03 |
|---|---|---|---|
| SteppedCylinder 10.02 | 1,500 missing | 0 | 0 |
| ThinCapBoxSurface | 0 | 28 missing | 0 |
| SharpCreaseBracket | 0 | 4 missing | 0 |
| Enclosure | 0 | 8–12 missing | 0 |
| clip-4 | 6 / 6 / 122 | 6 / 6 / 118 | 6 / 6 / 118 (at 0.1) |

- The six other surface examples, CylinderWithThinBottom and PartDesignExample-Body were clean in every mode at 0.1.
- BRepMesh alone fails on planar faces split into a few triangles, in mirror pairs on symmetry lines. That fits the OPE-169 exact touch the grid's jitter exists to avoid.
- Grid + BRepMesh at 0.1 gave 4 excess on the stepped cylinder: a flat sliver with all 4 facets restricted. BRepMesh's chords (sag 0.017) and the grid's (0.0004) disagreed about which side of the surface the sliver's centre lay on. At 0.03 and tighter it gave 0.
- Grid + a second jittered grid gives no excess anywhere, so combining stand-in meshes is not unsafe in itself.

## Scope

In scope:
- an `ISurface3D` method returning a trimmed-patch triangulation (3D points + UV per vertex) or nothing;
- the `OpenCascadeSurface` implementation with `BRepMesh_IncrementalMesh`, linking TKMesh;
- `SurfaceTessellation::build` adding those triangles to the grid's;
- a warning when the method returns nothing;
- tests;
- a golden re-bless, after approval.

Out of scope:
- removing the grid;
- the sample cap (400) and the cell factor (0.5);
- restriction resolution that changes during a run (reverted in OPE-172).

## Assumptions

1. A deflection of 0.03 × cell is enough (plan assumption 1).
2. Meshing one face with BRepMesh after `BRepTools::Clean` doesn't disturb anything else; it writes a triangulation into the shared `TopoDS` data.
3. UV from BRepMesh's `UVNode` is consistent with `isUVWithinTrimmedBoundary` and the projection seeds `WeightedDualRestriction` uses, including at seams.

## Current State

- `SurfaceTessellation::build(surface, targetCellSize)` (`src/Meshing/Core/3D/General/SurfaceTessellation.cpp`):
  - jittered grid (`GRID_JITTER_U/V` 0.37/0.61), `samplesPerDirectionFor` capped at 400;
  - cells kept if any corner is within the trim;
  - triangles go into `TriangleSoupIndex::build`, with UV in `triangleParameters_`.
- `ISurface3D` has no triangulation method. `OpenCascadeSurface` holds `TopoDS_Face face_`.
- TKMesh is not linked (`src/Geometry/3D/OpenCascade/CMakeLists.txt`).
- The scratch version (reverted) added `scratchTriangulate(deflection)` to `OpenCascadeSurface`, `dynamic_cast` in `SurfaceTessellation`, and concatenated the triangle lists. The `dynamic_cast` violates the layering and must not return.

## Design

TODO. To decide:
1. The method's name and return type on `ISurface3D`, and the default for non-OCC surfaces (nothing).
2. Whether deflection is relative to the cell or to the chord tolerance (plan Open Question 1).
3. Thread safety and mutation: BRepMesh writes into the face's shape. Should it mesh a copy (`BRepBuilderAPI_Copy`) instead?

## Acceptance Criteria

TODO; candidates:
1. `SteppedCylinderSurfaceMesh 10.02` prints `Boundary defects: 0` for both runs.
2. ThinCapBoxSurface, SharpCreaseBracket, Enclosure, CylinderWithThinBottom, PartDesignExample-Body and all golden models: no defects. clip-4: no more than 6 / 6 / 122.
3. Release run times on the Behavior Baseline models are within an agreed factor (TODO: agree the factor).
4. `./scripts/check-layers.sh` passes; `Meshing/Core/3D/General/` includes no OpenCascade header.
5. Goldens re-blessed with `--accept` only after approval, with a per-model table of defects, nodes and time in the PR.

## Open Questions

1. The deflection rule (plan Open Question 1).
2. Cost on a large valid part (plan Open Question 2). Which model is the large valid part?
3. Should a BRepMesh failure on a face be a warning or a debug message? Flanged_Housing had one failure in 86 faces.

## Implementation Steps

TODO; rough order:
1. `ISurface3D` method with an empty default; build, goldens unchanged.
2. `OpenCascadeSurface` implementation and TKMesh link, with a unit test on a cylinder and a trimmed plane; goldens unchanged, since it isn't used yet.
3. `SurfaceTessellation` uses it. This is the behaviour change: measure, show the numbers, ask, then re-bless.
4. Docs (`doc/RCDT_Techniques.md` stand-in mesh section, the CLAUDE.md General row) and the full tier.

## Validation

- Steps 1–2: goldens unchanged.
- Step 3: the full Behavior Baseline table plus the stepped cylinder and the three symmetric models above, in Release, before asking to re-bless.

## Handoff Notes

- Independent of stages 01 and 02, so it could be done earlier if priorities change; update the plan's Stage Plan and Decision Log if so.
- The illustration ticket OPE-266 (Documentation module) explains the restriction mechanism this stage changes.
