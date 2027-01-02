# OpenLoom Project Context

Constrained Delaunay triangulation library for 2D and 3D mesh generation with OpenCASCADE CAD support.

## Version control

Tickets go through `/spec` (I approve the spec) and `/build` (unattended). See `doc/Ticket_Workflow.md` for the states, the rules and the commands.

In an interactive session, do not commit unless I ask you to. During a multi-step refactor, *offer* a commit at each green step — still do not make one unsolicited. See Refactoring below. If you think creating a branch is a good idea, ask first. `/build` is the exception to both: it commits on its own ticket branch without asking.

One ticket -> one branch (`ope-<number>`) -> review -> PR. Never push, open a PR or merge without my approval; I merge on GitHub. Never mark a ticket Done; I do that.

The review step is `/review-code` (coding standards, separation of concerns and economy, readability, run by a reviewer that sees only the code) together with the built-in `/code-review` for correctness bugs.

Tickets live in Plane (project OpenLoom, identifier OPE). If work on a ticket starts outside `/build`, move it to "Building". If the Plane tools are not available, say so instead of skipping the step.

Write ticket descriptions and comments as HTML on one line: no whitespace between block tags (`</p><ul><li>`), and none before a nested list. Plane's editor shows it as an empty paragraph or an empty bullet.

Do not be too verbose when communicating. Keep it brief but do not leave out important information.

## Build & Run

```bash
# Configure (first time only). The default build type, RelWithDebInfo, is
# optimized with assertions on.
cmake -S . -B build

# Build everything
cmake --build build -j$(nproc)

# Unoptimized build for the debugger: shows variables and inlined functions,
# runs the tests many times slower
cmake -S . -B build-debug -DCMAKE_BUILD_TYPE=Debug
cmake --build build-debug -j$(nproc)

# Run tests -- inner loop, 399 of 445 cases in ~5 s
ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure

# Run everything, including the full-model meshing tests (~25 s)
ctest --test-dir build/tests -j$(nproc) --output-on-failure

# Run specific test
ctest --test-dir build/tests -R "TestClass.TestName" --output-on-failure
# or directly:
./build/tests/runTests --gtest_filter="TestClass.TestName"

# Behaviour-preservation check for refactoring: meshes representative models
# and diffs every .tsv against tests/golden/. Any difference means the change
# is not a refactor.
./scripts/refactor-check.sh              # fast tier, ~1 s
TIER=full ./scripts/refactor-check.sh    # adds the slow models, ~4 s
./scripts/refactor-check.sh --accept     # re-bless after an intended change

# In a ticket worktree: build with a shared ccache and 5 jobs, and run all
# tests and goldens, or only check-docs.sh if no code changed. Several worktrees
# can do this at once.
./scripts/worktree-build.sh
./scripts/test-affected.sh

# Stress test: mesh every STEP file below a folder and write one table row per
# file (outcome, defects, worst angle, counts, time) to <output>/results.tsv.
# Needs a Release build of MeshStepFileReport; prints the commands if missing.
# --surface, --time-limit, --jobs, --memory-limit; --resume continues a run.
./scripts/stress-test.py <folder> <output> [options] [-- <mesher options>]

# Assert the Key Modules table in this file still matches the code.
# Runs automatically as the first step of refactor-check.sh.
./scripts/check-docs.sh

# Assert nothing in Meshing/Core/3D/General/ includes RCDT/ (the shared layer
# stays algorithm-agnostic). Also runs from refactor-check.sh.
./scripts/check-layers.sh
```

## Examples

One executable per `.cc` file under `src/Examples/`, built to the same path under `build/`. `./scripts/check-docs.sh` asserts this list matches the sources.

2D executables in `build/src/Examples/2D/`:
- `SimpleDelaunay2D` - Unconstrained Delaunay of points on a circle
- `RectangleWithHole2D` - Rectangle with a rectangular hole
- `RectangleWithCrack` - Rectangle with a crack
- `NearCoincidentConstraintEdges` - Crack whose two walls nearly coincide
- `SquareWithCircularHole` - Square with circular holes
- `SquareWithInternalCircles` - Circles as internal constraints, not holes
- `SquareWithCircleAndTwinEdges` - Circular hole near a twinned edge pair
- `FullyPeriodicSquare` - All four edges twinned in two pairs
- `ManyCirclesInSquare` - Stress: 25 circular holes
- `NestedConcentricRings` - Stress: four concentric internal circles
- `SpiralChannel` - Stress: three-turn rectangular spiral
- `StarPolygon` - Stress: tip angles under 10°
- `ThinSliverDomain` - Stress: 100:1 rectangle with a thin hole
- `MeshStepFile2D` - Mesh a 2D STEP sketch

3D surface executables in `build/src/Examples/3D/Surface/`:
- `CylinderSurfaceMesh` - Cylinder with a seam edge
- `BoxWithHoleSurface` - Box with a cylindrical hole
- `TorusSurfaceMesh` - Closed genus-1 surface, no boundary edges
- `SaddleSurfaceMesh` - Stress: hyperbolic paraboloid
- `HexNutSurfaceMesh` - Stress: M8 hex nut
- `HexNutChamferedSurfaceMesh` - Chamfered hex nut (OPE-173 reproduction)
- `SharpCreaseBracket` - Stress: acute dihedral crease
- `ThinFinSurfaceMesh` - Stress: 100×10×0.5 fin
- `ThinCapBoxSurface` - A curve closer to another surface than its protecting balls are wide
- `SteppedCylinderSurfaceMesh` - Two near-equal cylinders, plain and as a composite surface
- `ThinStripBoxSurface` - Strips 0.01 wide flat between wide faces, meshed with and without automatic composites
- `ZFoldSurface` - A strip folded between two faces 0.004 apart, narrower than the minimum feature width; every defect is flagged below it
- `MeshStepFile3DSurface` - Mesh any 3D STEP file

3D volume executables in `build/src/Examples/3D/Volume/`:
- `CreateBox` - Plain box
- `BoxWithHole` - Box with a cylindrical hole
- `ThinCapBoxVolume` - Volume counterpart of `ThinCapBoxSurface`
- `MeshStepFile3DVolume` - Mesh any 3D STEP file
- `MeshStepFileReport` - Mesh one STEP file, surface or volume, and write its figures to a report file; `scripts/stress-test.py` runs it over a folder

The STEP examples take `<step-file> [--composite <id>=<face>,<face>,...]... [--minimum-feature-width <width>] [--maximum-element-size <size>] [--chord-tolerance <distance>] [--maximum-insertions <count>]` (parsed by `MeshingOptions`, printed by `BoundaryDefectPrinter`; `MeshStepFileReport` takes `<surface|volume> <step-file> <report-file>` before the same options); each `--composite` names a group of CAD faces meshed as one surface (`CompositeTopologyBuilder`), and `--minimum-feature-width` sets the narrowest feature the mesh resolves. `--maximum-element-size` bounds curve segments, triangles and tetrahedra (`SurfaceMesh3DQualitySettings::maximumElementSize`); reaching the insertion cap with elements still larger is an error. `SteppedCylinderSurfaceMesh` takes every option but `--composite`. Every run prints the surfaces narrower than that width. Real parts live in `src/Examples/3D/STEP/`.

View output with ParaView: `paraview output.vtu`

## Architecture

### Key Modules
Class names and module paths in this table are written in backticks, and `./scripts/check-docs.sh` asserts every one of them still exists. Keep the backticks when editing a row.

| Module | Status | Purpose |
|--------|--------|---------|
| `Common/` | live | Types, the typed IDs `NodeId`, `ElementId` and `SegmentId` (`Identifier`), `BoundingBox2D`, `DisjointSets` (union-find over indices), exceptions |
| `Geometry/2D/` | live | 2D geometric entities (`ICorner2D`, `IEdge2D`) — Base and OpenCascade implementations |
| `Geometry/3D/` | live | 3D geometric entities (`ICorner3D`, `IEdge3D`, `ISurface3D`) — Base and OpenCascade implementations |
| `Topology/` | live | 3D topological relationships (`Corner3D`, `Edge3D`, `Surface3D`, `Topology3D`, `Volume3D`). `SeamCollection` records which edges are seam twins of a periodic surface. `CompositeTopologyBuilder` derives a topology in which caller-named groups of faces act as one surface: the edges and corners inside a group are dropped, and `CompositeSurfaceCollection` maps each member face to its composite id (OPE-259). It also extends a topology that already has composites, keeping each existing one whole (OPE-257). `SlitTopologyBuilder` derives a topology without the two surfaces of each slit (two identical faces lying on each other, facing opposite ways), joining the edges and corners on either side (OPE-301). The CAD geometry is never changed |
| `Topology2D/` | live | 2D topological relationships |
| `Meshing/Core/2D/` | live | 2D Delaunay and refinement: `Delaunay2D`, `ConstrainedDelaunay2D`, `ShewchukRefiner2D` with its `ShewchukQualityController2D` |
| `Meshing/Core/2D/General/` | live | Shared 2D layer: `MeshingContext2D`, `MeshOperations2D`, `MeshQueries2D`, `BoundaryDiscretizer2D`, `ConstraintChecker2D`, `MeshVerifier2D`, `NodeGrid2D` (nodes binned for box queries, behind the encroachment search), and the geometry and quality utilities `GeometryUtilities2D`, `ElementGeometry2D`, `ElementQuality2D` |
| `Meshing/Core/2D/Periodic/` | live | Periodic 2D meshing, kept for future periodic mesh generation: `TwinManager2D`, `BoundarySplitSynchronizer2D`, `PeriodicMeshData2D`, `PeriodicOffsetTable2D`, `PeriodicDomain2D` |
| `Meshing/Core/3D/General/` | live | Shared 3D infrastructure: `MeshingContext3D`, `MeshOperations3D`, `MeshQueries3D`, `BoundaryDiscretizer3D` (samples corners and edges into the initial points), geometry and quality utilities, `ExactArithmetic3D` (always-exact expansion arithmetic, the fallback of the predicates), `OrientationDeterminant3D` (the adaptive fast/exact orientation determinant both `RobustPredicates3D` and `RegularPredicates3D` build on), `OrthocenterCache` (tetrahedron orthocenters reused while their vertices are unchanged; restriction asks for the same ones many times), and the surface-side pieces any 3D mesher can reuse: `SurfaceTessellation` (one CAD surface's trimmed patch sampled onto a jittered UV grid that keeps every cell a trim curve passes through, so faces narrower than a cell are seen; the surface's own trim-following triangulation is added only where the trim curves are not known) over `TriangleSoupIndex` (the uniform grid answering the exact segment-crossing query), `BoundingBoxTree` (which boxes lie near a point or along a segment: the surfaces, corners and balls near a protecting ball, and the surfaces a dual edge can cross; OPE-308), `SurfaceProjector` (point-against-surface queries), `RegularConflictRegion` (the conflict region of a point in the weighted triangulation), `WeightIncreaseRegion` (the tetrahedra that raising a vertex's weight destroys, grown as the weight rises; OPE-292), `SurfaceMeshSmoother` with its `TetrahedronQualityGuard`, `SliverPerturber` (moves sliver vertices with the connectivity fixed, after smoothing; OPE-221) and `SurfaceNodeClassification` (which nodes are fixed and which face each projects onto, shared by both), `SliverSwapper` (removes the slivers left on the extracted volume mesh by edge removal and 2-3 flips, nodes and boundary fixed; OPE-287), `SliverFinder` (the worst-first sliver list both share), `UnreferencedNodeRemover` (drops the output nodes nothing references and renumbers the rest), `NonIncidentSurfaceDistance` (gap from a corner or curve point to the nearest surface sharing no corner with it), `CoincidentSurfaceFinder` (the surfaces that lie on each other, split into slits and others; `RCDTMesher` runs it first, removes the slits unless `removeSlits` is off, and refuses the others, OPE-301) over `NearbySurfaceIndex` (which surfaces a point may lie on, without projecting it), `NarrowSurfaceFinder` (the surfaces on which two boundary curves come closer than the minimum feature width; `RCDTMesher` runs it before protection and reports them in `BoundaryDefectReport3D`), `NarrowSurfaceGrouper` (merges each narrow surface with the neighbours it continues flat into a composite surface, measured by `EdgeWedgeAngle`, and one at most 1/20 of the minimum feature width wide with its flattest neighbour when none is flat, OPE-304; `RCDTMesher` then meshes the merged topology, unless `compositeNarrowSurfaces` is off) and `MeshSnapshotWriter` (numbered debug snapshots, see Debugging). The explicit sizing field `SizingField3D`, built by `SizingFieldBuilder3D` from `LocalFeatureSize3D`, is tested but has no consumer (OPE-181) |
| `Meshing/Core/3D/RCDT/` | live | Ambient-space RCDT mesher, CGAL Mesh_3's design (OPE-186). `RCDTMesher` implements both `ISurfaceMesher3D` and `IVolumeMesher3D` on one pipeline: `ProtectingBallPlacer` places the protecting balls on corners and curves (CGAL's `Protect_edges_sizing_field`), none smaller than `SurfaceMesh3DQualitySettings::minimumFeatureWidth` / 2.1 (default 1e-3 of the model's bounding-box diagonal), `CurveSegmentBuilder` records the curve segments between them, the weighted ambient tetrahedralization is seeded with them, then `SurfaceDelaunayRefiner` refines restricted facets (CGAL's `Refine_facets_3`) and, for a volume, `TetrahedronDelaunayRefiner` refines the tetrahedra inside (CGAL's `Refine_cells_3`) as the level below it, and `SliverExuder` then raises vertex weights to flip slivers out (CGAL's `Slivers_exuder`), undoing any change that alters restriction. `WeightedDualRestriction` decides restriction, its tessellation cell size scaled from `MinimumEdgeLengthEstimator`: a face is restricted iff its weighted dual edge crosses a surface, found on the tessellation of each CAD surface that `Meshing/Core/3D/General/` provides. `SurfaceFacetCriteria` holds CGAL's facet criteria, waived next to protecting balls (`ProtectionExemption`); its same-patch criterion, the audit and the output face ids compare composite ids, so members of one composite count as one surface; both levels insert through the shared regular conflict region in `Meshing/Core/3D/General/`. After refinement, `AmbientTetrahedronClassifier` labels each tetrahedron solid or ambient, `AmbientTetrahedronRemover` strips the ambient ones, `RCDTMeshExtractor` extracts, the shared smoother and sliver perturber in `Meshing/Core/3D/General/` move the nodes, and, for a volume, the shared `SliverSwapper` then swaps the remaining slivers away. `RestrictedFaceAudit` checks each edge's faces against the CAD topology; `BoundaryDefectReporter` hands what it finds to the caller as a `BoundaryDefectReport3D` (`getBoundaryDefects()`), `meshVolume()` refuses an edge missing a face, and `meshSurface()` two faces folded onto each other. `SnapshotGridBuilder` lays RCDT state out for `MeshSnapshotWriter`. There is no RCDT-specific context — state lives in `RCDTMesher`, which owns a `MeshingContext3D`. |
| `Meshing/Core/3D/Surface/` | live | Top-level surface entry point `SurfaceMesher3D`: a thin wrapper around an `ISurfaceMesher3D` (today always `RCDTMesher`), mirroring `VolumeMesher3D`. The per-face UV-space pipeline that used to live here was deleted in OPE-192. |
| `Meshing/Core/3D/Volume/` | live | Initial unconstrained Delaunay tetrahedralization: `Delaunay3D`. Top-level entry point `VolumeMesher3D` |
| `Meshing/Data/` | live | `MeshData2D`, `MeshData3D`, `BoundaryDefectReport3D`, `DiscretizationResult2D`, `DiscretizationResult3D`, `MeshQualitySettings2D`, `Node2D`, `Node3D`, `TriangleElement`, `TetrahedronElement`, `CurveSegmentManager` |
| `Meshing/Interfaces/` | live | Mesher and quality-controller interfaces, split into 2D and 3D subfolders: `IQualityController2D`, `ISurfaceMesher3D`, `IVolumeMesher3D` |
| `Meshing/Connectivity/` | live | Element key types: `EdgeKey`, `FaceKey`, `TetrahedronKey` |
| `Readers/` | live | OpenCASCADE CAD import: `StepReader2D` and `StepReader3D` load a STEP file; `TopoDS_ShapeConverter` turns the shape into geometry and topology |
| `Export/` | live | `VtkExporter` (VTU, for viewing in ParaView), `TsvExporter` (tab-separated tables, the format the goldens are diffed in). Both also write a caller-assembled `VtkGrid` -- points, cells and named fields, so a diagnostic can export without writing a format itself |

### Design Patterns
- **Strategy Pattern**: `ISurfaceMesher3D` / `IVolumeMesher3D` with pluggable implementations (today only `RCDTMesher`), behind `SurfaceMesher3D` / `VolumeMesher3D`
- **Context Pattern**: `MeshingContext2D/3D` manages geometry + topology + mesh lifecycle
- **Friend Classes**: `MeshData2D` ↔ `MeshMutator2D` and `MeshData3D` ↔ `MeshMutator3D` for controlled mutation

### Type Aliases (Eigen-based)
```cpp
using Point2D = Eigen::Vector2d;
using Point3D = Eigen::Vector3d;
```

## Code Conventions

See `.claude/rules/cpp-coding-standards.md` for comprehensive standards. Key points:

- **Headers**: `.h` with `#pragma once`
- **Sources**: `.cpp`
- **Classes**: `CamelCase` (e.g., `ConstrainedDelaunay2D`)
- **Interfaces**: Prefix with `I` (e.g., `ICorner3D`)
- **Members**: `camelCase_` with trailing underscore
- **Constants**: `ALL_CAPS`
- **Formatting**: Microsoft style, 4-space indent, Allman braces

## Debugging & Bug Fixes

When fixing a bug or adding a feature, make the right change — not the convenient one. Do not accumulate code:

- **No patching**: If a bug or feature reveals a structural problem, fix the structure. Do not work around it with local hacks or conditional logic bolted on top of a bad foundation.
- **Architectural changes when needed**: If the correct fix requires refactoring or restructuring, do that. Discuss the plan with the user first, then execute it properly.
- **One change at a time**: Apply a fix, build, and test before trying anything else. Do not layer multiple speculative fixes on top of each other.
- **Reduce a CAD failure to a small example first**: when meshing a CAD file goes wrong, see whether a small example can reproduce that one behaviour (built in code under `src/Examples/`, like `ThinCapBoxSurface`), and debug and fix it there rather than on the full part. It is faster to run and keeps unrelated features out of the way. Check the fix on the original file afterwards. If the example is worth keeping, add it to the Examples list and, where it guards the fix, to a golden tier or a test. If no small example reproduces the behaviour, say so before going on with the full part.
- **Remove failed attempts**: If a fix attempt didn't work, remove it entirely before trying the next approach. Never leave dead or commented-out code behind.
- **Use the debugger to investigate**: An lldb debugger is available via MCP; run it on the Debug build in `build-debug/` (see Build & Run). Prefer it over adding `spdlog` statements — use breakpoints, backtraces, and expression evaluation to inspect state. Only add permanent `spdlog` calls when they provide ongoing diagnostic value beyond a single debugging session. (`SPDLOG_LEVEL=debug` is set by default.)
- **Use the LSP for symbol work**: clangd is configured (it finds `build/compile_commands.json` automatically). Use `findReferences`, `goToDefinition`, and `incomingCalls` to trace a symbol rather than grepping for its name — grep matches text, the LSP matches symbols, and it sees overloads, templates, and aliases that a name search misses. The first query after a cold start returns nothing while it indexes; repeat it once.
- **No temporary scaffolding**: Do not add temporary assertions, diagnostic tests, or throwaway log statements. Remove any that were added during investigation once the bug is resolved.
- **Tests must be intentional**: Only add a test if it covers a real scenario worth keeping permanently. Do not add tests just to verify a fix during debugging. (Characterization tests written during a refactor are the one exception — see Refactoring below.)
- **Mesh integrity checks are 2D-only**: `CHECK_MESH_EACH_ITERATION=1` enables per-iteration mesh consistency checks in the 2D path (`ShewchukRefiner2D`). **It does nothing in 3D**, and setting it on a 3D run verifies nothing. The 3D verifier it used to drive had no callers and was removed (OPE-208); `git show ff3fec6:src/Meshing/Core/3D/General/MeshVerifier3D.cpp` has it if a checked version is ever wanted. Treat any older claim of "suite green with `CHECK_MESH_EACH_ITERATION=1`" on an RCDT model as evidence of nothing.
- **Snapshots while meshing**: `EXPORT_MESH_EACH_ITERATION=1` writes a numbered series of meshes, in 2D and 3D. In 3D, `MeshSnapshotWriter` writes `rcdt_<sequence>_<label>` as VTU and TSV; `EXPORT_MESH_EVERY_N` sets the insertion stride (default 1) and `EXPORT_MESH_DIRECTORY` the output folder (default: the working directory). Debug flags are listed in `src/Common/DebugFlags.h`.

## Refactoring

Refactoring means changing structure while behaviour stays identical. It is a different activity from bug fixing and carries a different standard of proof: passing tests do not show that a mesh came out the same.

- **Prove it, don't assert it**: run `./scripts/refactor-check.sh` before and after the change. It meshes representative models and diffs every `.tsv` (`TsvExporter` output) against `tests/golden/`. The `.vtu` files are for viewing and are not compared, so `VtkExporter` can gain or change fields without moving a golden. If a golden changes, the change is not a refactor — stop and report which model moved and how.
- **Re-blessing is a decision, not a step**: `--accept` overwrites the goldens and is only for a behaviour change that was discussed and intended. Never run it to make a failing check pass.
- **No smuggling**: never fix a bug, adjust a tolerance, or change a concept's meaning in the same step as a structural move. If the refactor exposes a bug, say so and leave it — a separate change fixes it afterwards.
- **Inventory before editing**: for any move, split, or rename, first list every call site with the LSP (`findReferences`, `incomingCalls`) rather than grep, and propose the seam. Agree on the seam before touching files.
- **One move per step**: extract, build, `ctest --test-dir build/tests -j$(nproc) -LE slow`, then `./scripts/refactor-check.sh`. Only then start the next move.
- **Offer a checkpoint at each green step**: build clean, fast tests green, goldens unchanged. Say so and offer the commit — a multi-step refactor left uncommitted makes "remove failed attempts entirely" impossible to carry out, because a bad step can no longer be separated from the good ones.
- **Branch before speculating**: if an extraction may not work out, start it on a scratch branch or `git stash` first, so abandoning it is one command rather than manual reconstruction.
- **Delete the old shape**: the pre-refactor code goes in the same step. Never leave the old path beside the new one, behind a flag, or commented out.
- **Characterization tests are allowed**: a test written to pin existing behaviour so it can be restructured safely is worth keeping permanently, and is the exception to "Tests must be intentional" above.
- **Full tier before finishing**: end with `TIER=full ./scripts/refactor-check.sh` and the complete `ctest --test-dir build/tests -j$(nproc)`. The fast tier does not cover `BoxWithHole` or `SaddleSurfaceMesh`.

## Error Handling

See `doc/Error_Handling.md` for complete guide.

```cpp
// Entity lookups (programming errors)
OPENLOOM_THROW_ENTITY_NOT_FOUND("Node", id)
OPENLOOM_REQUIRE_NOT_NULL(ptr, "name")

// Legitimate "not found" results
std::optional<T> result = tryFind(...);

// Simple success/failure
bool success = tryOperation(...);
```

Exception hierarchy: `Exception` → `GeometryException`, `MeshException`, `TopologyException`

## Dependencies

- **VTK** - Mesh export
- **Eigen3** - Linear algebra
- **OpenCASCADE** - CAD geometry (STEP files)
- **spdlog** - Logging (`SPDLOG_LEVEL=debug|info|warn`)
- **GoogleTest** - Testing

## Documentation

- `doc/Ticket_Workflow.md` - How a ticket goes from spec to merge, and the commands for it
- `doc/Terminology.md` - CAD and mesh terminology glossary
- `doc/Error_Handling.md` - Error handling guide
- `doc/Meshing_Core_Overview.md` - Architecture overview
- `doc/RCDT_Techniques.md` - Every technique the mesher relies on, and why each is there
- `doc/RCDT_Current.md` - The current RCDT algorithm phase by phase, written to compare directly against `doc/History/RCDT_Historical.md`
