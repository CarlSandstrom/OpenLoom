# Narrow surfaces: Stage 03

Each surface's restriction stand-in mesh gets a second set of triangles: a BRepMesh triangulation that follows the trim curves, reached through a new `ISurface3D` method and added to the jittered UV grid. Restriction then sees faces narrower than a grid cell, such as the 0.02 step ring of `SteppedCylinderSurfaceMesh 10.02`.

- Status: implemented 2026-12-14 on `ope-257-stage-03`; measurements in the plan's Behavior Baseline
- Stage: 03 of 03. Parent plan: [narrow-surfaces-plan.md](narrow-surfaces-plan.md). Plane: OPE-257
- Branch: `ope-257-stage-03`, cut from `main` after PR #87 (stage 02) merges
- Updated: 2026-12-13

## 1. Context

1. `SurfaceTessellation` samples a jittered grid over each surface's whole UV rectangle, with cell = 0.5 × minimum edge length. The stepped cylinder's step face is 28.3 across in UV, so its cell is 0.17, against a ring 0.02 wide. The ring gets no stand-in triangles, which leaves 1,500 faces missing.
2. A uniformly finer grid fixes the stepped cylinder but ran out of memory on clip-4 (about 11 GB).
3. Measured with scratch code (since reverted): the grid plus a BRepMesh triangulation at deflection 0.03 × cell is clean on every valid model. BRepMesh alone fails on symmetric planar faces. At 0.1 × cell, the stepped cylinder gets 4 excess faces. Plan, Context and memory `project_ope257_thin_strip_faces` have the numbers.

## 2. Goal

1. `SteppedCylinderSurfaceMesh 10.02` has 0 boundary defects in both of its runs.
2. No valid model gains defects, and each Behavior Baseline model runs in at most 1.5× its baseline Release time.
3. `Meshing/Core/3D/General/` still depends on no OpenCascade header. It reaches the triangulation only through `ISurface3D`.
4. The CAD shape is never written to: BRepMesh meshes a copy of the face.

## 3. Non-goals

1. Removing or changing the grid: the jitter, the sample cap of 400, and the cell factor of 0.5 all stay.
2. A restriction resolution that changes during a run (reverted in OPE-172). The triangulation is built once, in `SurfaceTessellation::build`.
3. clip-4 face_17 (a ball-floor problem at 17.5° folds) and Flanged_Housing, which is invalid CAD.
4. Any change to how surfaces other than OpenCascade ones behave.

## 4. Current state

1. `SurfaceTessellation::build(surface, targetCellSize)` (`src/Meshing/Core/3D/General/SurfaceTessellation.cpp`):
   - `sampleSurface` samples the grid, and `emitTriangles` keeps a cell if any of its corners is inside the trim.
   - Its output, `ParameterizedTriangles`, goes into `triangles_.build(...)` and `triangleParameters_`.
   - `findCrossingNearest` interpolates UV from `triangleParameters_` by barycentric weights.
2. `WeightedDualRestriction` (`src/Meshing/Core/3D/RCDT/`):
   - It builds one tessellation per topology surface, with `cellSize_` = `TESSELLATION_CELL_SIZE_FACTOR` (0.5) × `minimumEdgeLength`.
   - It refines each crossing onto the CAD surface, seeded from the crossing's UV (`refineAlongDualSegment`).
   - It accepts a crossing only inside the trim (`isWithinTrimmedPatch`).
3. `ISurface3D` (`src/Geometry/3D/Base/ISurface3D.h`):
   - It has no triangulation method.
   - Its optional capabilities have defaults in `ISurface3D.cpp`: `getPrincipalCurvatures` returns `nullopt` and `isUVWithinTrimmedBoundary` returns `true`.
4. `OpenCascadeSurface` (`src/Geometry/3D/OpenCascade/`) wraps `TopoDS_Face face_`, which shares its `TShape` with the solid read by `TopoDS_ShapeConverter`. TKMesh is not linked in `src/Geometry/3D/OpenCascade/CMakeLists.txt`; the 7.9.2 library is at `~/lib/opencascade/lib/libTKMesh.so`.
5. Nothing in `src/` reads or writes OCC triangulations, and 3D meshing is single-threaded.
6. Tests:
   - `tests/Meshing/Core/test_SurfaceTessellation.cpp` builds mock surfaces, among them `MockSpikeSurface` and the `Crosses_CoarseTargetCellSizeMissesNarrowSpike` test.
   - `tests/Geometry/test_OpenCascadeSurface.cpp` builds faces with `BRepBuilderAPI_MakeFace`.
7. `scripts/refactor-check.sh` runs each example in the `FULL_EXAMPLES` list without arguments. `SteppedCylinderSurfaceMesh` defaults to `radius1` = 10.2 and is in no tier.

## 5. Design

1. **Interface.** `ISurface3D.h` gains:
   ```cpp
   struct SurfaceTriangulation
   {
       std::vector<Meshing::Point3D> points;
       std::vector<Meshing::Point2D> parameters;       // one per point
       std::vector<std::array<size_t, 3>> triangles;   // indices into points
   };
   /// Triangulation of the trimmed patch with chordal deviation at most
   /// deflection; nullopt when the surface cannot provide one. Default: nullopt.
   virtual std::optional<SurfaceTriangulation> triangulateTrimmedPatch(double deflection) const;
   ```
   The default lives in `ISurface3D.cpp`, beside the other defaults. Mock and analytic surfaces keep the grid alone, as they do today.
2. **The OpenCascade implementation.** `OpenCascadeSurface::triangulateTrimmedPatch`:
   - It makes `BRepBuilderAPI_Copy(face_)`, runs `BRepMesh_IncrementalMesh(copy, deflection, /*isRelative=*/false)` with the default angular deflection, single-threaded, then reads `BRep_Tool::Triangulation(copy, location)`.
   - Points are `Node(i)` transformed by `location`; parameters come from `UVNode(i)`; triangles are converted to 0-based indices.
   - The copy is discarded, so `face_` and the shared solid get no triangulation and no edge polygons.
   - **Failure:** if the mesher does not finish, the triangulation is null or empty, or it has no UV nodes, it logs `spdlog::warn` naming the face id and the deflection, then returns `nullopt`.
3. **The union.** `SurfaceTessellation::build`:
   - After `emitTriangles`, it calls `surface.triangulateTrimmedPatch(TRIM_FOLLOWING_DEFLECTION_FACTOR * targetCellSize)`, with `TRIM_FOLLOWING_DEFLECTION_FACTOR = 0.03`.
   - It appends the triangles and their per-vertex parameters after the grid's, then builds `triangles_` once.
   - If the call returns `nullopt`, it keeps the grid alone and logs nothing; the OpenCascade surface has already warned.
   - The constant's comment records why the value is 0.03: at 0.1, the two stand-ins' chords disagreed about which side a sliver's centre lay on.
4. **Invariants.**
   - The grid's triangles are the same as today, in the same order.
   - Trim-following triangles never cross a periodic seam, because BRepMesh duplicates seam nodes. UV interpolation inside one of its triangles is therefore continuous without unwrapping.
   - The crossing's UV is only a seed for `refineAlongDualSegment`, and acceptance still checks the true trim. Small differences between BRepMesh UV and the grid's UV cannot change which surface accepts a crossing.
5. **Why the union and not BRepMesh alone.** BRepMesh splits a planar face into a few triangles, whose edges fall on symmetry lines, where the dual edges cross exactly (OPE-169). The jittered grid covers those crossings; the trim-following triangles cover faces narrower than a cell.
6. **Guard.** Planned as a golden in `FULL_EXAMPLES`. Implemented as the `slow` ctest `RCDTMesherSteppedCylinderTest` (decision 2): the example took ~340 s in Debug.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` builds cleanly, and `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure` passes, including these new tests:
   1. `OpenCascadeSurfaceTriangulationTest.CylinderNodesLieOnSurfaceAndMatchTheirParameters`: every point is within 1e-9 × radius of `getPoint(parameters[i])`, and every triangle centroid is within the deflection plus 1e-9 of the surface (`getGap`).
   2. `OpenCascadeSurfaceTriangulationTest.AnnulusTrianglesStayInsideTrim`: on a plane face with a circular hole, every triangle centroid's UV passes `isUVWithinTrimmedBoundary`, and the total area matches the annulus area within 1%.
   3. `OpenCascadeSurfaceTriangulationTest.LeavesTheFaceUntriangulated`: after the call, `BRep_Tool::Triangulation(face, location)` on the original face is null.
   4. `SurfaceTessellationTest.Crosses_TrimFollowingTriangulationFindsStripNarrowerThanCell`: a mock plane trimmed to a strip 0.02 wide, built with cell 5. Without a triangulation, no crossing is found. With one, the crossing is found and its UV equals the strip's interpolated parameters within 1e-12.
2. `./scripts/check-layers.sh` passes, and `grep -rlE '#include <(BRep|TopoDS|Poly_|Geom)' src/Meshing/Core/3D/General` prints nothing.
3. After implementation steps 1 and 2, `TIER=full ./scripts/refactor-check.sh` reports every output unchanged.
4. Each of these Release commands prints `Boundary defects: 0` for every run, and no triangulation warning:
   - `build-release/src/Examples/3D/Surface/SteppedCylinderSurfaceMesh 10.02` (both runs);
   - `ThinCapBoxSurface`, `SharpCreaseBracket` and every 3D example in `refactor-check.sh`;
   - `MeshStepFile3DSurface` on `Enclosure.step`, `CylinderWithThinBottom.step` and `PartDesignExample-Body.step`.
5. `MeshStepFile3DSurface src/Examples/3D/STEP/clip-4.stp` gives at most 6 / 6 / 122 missing / excess / mismatch.
6. Each run time in criteria 4 and 5 for the Behavior Baseline models is at most 1.5× the plan's Behavior Baseline, measured in Release.
7. After approval: `./scripts/refactor-check.sh --accept` and `TIER=full ./scripts/refactor-check.sh --accept`. Then `TIER=full ./scripts/refactor-check.sh` passes, and so does the full `ctest --test-dir build/tests -j$(nproc)`, including `RCDTMesherSteppedCylinderTest`.
8. `./scripts/check-docs.sh` passes.

## 7. Assumptions

1. The method's name is `triangulateTrimmedPatch` and it returns the indexed `SurfaceTriangulation` struct, declared in `ISurface3D.h` like `PrincipalCurvatures`.
2. The deflection is absolute (`isRelative=false`) at 0.03 × the tessellation cell. BRepMesh's angular deflection stays at its default (0.5 rad), which is what the scratch measurements used; that the scratch used it is unconfirmed.
3. The trim-following triangles are appended after the grid's. Which order the scratch used is unknown, and order can only matter for exact ties in `findCrossingNearest`.
4. `BRepBuilderAPI_Copy` of one face is cheap next to meshing it, and the copy meshes the same as the original would.
5. Seam nodes are duplicated in BRepMesh's UV output, so no trim-following triangle spans a seam. Test 1.1 exercises a periodic face, but it does not assert this directly.
6. A triangulation failure on a valid model counts as a failure of acceptance criterion 4, even if the defects stay at 0, because it means the model ran on the grid alone.
7. The goldens will move: the triangle soup changes for every OpenCascade surface. All 3D goldens are expected to change, and the 2D goldens are not.
8. Scratch output from model runs goes to `build-release/scratch-*`, as the plan says.
9. No OCC triangulation from an earlier run is reused. Each `build` meshes a new copy.

## 8. Open questions

None left. Decided 2026-12-13, all as recommended:

1. **How the tier passes 10.02.** A `FULL_EXAMPLES` entry may carry arguments: `refactor-check.sh` splits the entry into the binary and its arguments, so the entry reads `"3D/Surface/SteppedCylinderSurfaceMesh 10.02"`. The example's default stays 10.2, so its documented plain case is unchanged.
2. **If the tier gets too slow.** Step 4 measures the stepped cylinder in Debug. If it adds more than ~60 s to the full tier, it is guarded by a `slow`-labelled ctest that asserts 0 defects, and stays out of the tier. **Outcome (2026-12-14):** ~340 s in Debug, so the ctest. It meshes length 1 (no cheaper: the ring's circumference sets the cost) and only the as-modelled run, since the composite run had 0 defects before stage 03. Decision 1's script change then had no caller and was not made.
3. **Where `SurfaceTriangulation` lives.** In `ISurface3D.h`, beside `PrincipalCurvatures` and `SurfaceDerivatives`.

## 9. Implementation steps

1. Add `SurfaceTriangulation` and `triangulateTrimmedPatch` with the default `nullopt`. Check: build, `ctest -LE slow`, and `./scripts/refactor-check.sh` all unchanged.
2. Add the `OpenCascadeSurface` implementation and link TKMesh, with tests 1.1–1.3. Check: the tests pass, and `TIER=full ./scripts/refactor-check.sh` is unchanged, since nothing calls the method yet.
3. Make `SurfaceTessellation::build` take the union, with test 1.4. Check: `ctest -LE slow` passes. Then measure criteria 4–6 in Release. **Stop and show a per-model table of defects, insertions, nodes / triangles and time against the Behavior Baseline, and ask before re-blessing.**
4. After approval:
   1. Teach `refactor-check.sh` to accept arguments in an entry.
   2. Add `"3D/Surface/SteppedCylinderSurfaceMesh 10.02"` to `FULL_EXAMPLES` and time it in Debug. If it adds more than ~60 s, use a `slow` ctest instead (decision 2).
   3. Run `--accept` on both tiers.

   Check: criterion 7.
5. Update the docs:
   - `doc/RCDT_Techniques.md`, the stand-in mesh section;
   - `doc/RCDT_Current.md`;
   - the `Meshing/Core/3D/General/` row in CLAUDE.md, saying `SurfaceTessellation` is the grid plus a trim-following triangulation;
   - the plan's Behavior Baseline, Decision Log and Status.

   Check: `./scripts/check-docs.sh`, the full tier and the full ctest all pass.
