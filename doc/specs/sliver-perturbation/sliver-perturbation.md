# Sliver perturbation (OPE-221)

Add a `SliverPerturber` that runs after surface smoothing in volume mode. For each sliver it moves the sliver's vertices to raise the worst dihedral angle: interior vertices move freely, surface vertices move along their CAD surface, and curve and corner vertices stay fixed. The connectivity of the tetrahedra never changes.

## 1. Context

1. Exudation (`SliverExuder`, with re-pumping since `78e5bd7` on `ope-221`) can do no more. The measurements are in the OPE-221 Plane comments.
2. Final meshes on `ope-221`: BoxWithHole worst 5.88°, 49 tets below 15°, 12 below 10°. ThinCapBoxVolume worst 13.06°, 8 below 15°.
3. Most sliver vertices lie on the surface. ThinCapBoxVolume has no interior nodes.
4. An offline prototype that moved vertices without changing connectivity (cylinder vertices held fixed) gave ThinCapBoxVolume 8 → 4 below 15° and BoxWithHole 49 → 26, worst 8.37°.

## 2. Goal

1. Volume meshes from `RCDTMesher::meshVolume()` have a better worst dihedral angle, and fewer tets below `sliverDihedralAngleDegrees`, than without perturbation. This holds on both BoxWithHole and ThinCapBoxVolume.
2. No perturbation move inverts a tetrahedron. No move lowers a surface triangle's smallest angle unless it stays at or above `minAngleDegrees` (default 30°).
3. Every sliver left is either one with no movable vertex, or is counted in an info log line by vertex kind.
4. BoxWithHole run time grows by at most 20% (about 28 s → at most 34 s on this machine).

## 3. Non-goals

1. Moves that change connectivity, and vertex removal from the regular triangulation (CGAL's `update_mesh_topo_change`). These would be a separate spec, written only if the slivers left over justify it.
2. Reaching 15° everywhere. A sliver whose vertices are all curve or corner vertices cannot be reached: 4 in ThinCapBoxVolume, 3 in the BoxWithHole prototype.
3. Surface-only meshing (`meshSurface()`), the 2D path, and changes to `SliverExuder` or `SurfaceMeshSmoother` behaviour.
4. Keeping the final volume mesh Delaunay or regular. Smoothing already gives that up.

## 4. Current state

1. `RCDTMesher::buildSurfaceMesh()` (`src/Meshing/Core/3D/RCDT/RCDTMesher.cpp`) calls `smoothSurfaceMesh()`. In volume mode, that function builds the tetrahedra with `RCDTMeshExtractor::extractTetrahedra()`, calls `SurfaceMeshSmoother::smooth()`, then copies the positions back into `MeshData3D` with `synchronizeNodePositions()`. It returns early when `smoothingIterations == 0`.
2. `SurfaceMesh3D::nodes` is indexed by `NodeId` and holds every live node, interior ones included, until `UnreferencedNodeRemover::remove()` runs.
3. `SurfaceMeshSmoother.cpp` has the file-local `collectFixedNodeIds()` (curve nodes, plus nodes under two faces of one composite) and `buildNodeToFaceMap()`. Surface vertices are re-projected with `SurfaceProjector::projectToSurface()`, which is a CAD projection and expensive.
4. `TetrahedronInversionGuard` checks inversion and the sliver bound for a whole smoothing sweep. `ElementGeometry3D::computeMinimumDihedralAngle()` computes the angle.
5. `tests/Meshing/Core/test_SliverExuder.cpp` sets `smoothingIterations = 0`. It expects the node positions to be identical with and without exudation.
6. Goldens: BoxWithHole and ThinCapBoxVolume are in the full tier of `./scripts/refactor-check.sh`.

## 5. Design

1. **Shared node classification** (a refactor). Move `collectFixedNodeIds()` and `buildNodeToFaceMap()` out of `SurfaceMeshSmoother.cpp` into `Meshing/Core/3D/General/SurfaceNodeClassification.{h,cpp}`:
   `struct SurfaceNodeClassification { std::unordered_set<NodeId> fixedNodeIds; std::unordered_map<NodeId, std::string> nodeToFace; static SurfaceNodeClassification of(const SurfaceMesh3D&, const Topology3D::CompositeSurfaceCollection&); };`
   A node in neither map is interior.
2. **`SliverPerturber`** in `Meshing/Core/3D/General/`:
   `static void perturb(const Geometry3D::GeometryCollection3D&, const Topology3D::CompositeSurfaceCollection&, SurfaceMesh3D& mesh, const std::vector<std::array<NodeId, 4>>& tetrahedra, const SurfaceMesh3DQualitySettings& quality);`
   It reads `sliverDihedralAngleDegrees`, `minAngleDegrees` and `sliverPerturbationPasses`.
   1. Each pass collects the tets below `sliverAngleDegrees`, worst first, with ties broken by element order. It tries their non-fixed vertices in turn and moves at most one vertex per sliver, as `SliverExuder` does. It stops early when a pass moves nothing.
   2. **Candidate moves** for vertex `v`: steps of `s·k`, for `k = 1..GRADIENT_STEPS`, along the numerical gradient of the worst tet's smallest dihedral angle in `v`'s star, with `s = STEP_FRACTION · d` and `d` the distance from `v` to its nearest neighbour. For a surface vertex, the gradient is projected onto the tangent plane (dropped if less than half of it is left), and each moved point is projected onto its surface (`nodeToFace`). There is no fallback direction set. Measured on BoxWithHole, CGAL-style fixed directions cost +27% run time under the "no worse" rule, and without it they ended worse than the gradient alone (36 vs 8 below 15°).
   3. **A move is accepted** only if all of these hold:
      1. no tet in `v`'s star is inverted (orientation sign);
      2. the smallest dihedral angle over `v`'s star strictly rises;
      3. no surface triangle containing `v` ends up below the smaller of its angle before the move and `minAngleDegrees`. An earlier "no worse at all" rule blocked most moves (BoxWithHole 49 → 46), against 49 → 21 with this floor.
      The best accepted candidate on the line wins.
   4. At the end it logs one info line: slivers before and after, worst angle before and after, and the remaining slivers counted by vertex kinds (fixed / surface / interior).
3. **Wiring.** `RCDTMesher::buildSurfaceMesh()` calls `SliverPerturber::perturb()` in volume mode after smoothing and before `synchronizeNodePositions()`, whether or not smoothing ran. The tetrahedra are extracted once and shared by both steps. To do that, restructure `smoothSurfaceMesh()` so it no longer returns early before the perturber.
4. **Setting.** Add `std::size_t sliverPerturbationPasses = 10` (in step 2) to `SurfaceMesh3DQualitySettings` (0 disables perturbation). It is separate from `smoothingIterations`: `SliverExuderTest` needs exudation without moved nodes, and perturbation must not hide behind an unrelated flag.
5. **Budget.** If BoxWithHole goes over +20%, cut `GRADIENT_STEPS` before cutting passes, because later passes reach slivers whose neighbours moved in earlier ones. Measured gradient-only: about +3%.
6. **Invariants.** The surface triangles and tetrahedra connectivity are unchanged. Curve, corner and composite-seam nodes never move. A surface node always ends up on its surface (it projected successfully). The output is bitwise reproducible: no random numbers, and iteration follows element and node order, never `unordered_*` order.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` builds with no new warnings.
2. `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure`: all pass.
3. After step 1 (the refactor), `TIER=full ./scripts/refactor-check.sh` reports all 60 outputs unchanged.
4. New unit test `SliverPerturberTest.RaisesAHandBuiltSliver`: a single flat tetrahedron whose three base nodes are fixed (listed in `edgeNodeIds`) and whose apex is interior. After `perturb()`: the worst angle has risen by more than 1°, the orientation is unchanged, and the base nodes are unmoved.
5. New test `SliverPerturberTest.MovesNeitherCurveNodesNorConnectivity` on the ThinCap box model, perturbation on vs off, smoothing off:
   1. tetrahedra and boundary triangles are identical as sets;
   2. every node in `edgeNodeIds` has the same coordinates;
   3. the worst dihedral angle is strictly higher with perturbation on.
6. New slow test `SliverPerturberTest.ImprovesBoxWithHoleSlivers`: the worst angle and the count below 15° beat the pre-perturbation values (5.88°, 49), with the thresholds set from the measured result. A test that builds a mesh is tagged slow when it takes more than a few seconds.
7. `SliverExuderTest.ThinCapSliversImproveWithoutTouchingTheBoundary` passes with `sliverPerturbationPasses = 0` in its helper.
8. `time ./build/src/Examples/3D/Volume/BoxWithHole`: real time at most 1.2 × the time measured on the step-1 commit, both measured in the same session.
9. `TIER=full ./scripts/refactor-check.sh` after step 3 changes only the BoxWithHole and ThinCapBoxVolume outputs. Everything else stays unchanged. Re-bless with `--accept`.
10. `ctest --test-dir build/tests -j$(nproc) --output-on-failure` (the full suite): all pass.
11. Run `./build/src/Examples/3D/Volume/BoxWithHole` twice in separate directories, then `cmp` the two `BoxWithHole_mesh.nodes.tsv` and `BoxWithHole_mesh.cells.tsv` pairs: they are identical.

## 7. Assumptions

1. The perturber runs on the extracted mesh (`SurfaceMesh3D::nodes`), not in the weighted triangulation. So weights and restriction no longer matter by then, and it can come after `SliverExuder`. CGAL runs perturbation before exudation, but CGAL's version changes connectivity.
2. Sliver means the same thing as in exudation and the smoothing guard: smallest dihedral angle below `sliverDihedralAngleDegrees`.
3. The gradient move follows CGAL's `Dihedral_angle_perturbation` (about 40 steps of 0.05). CGAL's random perturbation is left out, for reproducibility, and so is a fixed-direction substitute, by measurement. The constants are `STEP_FRACTION = 0.05` and `GRADIENT_STEPS = 10`. The default `sliverPerturbationPasses` is 10, like `SliverExuder::MAXIMUM_PASSES`.
4. The surface-triangle floor applies to the triangle's minimum interior angle only. Chord deviation is not checked, the same as in `SurfaceMeshSmoother`, which also moves surface nodes by projection without checking it.
5. The surface normal for the tangent projection comes from the `ISurface3D` of `nodeToFace` at the projected point. A node whose projection fails stays where it is.
6. Moves are applied one vertex at a time, Gauss-Seidel style, not as a sweep. So `TetrahedronInversionGuard`'s simultaneous-move logic is not needed, and the perturber checks only `v`'s star.
7. A star-to-node index is built once per call. The tetrahedra are referenced, not copied.
8. The numerical gradient uses central differences with `h = 1e-3 · d`.
9. The info log line replaces any need for a new `BoundaryDefectReport3D` field. Remaining slivers are not reported to callers.
10. `doc/RCDT_Current.md` and `doc/RCDT_Techniques.md` get a perturbation entry, and the Key Modules row for `Meshing/Core/3D/General/` names `SliverPerturber` and `SurfaceNodeClassification`.
11. The work is one reviewable change of four commits on the existing `ope-221` branch, together with the re-pumping commit.

## 8. Open questions

None. Step 2 settled the fallback (dropped) and the surface-triangle rule (the `minAngleDegrees` floor). The measurements are in the OPE-221 comments.

## 9. Implementation steps

1. **Refactor**: extract `SurfaceNodeClassification` from `SurfaceMeshSmoother.cpp` and make the smoother use it. Check: criteria 1, 2 and 3. Offer a commit.
2. **Add `SliverPerturber`**, `RaisesAHandBuiltSliver` and the `sliverPerturbationPasses` setting (default 10; `perturb()` reads it). Not wired into `RCDTMesher` yet. Check: criteria 1, 2 and 4, plus goldens unchanged (criterion 3). Done: the fallback was measured and dropped, and the triangle rule became the `minAngleDegrees` floor.
3. **Wire it into `RCDTMesher::buildSurfaceMesh()`** after smoothing, sharing the extracted tetrahedra. Set `sliverPerturbationPasses` to 0 in `SliverExuderTest`, and add `MovesNeitherCurveNodesNorConnectivity`. Check: criteria 2, 5, 7, 8, 9 and 11. Re-bless BoxWithHole and ThinCapBoxVolume.
4. **Add `ImprovesBoxWithHoleSlivers`** with the measured thresholds, and update the docs (Assumption 10). Check: criteria 6, 10, and `./scripts/check-docs.sh` OK. Record the final numbers on OPE-221.
