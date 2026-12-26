# Sliver swapping (OPE-287)

Add a `SliverSwapper` that runs on the extracted `VolumeMesh3D`, after `SliverPerturber`. It removes slivers by changing tetrahedron connectivity: interior edge removal and the 2-3 flip of an interior face. Every node stays where it is, and the boundary triangles do not change.

## 1. Context

1. The perturber (OPE-221) cannot reach a sliver whose vertices are all fixed. BoxWithHole ends at 8.37° with 21 tets below 15°. ThinCapBoxVolume ends at 13.06° with 8 below 15°, and every one of those 8 has at least 3 curve or corner vertices.
2. An offline float prototype of swapping (TetWild §3.2; Freitag and Ollivier-Gooch 1997) gave these results:
   1. BoxWithHole: 21 → 4 tets below 15°, worst angle unchanged.
   2. ThinCapBoxVolume: 8 → 0 below 15°, worst 16.05°.
   3. clip-4: worst 0.00° → 8.15°.
   Boundary and volume were unchanged in every case (Plane OPE-287 and its comment).

## 2. Goal

1. `RCDTMesher::meshVolume()` meets the thresholds below. BoxWithHole: at most 6 tets below 15°, worst angle at least 8.3°. ThinCapBoxVolume: worst angle above 15°.
2. The swaps change neither the boundary triangles, their face groups, the edge node chains nor the node positions. Every tetrahedron in the output is positively oriented, and the mesh is conforming: each interior face is shared by exactly two tets, and each boundary triangle is a face of exactly one tet.
3. BoxWithHole real time grows by at most 10% over `main` at `2ffb4a5`.
4. The output is bitwise reproducible.

## 3. Non-goals

1. Alternating swaps with perturbation. The perturber keeps working on `SurfaceMesh3D` as it does now.
2. Swaps that touch the boundary: 4-4 swaps of coplanar boundary edges, or flips of a boundary triangle. They gave no gain in the prototype.
3. Vertex insertion or removal, and edge collapse or split (OPE-288).
4. Surface-only meshing, the 2D path, and `SliverExuder`, `SliverPerturber` and `SurfaceMeshSmoother` behaviour.
5. A permanent clip-4 test, which belongs to OPE-283. clip-4 is only checked by hand here.

## 4. Current state

1. `RCDTMesher::meshVolume()` (`src/Meshing/Core/3D/RCDT/RCDTMesher.cpp`) calls the following in order:
   1. `buildSurfaceMesh()`, which smooths and calls `SliverPerturber::perturb()` from `improveNodePositions()`;
   2. `RCDTMeshExtractor::extractVolumeMesh()`;
   3. `groupByComposite()` on `boundaryFaceTriangleIds`;
   4. `UnreferencedNodeRemover::remove()`.
2. `VolumeMesh3D` (`src/Meshing/Data/3D/VolumeMesh3D.h`) holds plain vectors: `nodes`, `tetrahedra` (`std::array<NodeId,4>`), `boundaryTriangles`, plus `boundaryFaceTriangleIds` and `boundaryEdgeNodeIds`. The boundary triangle ids index `boundaryTriangles` only, so the tetrahedra can be rewritten freely.
3. Every tetrahedron in the BoxWithHole, ThinCapBoxVolume and CreateBox goldens has a positive determinant `det[b−a, c−a, d−a]`. CreateBox has no sliver (worst 25.2°).
4. Building blocks:
   1. `RobustPredicates3D::orientationSign()`, which is exact;
   2. `ElementGeometry3D::computeMinimumDihedralAngle()`.
   `SliverPerturber.cpp` has the worst-first sliver list (`findSlivers`) and a node-to-tets index, both file-local.
5. Tests that would see swapping and need `sliverSwapPasses = 0`:
   1. `meshThinCapBox()` in `tests/Meshing/Core/test_SliverPerturber.cpp`. It compares tet sets with perturbation on and off, and swapping would make those sets differ.
   2. `meshThinCapBox()` in `test_SliverExuder.cpp`.
   `VolumeMesher3DBoxWithHoleTest.FewSliversRemain` pins 8.0° and at most 25 tets below 15°.

## 5. Design

1. **Setting.** Add `std::size_t sliverSwapPasses = 20;` to `SurfaceMesh3DQualitySettings`, after `sliverPerturbationPasses`. 0 disables swapping. It gets its own setting because the perturber has one, and tests have to switch the two independently (§4.5).
2. **Class.** `Meshing/Core/3D/General/SliverSwapper.{h,cpp}`:
   `static void swap(VolumeMesh3D& mesh, const SurfaceMesh3DQualitySettings& quality);`
   It reads `sliverDihedralAngleDegrees` and `sliverSwapPasses`, and does nothing if either is 0. It lives in `General/` because it knows nothing of RCDT.
3. **Wiring.** In `meshVolume()`, call it right after `extractVolumeMesh()`, before `groupByComposite()` and `UnreferencedNodeRemover::remove()`. No swap removes a vertex (the edge's ends stay in the new tets), so no node becomes unreferenced.
4. **Adjacency.** At the start, build:
   1. a node-to-tet index (`std::vector<std::vector<std::size_t>>`), updated on every accepted swap;
   2. the sorted node pairs of every boundary-triangle edge;
   3. the sorted node triples of every boundary triangle.
   An edge is interior if it is not in the boundary edge set and its tets form one closed ring. A face is interior if it is not a boundary triangle and two tets share it. The boundary-set test also protects internal boundaries in future multi-phase meshes (memory: multi-phase edges allowed).
5. **Pass.** Collect the slivers, worst first, with ties in tet-index order, and skip any tet an earlier swap in this pass removed. For each sliver, list its candidates in a fixed order:
   1. its 6 edges, in local order (0,1), (0,2), … (2,3), each giving an edge removal when the edge is interior and its ring has at most `MAXIMUM_RING_SIZE = 7` tets, with every triangulation of the ring polygon (Catalan(n−2), 42 at most), enumerated in a fixed recursive order;
   2. its 4 faces, in local order, each giving a 2-3 flip when the face is interior.
   Apply the best acceptable candidate, with ties going to the first in that order. Stop when a pass changes nothing or after `sliverSwapPasses` passes.
6. **Acceptance.** A candidate is acceptable only if every new tet is positive, `det[b−a, c−a, d−a] > 0`, decided exactly as `orientationSign < 0` (Assumption 5), and the smallest dihedral angle over the new tets is strictly greater than the smallest over the tets it replaces. The rule says nothing about the replaced tets, so a flat (orientation 0) or inverted input tet can be swapped away (clip-4 comment). The best candidate is the one with the highest new minimum.
7. **Why this preserves the mesh.** The new tets have the same boundary as the region they replace: the ring polyhedron for edge removal, the bipyramid for a 2-3 flip. All of them are positively oriented, so they tile that region and every new edge lies inside it. So the mesh stays conforming, and no boundary face is touched. Step 2 tests this; it is not assumed.
8. **Storage.** The new tets fill the slots of the removed ones in ascending slot order, and any extras are appended. A 3-2 removal frees one slot. Freed slots are compacted at the end of each pass, keeping the relative order, and the node-to-tet index is rebuilt for the next pass. Each new tet is written in the vertex order its construction gives. That order comes from the parity of the replaced tets' stored order, so a new tet that is not positive is a rejected candidate, never a tet to reorder.
9. **Log.** One info line: slivers before and after, worst angle before and after, the number of edge removals by ring size, and the number of 2-3 flips.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)` builds with no new warnings.
2. `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure` passes.
3. New tests in `tests/Meshing/Core/test_SliverSwapper.cpp`, on hand-built meshes:
   1. `RemovesASliverByThreeTwoFlip`: three tets around an interior edge, one of them a sliver, become two. The sliver is gone and the volume sum is unchanged to 1e-12 relative.
   2. `RemovesASliverByTwoThreeFlip`: two tets sharing a face become three, the same way.
   3. `LeavesBoundaryEdgesAlone`: the same 3-2 configuration, with the edge listed in a boundary triangle, is unchanged.
   4. `RemovesAFlatTetrahedron`: an input tet with `orientationSign == 0` is removed and every output tet is positive (`det[b−a, c−a, d−a] > 0`).
4. New test `SliverSwapperTest.ThinCapKeepsBoundaryAndRaisesWorstAngle`, on the ThinCap model (helper as in `test_SliverPerturber.cpp`), with swapping on and off:
   1. the nodes, `boundaryTriangles`, `boundaryFaceTriangleIds` and `boundaryEdgeNodeIds` are identical;
   2. the tet volume sums agree to 1e-12 relative;
   3. every tet is positive;
   4. every interior face is shared by exactly two tets and every boundary triangle by one;
   5. the worst angle is above 15°.
5. `FewSliversRemain` is tightened to `EXPECT_GE(worst, 8.3)` and `EXPECT_LE(below15Degrees, 6)`, and passes.
6. `TIER=full ./scripts/refactor-check.sh` changes only `BoxWithHole` and `ThinCapBoxVolume`, which are then re-blessed with `--accept`. CreateBox stays unchanged.
7. Run `time ./build/src/Examples/3D/Volume/BoxWithHole` on `main` and on the branch in one session. The branch's real time is at most 1.10 × `main`'s.
8. Run BoxWithHole twice in separate directories, then `cmp` both `.nodes.tsv` and `.cells.tsv` pairs: they are identical.
9. `ctest --test-dir build/tests -j$(nproc) --output-on-failure` (the full suite) passes, and `./scripts/check-docs.sh` reports OK.
10. Run `MeshStepFile3DVolume src/Examples/3D/STEP/clip-4.stp` by hand. The worst angle is above 0° and the boundary audit is clean. Post the numbers on OPE-283; this is not a gate.

## 7. Assumptions

1. Swapping runs on `VolumeMesh3D`, not on `MeshData3D`. The ticket requires the extracted mesh, and nothing after extraction reads the live triangulation's connectivity.
2. "Sliver" means a tet below `sliverDihedralAngleDegrees`, as for the exuder and the perturber.
3. `MAXIMUM_RING_SIZE = 7` and 20 passes come from the prototype. The ring polygon's triangulations are enumerated, not chosen by dynamic programming (Shewchuk's edge removal). At n ≤ 7 that costs little, and it matches what was measured.
4. Acceptance compares the minimum over the replaced tets only, not over a wider neighbourhood, as the prototype did.
5. `RobustPredicates3D::orientationSign()` takes its rows from the last point, so its sign is the opposite of the golden determinant `det[b−a, c−a, d−a]` (§4.3): every golden tet has `orientationSign < 0`. Measured on the BoxWithHole golden (1028 of 1028), and checked by the step 2 tests.
6. The boundary triangles reach the swapper exactly as tet faces: same node triples, in any order. The conformity check in criterion 4 confirms this.
7. The surface mesh (`surfaceMesh_`) is not affected. Nothing reads it in volume mode after `buildSurfaceMesh()`.
8. The prototype measured BoxWithHole's worst angle as unchanged by swapping (8.37°). The 8.3° floor allows for float versus exact differences, not a promised gain.
9. Docs: `doc/RCDT_Current.md` gets a "sliver swapping" entry after perturbation, `doc/RCDT_Techniques.md` gets an entry for the technique, and the Key Modules row for `Meshing/Core/3D/General/` names `SliverSwapper`.
10. This is one reviewable change on branch `ope-287`.

## 8. Open questions

None. These were settled with the recommendations:

1. New tets reuse the removed tets' slots (§5.8), so the golden diff shows only the tets near slivers.
2. If BoxWithHole misses the 6-tet threshold, investigate before relaxing it: diff against the prototype's accepted swaps, since a gap points to the ring ordering or the acceptance rule.
3. The log line does not count the remaining slivers by vertex kind (§5.9). The perturber's line already gives that breakdown before swapping.

## 9. Implementation steps

1. **Setting and an empty class.** Add `sliverSwapPasses` and `SliverSwapper::swap()`, with adjacency and the pass loop but no moves. Set `sliverSwapPasses = 0` in the two test helpers (§4.5). Not wired in yet. Check: criteria 1 and 2, and the goldens unchanged.
2. **Moves.** Add edge removal and the 2-3 flip with the acceptance rule, and the hand-built tests (criterion 3). Check: criteria 1, 2 and 3.
3. **Wire into `meshVolume()`.** Add `ThinCapKeepsBoundaryAndRaisesWorstAngle`, tighten `FewSliversRemain`, and re-bless the two volume goldens. Check: criteria 4 to 8.
4. **Docs and clip-4.** Update the docs (Assumption 9), run the full suite, and check clip-4 by hand. Check: criteria 9 and 10, then post the numbers on OPE-287 and OPE-283.
