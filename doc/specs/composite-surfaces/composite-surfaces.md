# Composite surfaces (OPE-259)

Let the caller name groups of CAD faces that the mesh treats as one surface: edges and corners inside a group get no protecting balls, and every label comparison goes through the group's id, while restriction, projection and smoothing keep using the real faces. The CAD geometry is never changed.

## 1. Context

1. On `Flanged_Housing.step`, cylinders face_1 and face_12 (radius 87, axis along x) meet at x = −170 with their axes 0.0197 apart in y. That leaves two crescents, face_13 and face_6, about 0.0125 wide, with roughly 1,000 of the part's 2,537 boundary defects. No protecting ball can resolve them, and they are below the chord tolerance of 0.1.
2. OPE-258 removed them from the CAD with OCC healing. That was rejected (a mesher must not edit the caller's geometry) and parked on `parked/ope-258-strip-face-remover`. Composite surfaces leave the feature unresolved in the mesh instead, which is within the accuracy the chord tolerance allows.

## 2. Goal

1. `CompositeTopologyBuilder::build` turns a `Topology3D` plus caller-given groups into a `Topology3D` that carries the groups and has no edge or corner inside a group.
2. A model of two cylinders fused with offset axes, meshed with the composite, has no boundary defects, and its output reports the composite's id in place of the four member ids.
3. Both STEP examples accept `--composite <id>=<face>,<face>,...` (repeatable). On Flanged_Housing, with `bore=face_1,face_6,face_12,face_13`, no defect is on `bore`.
4. With no composites, every output is unchanged (goldens).

## 3. Non-goals

1. Detecting groups automatically, and warning about narrow faces. A separate ticket; it needs a width measure for faces a UV grid cannot sample.
2. Checking that a group makes geometric sense (tangent continuity across its internal edges). That is the caller's decision.
3. face_52 (0.133 wide) and the rest of OPE-257, and seams outside composites (the OCC seam ticket).
4. Any change to `GeometryCollection3D`, `ISurface3D` or the OCC readers.

## 4. Current state

1. `Topology3D` (`src/Topology/Topology3D.h`) holds `Surface3D`, `Edge3D`, `Corner3D` and a `SeamCollection`, but has no `getCorner`. `Corner3D` has no getters. `Surface3D` has no getter for its adjacent surfaces or edge loops.
2. Protection follows the topology: `BoundaryDiscretizer3D` discretizes every corner and edge, `ProtectingBallPlacer::place` protects every non-twin, non-degenerate edge (seams included), and `CurveSegmentBuilder` and `RCDTMeshExtractor` read `getAllEdgeIds()`.
3. Label comparisons:
   1. `SurfaceFacetCriteria::findBadness` (same-patch criterion, node `getGeometryIds`).
   2. `RestrictedFaceAudit::buildEdgeToAdjacentSurfaces` and `findNonManifoldEdges`.
   3. `NonIncidentSurfaceDistance::distance` (incidence = shared corner).
   4. `SliverExuder` (rejects a label change).
4. `WeightedDualRestriction` labels each facet with the real face it crosses. `SurfaceMeshSmoother::smooth` re-projects each node onto the first face it appears in (`buildNodeToFaceMap`) and pins nodes on `edgeNodeIds`.
5. Output: `SurfaceMesh3D::faceTriangleIds` and `VolumeMesh3D::boundaryFaceTriangleIds`, keyed by restriction label. Surfaces are smoothed and then renumbered in `RCDTMesher::buildSurfaceMesh`.
6. The examples are `src/Examples/3D/Surface/MeshStepFile3DSurface.cc` and `src/Examples/3D/Volume/MeshStepFile3DVolume.cc`. Test shapes live beside their tests (`tests/Meshing/Core/SaddleShape.cpp`).

## 5. Design

1. `Topology/CompositeSurfaceCollection.{h,cpp}`, modelled on `SeamCollection`:
   1. `add(compositeId, memberSurfaceIds)`.
   2. `const std::string& getCompositeId(const std::string& surfaceId) const`, which returns the surface's own id when the surface is in no group.
   3. `empty()`.
   4. `std::map<std::string, std::vector<std::size_t>> groupByComposite(const std::map<std::string, std::vector<std::size_t>>&) const`, which merges triangle lists keyed by member ids.
2. `Topology3D` takes it as a constructor argument after `seams` (default empty) and adds `getCompositeSurfaceCollection()` and `getCorner(id)`. The getters the builder needs are added to `Corner3D` and `Surface3D`.
3. `Topology/CompositeTopologyBuilder.{h,cpp}`:
   1. `struct CompositeSurface { std::string id; std::vector<std::string> surfaceIds; };`
   2. `static Topology3D build(const Topology3D&, const std::vector<CompositeSurface>&);`
   3. Rules:
      1. An edge is **internal** when it has at least two adjacent surfaces (a seam lists its surface once per side) and all of them map to one composite. That includes members' seam edges and their twins: this is what removes the two seam ends 0.02 apart at x = −170. An open edge, with one adjacent surface, borders the composite and is kept.
      2. Internal edges are dropped, and so are seam pairs that involve them.
      3. A corner is dropped when every edge it connects to is dropped.
      4. Surfaces keep their ids, with their edge, corner and loop lists filtered.
   4. It throws `TopologyException` on any of: an unknown surface; a surface in two groups; fewer than two members; members not connected through internal edges; a composite id equal to a surface id.
4. Consumers compare composite ids:
   1. `SurfaceFacetCriteria`: the same-patch criterion compares `getCompositeId` of the vertices' surfaces.
   2. `RestrictedFaceAudit`: expected and actual counts are keyed by composite id, so `NonManifoldRestrictedEdge::surfaceId` is a composite id.
   3. `NonIncidentSurfaceDistance`: a surface is incident when any member of its composite shares a corner with the point. Without this, the strips (now cornerless) would cap the neighbouring balls at the minimum size.
   4. `SurfaceMeshSmoother::smooth` takes the collection and pins every node that appears under two face ids of one composite.
   5. `RCDTMesher` replaces `faceTriangleIds` with `groupByComposite(...)` after smoothing and before renumbering, and `boundaryFaceTriangleIds` right after `extractVolumeMesh`.
5. Labels stay real face ids up to that point. `restrict`, the inserted nodes' geometry ids and the smoother's projection need a real `ISurface3D`, and a composite has none.
6. The examples parse `--composite` with `src/Examples/3D/CompositeSurfaceArguments.{h,cpp}` (linked into both; now `MeshingOptions` and `BoundaryDefectPrinter`). They pass `CompositeTopologyBuilder::build(converter.getTopology(), ...)` to the mesher. After meshing, they print `composite <id>: <n> boundary defects` from `getBoundaryDefects()`.
7. Invariants:
   1. With an empty collection, every call path behaves as today.
   2. Every edge and corner id that a surface references exists.
   3. No dropped edge is protected or discretized.

## 6. Acceptance criteria

1. `cmake --build build -j$(nproc)`: no new warnings in touched files.
2. New fast tests `CompositeTopologyBuilderTest.*`, on a fused box pair. Expected:
   1. internal edges, corners and seams are dropped, and edges on the composite's border are kept;
   2. each of the five invalid inputs in 5.3.4 throws `TopologyException`.
3. New test `RCDTMesherOffsetCylindersTest.CompositeHasNoBoundaryDefects`. The model, in `tests/Meshing/Core/OffsetCylindersShape.cpp`, is two solid cylinders of radius 2 and length 60, along x, fused end to end, with the second axis offset 0.005 in y. The part's own proportions (radius 87, offset 0.0197) were measured unusable: at 0.0197 `Delaunay3D` throws on a hidden vertex, and at 0.01 the test takes 208 s in Debug. The ball floor is a fixed fraction of the bounding-box diagonal, so cost follows circumference over diagonal; the thin pair takes 8.6 s, with crescents at 0.04 of the floor (0.02 on the part). The tests carry the `slow` label. Expected: `getBoundaryDefects()->defects` is empty, and `faceTriangleIds` holds the composite id and no member id.
4. New test `RCDTMesherOffsetCylindersTest.WithoutCompositeHasBoundaryDefects`: the same model without a composite gives at least one defect (characterises the problem).
5. `ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure`: all pass.
6. `TIER=full ./scripts/refactor-check.sh`: no golden moves.
7. Release run: `MeshStepFile3DSurface src/Examples/3D/STEP/Flanged_Housing.step --composite bore=face_1,face_6,face_12,face_13` prints `composite bore: 0 boundary defects`. The defect line and time are recorded on OPE-259 against 230 missing / 2,307 mismatch / 462 s.
   **Not met, accepted.** Measured: 152 missing / 0 excess / 1,363 mismatch in 463 s, `composite bore: 101 boundary defects`. All 1,022 bore defects at the crescents (x = −170) are gone. The 101 are on face_1 at x from −145 to −65, near `edge_14`/`edge_113` (the curves that touch, OPE-249) and the features face_1 meets there; the baseline had 98 in the same place, so they are not the composite's and stay with OPE-257. A first run gave 208: the builder also dropped `edge_4` and `edge_6`, open edges of face_1 with one adjacent surface, which 5.3.3.1 now excludes (an internal edge has at least two sides).
8. `./scripts/check-docs.sh`, `./scripts/check-layers.sh` and `ctest --test-dir build/tests -j$(nproc) --output-on-failure`: all pass.

## 7. Assumptions

1. The groups are given explicitly by the caller (your choice 1a). Face ids are the converter's `face_N`, stable for a given file.
2. Members' seams are dropped by the internal-edge rule (your choice 2a). Restricting and smoothing a periodic face without a protected seam is untried; the end of step 3 measures it.
3. The output reports the composite id (your choice 3a), assigned after smoothing.
4. Invalid groups throw `TopologyException` (your choice 4a).
5. A node touching two faces of one composite is pinned during smoothing, rather than projected onto either face.
6. `SliverExuder` keeps rejecting any change of label, even between members. This is conservative, and accepting the change would leave stale member labels in the restricted-face map.
7. The discretizer's seed points on member faces, the strips included, stay.
8. Topology volumes are not copied by the builder; `Topology3D` never reads them.
9. The examples' per-composite defect line is new output, added so that criterion 6.7 can be checked.
10. Doc updates: the `Topology/` and `Meshing/Core/3D/RCDT/` rows of `CLAUDE.md`, `doc/RCDT_Current.md` (same-patch criterion), and `doc/Example_Authoring_3D_Surface.md` (STEP import).
11. Per `CLAUDE.md`: no commits unless asked, and the branch `ope-259` is created only after you agree.
12. If the offset-cylinder model has no defects without the composite (criterion 6.4), the offset is scaled down until it does. Applied in step 2: see criterion 6.3 for the model chosen and why. If no offset does, 6.4 is dropped and only 6.3 is kept, which says so: the model still covers the composite path, only not the defect it fixes.
13. If the measurement at the end of step 3 shows restriction holes along the dropped seams, work stops and is reported before step 4. Keeping the seams brings back the 0.02 corner pair, and the fix belongs with the OCC seam ticket.
14. Border edges between two composites stay protected, as the rule in 5.3.3.1 gives: each composite is still a distinct surface in the mesh.

## 8. Open questions

None remaining. The three raised while drafting were settled by taking their recommendations (assumptions 12–14).

## 9. Implementation steps

1. Add the getters (`Topology3D::getCorner`, `Corner3D`, `Surface3D`), `CompositeSurfaceCollection`, and `Topology3D`'s new argument. Check: build, criterion 6.5, and 6.6 unchanged.
2. Add `CompositeTopologyBuilder` with its tests, and `OffsetCylindersShape` with test 6.4. Check: 6.2, 6.4 (assumption 12).
3. Composite comparisons in `SurfaceFacetCriteria`, `RestrictedFaceAudit` and `NonIncidentSurfaceDistance`, one commit each. Check: 6.5 and 6.6 after each. Then mesh the model with the composite and report its defects, and any holes along the dropped seams, before going on (assumption 13).
4. Smoother pinning, and grouping of the output face ids in `RCDTMesher`. Add test 6.3. Check: 6.3, 6.5, 6.6.
5. `--composite` in both examples, the per-composite defect line, and the Flanged_Housing run. Check: 6.7, recorded on OPE-259.
6. Docs (assumption 10). Check: 6.8.
