# Meshing Core Module Overview

**Last Updated:** 2026-12-06

## Purpose

The `src/Meshing/Core` module implements constrained Delaunay triangulation for 2D and 3D meshes. 2D meshing uses Bowyer-Watson incremental insertion with constraint edge recovery. 3D surface and volume meshing use the Restricted Constrained Delaunay Triangulation (RCDT) algorithm operating in ambient 3D space.

## Directory Organization

```
src/Meshing/Core/
├── 2D/                                  # 2D meshing algorithms
│   ├── Delaunay2D.{h,cpp}
│   ├── ConstrainedDelaunay2D.{h,cpp}
│   ├── ShewchukRefiner2D.{h,cpp}
│   ├── ShewchukQualityController2D.{h,cpp}
│   ├── General/                         # Shared 2D context, operations, geometry
│   │   ├── MeshingContext2D.{h,cpp}
│   │   ├── MeshOperations2D.{h,cpp}, MeshQueries2D.{h,cpp}, MeshVerifier2D.{h,cpp}
│   │   ├── BoundaryDiscretizer2D.{h,cpp}, ConstraintChecker2D.{h,cpp}, NodeGrid2D.{h,cpp}
│   │   ├── ElementGeometry2D.{h,cpp}, ElementQuality2D.{h,cpp}, GeometryUtilities2D.{h,cpp}
│   │   └── GeometryStructures2D.h, MeshDebugUtilities2D.{h,cpp}
│   └── Periodic/                        # Periodic 2D meshing (twinned boundaries)
│       ├── TwinManager2D.{h,cpp}, BoundarySplitSynchronizer2D.{h,cpp}
│       └── PeriodicDomain2D.{h,cpp}, PeriodicMeshData2D.{h,cpp}, PeriodicOffsetTable2D.{h,cpp}
├── 3D/
│   ├── General/                         # Shared 3D context, operations, geometry
│   │   ├── MeshingContext3D.{h,cpp}
│   │   ├── MeshOperations3D.{h,cpp}
│   │   ├── MeshQueries3D.{h,cpp}
│   │   ├── ElementGeometry3D.{h,cpp}
│   │   ├── BoundaryDiscretizer3D.{h,cpp}
│   │   ├── RegularConflictRegion.{h,cpp}, WeightIncreaseRegion.{h,cpp}
│   │   ├── SurfaceTessellation.{h,cpp}, TriangleSoupIndex.{h,cpp}, BoundingBoxTree.{h,cpp}, SurfaceProjector.{h,cpp}
│   │   ├── SurfaceMeshSmoother.{h,cpp}, TetrahedronQualityGuard.{h,cpp}, UnreferencedNodeRemover.{h,cpp}
│   │   ├── ExactArithmetic3D, OrientationDeterminant3D, RobustPredicates3D, RegularPredicates3D, OrthocenterCache
│   │   ├── NonIncidentSurfaceDistance, LocalFeatureSize3D, SizingField3D, SizingFieldBuilder3D
│   │   └── MeshSnapshotWriter.{h,cpp}
│   ├── Surface/                         # Top-level surface mesher
│   │   └── SurfaceMesher3D.{h,cpp}
│   ├── Volume/                          # Top-level volume mesher + initial tetrahedralization
│   │   ├── Delaunay3D.{h,cpp}
│   │   └── VolumeMesher3D.{h,cpp}
│   └── RCDT/                            # Ambient-space RCDT mesher — the only algorithm
│       │                                # behind ISurfaceMesher3D/IVolumeMesher3D today
│       ├── RCDTMesher.{h,cpp}                # the pipeline
│       ├── ProtectingBallPlacer.{h,cpp}      # protecting balls on corners and curves
│       ├── SurfaceDelaunayRefiner.{h,cpp}    # facet refinement
│       ├── TetrahedronDelaunayRefiner.{h,cpp} # tetrahedron refinement (volume)
│       ├── WeightedDualRestriction.{h,cpp}   # the restriction test
│       ├── SurfaceFacetCriteria.{h,cpp}, ProtectionExemption.{h,cpp}
│       ├── SliverExuder.{h,cpp}                # sliver exudation (volume)
│       ├── AmbientTetrahedronClassifier/Remover, RCDTMeshExtractor, RestrictedFaceTypes.h
│       ├── RestrictedFaceAudit, BoundaryDefectReporter, SnapshotGridBuilder
│       └── CurveSegmentBuilder.{h,cpp}, MinimumEdgeLengthEstimator.{h,cpp}
└── ConstraintStructures.h
```

## Key Components

### Contexts
- **MeshingContext2D** (`2D/General/`): Manages 2D geometry, topology, and mesh data
- **MeshingContext3D** (`3D/General/`): Manages 3D geometry, topology, mesh data, and connectivity; `RCDTMesher` owns one per call

### 2D Algorithms
- **ConstrainedDelaunay2D**: 2D constrained Delaunay into a `MeshingContext2D`, from a `BoundaryDiscretizer2D` result (static `triangulate`)
- **Delaunay2D**: Simple unconstrained 2D Delaunay triangulation of raw points (static `triangulate`)
- **MeshOperations2D**: High-level operations (Bowyer-Watson insertion, cavity finding, edge enforcement)
- **MeshQueries2D**: Spatial queries on 2D meshes
- **ElementGeometry2D**: Geometric computations (circumcircles, orientations)
- **ElementQuality2D**: Quality metrics for triangle elements
- **BoundaryDiscretizer2D**: Samples constraint edges into discrete points
- **BoundarySplitSynchronizer2D**: Mirrors a boundary split onto its twin segment (periodic 2D meshes, via `TwinManager2D`)
- **ShewchukRefiner2D**: Quality-driven refinement (Ruppert's algorithm) for 2D meshes
- **ShewchukQualityController2D**: Quality controller for 2D refinement
- **ConstraintChecker2D**: Encroachment checking for constrained edges
- **MeshVerifier2D**: Validates mesh orientation and detects overlaps

### 3D General (shared infrastructure)
- **MeshOperations3D**: High-level operations (Bowyer-Watson insertion, cavity finding)
- **MeshQueries3D**: Spatial queries on 3D meshes
- **ElementGeometry3D**: Weighted circumcenters (orthocenters) of tetrahedra and triangles
- **BoundaryDiscretizer3D**: Samples boundary geometry into discrete points

### 3D Surface
- **SurfaceMesher3D**: Top-level, pluggable surface-mesh entry point (no strategy enum — only `RCDTMesher` implements `ISurfaceMesher3D` today); returns a `SurfaceMesh3D`. The per-face UV-space surface mesher that preceded RCDT was deleted in OPE-192. `mesh()` runs it; `getMesh()` returns the `SurfaceMesh3D`

### 3D Volume
- **Delaunay3D**: Weighted (regular) Bowyer-Watson tetrahedralization of the seed points inside a bounding tetrahedron; used by `RCDTMesher` to build its initial ambient tetrahedralization
- **VolumeMesher3D**: Top-level, pluggable volume-mesh entry point (mirrors `SurfaceMesher3D`; only `RCDTMesher` implements `IVolumeMesher3D` today); `mesh()` runs it, `getMesh()` returns the `VolumeMesh3D`

### RCDT (ambient-space mesher)
CGAL Mesh_3's design (OPE-186); `doc/RCDT_Techniques.md` explains each piece.
- **RCDTMesher**: Implements both `ISurfaceMesher3D` and `IVolumeMesher3D` on one pipeline: refuse a CAD model without a closed shell (volume) → seed → refine → exude slivers (volume) → audit boundary (a volume refuses holes) → remove ambient tetrahedra → extract → smooth → compact nodes. `meshSurface()` and `meshVolume()` differ in whether tetrahedra are refined and in the extraction step
- **ProtectingBallPlacer**: Places the weighted protecting balls on corners and curves (CGAL's `Protect_edges_sizing_field`), sized from the boundary discretization's spacing
- **SurfaceDelaunayRefiner**: Facet refinement (CGAL's `Refine_facets_3`): restricted facets that fail `SurfaceFacetCriteria` are refined worst first at their surface Delaunay ball centre
- **TetrahedronDelaunayRefiner**: Tetrahedron refinement for volumes (CGAL's `Refine_cells_3`), the level below the facet refiner: inside tetrahedra over the radius-edge bound are refined at their orthocentre, or the facet they encroach is refined instead
- **WeightedDualRestriction**: A face is restricted iff its weighted dual edge crosses a surface, found on `SurfaceTessellation` / `TriangleSoupIndex` of the surfaces whose bounds it meets (`BoundingBoxTree`) and refined onto the CAD surface with `SurfaceProjector`
- **RestrictedFaceAudit**: Finds the edges whose restricted faces don't match the CAD topology; `meshVolume()` refuses a boundary with holes
- **BoundaryDefectReporter**: Turns the audit's findings into the `BoundaryDefectReport3D` callers read through `getBoundaryDefects()`, in the output mesh's node numbering
- **AmbientTetrahedronClassifier / Remover**: Flood fill from the bounding tetrahedron across non-restricted faces; used to label inside tetrahedra and to strip the outside
- **RCDTMeshExtractor**, **SurfaceMeshSmoother**, **TetrahedronQualityGuard**: Output assembly and Laplacian smoothing that never inverts a tetrahedron, makes a sliver worse, or lowers the worst triangle angle
- **SliverExuder**: Raises vertex weights to flip slivers out of a volume mesh (CGAL's `Slivers_exuder`), undoing any change that alters restriction
- **UnreferencedNodeRemover** (`3D/General/`): Drops output nodes nothing references and renumbers the rest
- **CurveSegmentBuilder**: Records the protected point chains along each CAD curve in `CurveSegmentManager`
- **SurfaceMesh3DQualitySettings** (`Meshing/Data/3D/`): Quality settings read by RCDT (minimum angle, chord deviation, smoothing, size floor, tetrahedron radius-edge bound, sliver dihedral bound, iteration cap)

## Design Patterns

### Strategy Pattern
`IQualityController2D` is the quality interface `ShewchukRefiner2D` refines against; `ShewchukQualityController2D` is its only implementation. RCDT reads its bounds directly from `SurfaceMesh3DQualitySettings`. `SurfaceMesher3D`/`VolumeMesher3D` are backed by `ISurfaceMesher3D`/`IVolumeMesher3D` — the extensibility point for a future non-RCDT algorithm.

### Context Pattern
Contexts (`MeshingContext2D`, `MeshingContext3D`) centralize access to geometry, topology, and mutable mesh data with clear ownership semantics.

## Typical Workflow

### 2D Mesh Generation
1. Create `MeshingContext2D` from a `GeometryCollection2D` and a `Topology2D`
2. `BoundaryDiscretizer2D(context).discretize()` samples the constraint edges
3. `ConstrainedDelaunay2D::triangulate(context, discretization)`: Bowyer-Watson insertion via `MeshOperations2D`, then constraint edge recovery
4. Optionally refine with `ShewchukRefiner2D`
5. Results stored in `MeshData2D` (`context.getMeshData()`)

### 3D Surface Mesh Generation (RCDT)
1. Construct `SurfaceMesher3D` (or `RCDTMesher` directly) with geometry, topology, discretization settings, and quality settings
2. Call `mesher.mesh()` (`RCDTMesher::meshSurface()` under the hood), which runs:
   - **seed**: discretize the boundary, place the protecting balls, build the weighted `Delaunay3D` tetrahedralization and the `CurveSegmentManager`
   - **refine**: `SurfaceDelaunayRefiner` until no restricted facet is bad
   - **extract**: audit the boundary, remove the ambient tetrahedra, assemble `SurfaceMesh3D` from the restricted facets, smooth, compact nodes
3. `mesher.getMesh()` returns the `SurfaceMesh3D`, ready for export via `VtkExporter::writeSurfaceMesh`

### 3D Volume Mesh Generation (RCDT)
1. Construct `VolumeMesher3D` (or `RCDTMesher` directly) with geometry, topology, discretization settings, and quality settings
2. Call `mesher.mesh()` (`RCDTMesher::meshVolume()` under the hood): the same pipeline, with `TetrahedronDelaunayRefiner` driving the facet refiner, `SliverExuder` after refinement, a closed-boundary check before the ambient tetrahedra are removed, and smoothing that never inverts a tetrahedron or worsens a sliver
3. `mesher.getMesh()` returns the `VolumeMesh3D` (tetrahedra + labeled boundary triangles, sharing one node array) ready for export via `VtkExporter::writeVolumeMesh`

## Access Patterns

- Access mesh data through contexts using `getMeshData()`
- Never cache raw pointers; always go through the context
- Use `MeshMutator2D/3D` for low-level mutations

## Key Algorithms

### Bowyer-Watson Incremental Insertion
1. Create super-element (super triangle for 2D, super tetrahedron for 3D)
2. For each point:
   - Find conflicting elements (those whose circumsphere/circle contains the point)
   - Extract cavity boundary
   - Retriangulate cavity by connecting point to boundary
3. Remove super-element and connected elements

### Constraint Recovery (2D)
- **Edges**: Find intersecting triangles, swap edges iteratively until the constraint edge appears

### RCDT — Restricted Surface Triangulation
Surface constraints are not explicitly recovered; they emerge from the restricted Delaunay triangulation:
- A face of the 3D tetrahedralization is **restricted** to surface S if its weighted dual edge — the segment between the orthocentres of its two tetrahedra — crosses S within its trimmed patch (`WeightedDualRestriction`)
- The set of restricted faces for surface S forms its surface triangulation without a separate constraint recovery pass
- Protecting balls around the curves (`ProtectingBallPlacer`) make every crease an edge chain of the regular triangulation; refinement keeps inserting surface points until the restricted facets meet the criteria

## References

- See `.claude/rules/cpp-coding-standards.md` for coding conventions
- See test files in `tests/Meshing/Core/` for usage examples
