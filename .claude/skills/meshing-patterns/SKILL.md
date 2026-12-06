---
name: meshing-patterns
description: How to drive OpenLoom's meshers and mesh data - entry points for 2D triangulation, 3D surface and volume meshing, the context/mutator ownership rules, and export. Load before writing or changing any code that constructs a mesher, touches MeshData/MeshMutator, or adds an example under src/Examples/.
---

# Meshing Patterns for OpenLoom

## Entry points

There is one entry point per dimension/kind. RCDT is the only volume/surface
algorithm implemented today; it sits behind `ISurfaceMesher3D` /
`IVolumeMesher3D` and is reached through the wrappers below, not directly.

### 2D, unconstrained (raw points)

```cpp
MeshData2D meshData;
auto nodeIdOfPoint = Delaunay2D::triangulate(points, meshData);   // input index -> NodeId
```

### 2D, constrained (geometry + topology)

```cpp
MeshingContext2D context(std::move(geometry), std::move(topology));
BoundaryDiscretizer2D discretizer(context);
auto discretization = discretizer.discretize();
ConstrainedDelaunay2D::triangulate(context, discretization);
const MeshData2D& mesh = context.getMeshData();
```

### 3D surface

```cpp
SurfaceMesher3D mesher(converter.getGeometryCollection(),
                       converter.getTopology(),
                       discretizationSettings,
                       SurfaceMesh3DQualitySettings{});

mesher.mesh();                          // may only be called once
const SurfaceMesh3D& surfaceMesh = *mesher.getMesh();
```

### 3D volume

```cpp
Geometry3D::DiscretizationSettings3D discretizationSettings(3, 2);

Meshing::VolumeMesher3D mesher(converter.getGeometryCollection(),
                               converter.getTopology(),
                               discretizationSettings,
                               Meshing::SurfaceMesh3DQualitySettings{});

mesher.mesh();                          // may only be called once
const Meshing::VolumeMesh3D& volumeMesh = *mesher.getMesh();
```

`VolumeMesh3D` exposes `.nodes`, `.tetrahedra`, `.boundaryTriangles`,
`.boundaryFaceTriangleIds`. Both wrappers also offer `getBoundaryDefects()`
(a `BoundaryDefectReport3D`, empty for a clean mesh).

## Context Pattern

Contexts own geometry + topology + mesh lifetime. Access mesh data through the
context; never cache raw pointers into it across operations that may
reallocate.

```cpp
const MeshData2D& mesh = context.getMeshData();
```

## Friend Classes (controlled mutation)

- `MeshData2D` <-> `MeshMutator2D`
- `MeshData3D` <-> `MeshMutator3D`

All low-level insertion/deletion goes through the mutator. `MeshMutator3D`
hands out element ids from a monotonic `nextElementId_++`; ids are **not**
reused after deletion.
Node coordinates are fixed for the whole of refinement (`moveNode` is only
called during post-refinement smoothing). `SurfaceDelaunayRefiner`'s restricted-facet
map, keyed by node sets and reclassified only around each insertion, depends on
the second.

## Export

`VtkExporter::exportMesh` is the real method; `writeVtu` is a convenience alias
for the 2D and 3D mesh-data overloads. Surface and volume meshes have their own
entries. Examples also write a `TsvExporter` table, which is what
`./scripts/refactor-check.sh` diffs against `tests/golden/`.

```cpp
Export::VtkExporter exporter;
exporter.writeVtu(meshData, "output.vtu");                  // MeshData2D / MeshData3D
exporter.writeSurfaceMesh(surfaceMesh, "surface.vtu");      // SurfaceMesh3D
exporter.writeVolumeMesh(volumeMesh, "box_mesh.vtu");       // VolumeMesh3D
Export::TsvExporter::writeVolumeMesh(volumeMesh, "box_mesh"); // also writeMesh, writeSurfaceMesh
```

View with `paraview output.vtu`.

## When investigating

`CHECK_MESH_EACH_ITERATION=1` checks mesh consistency every iteration, but only
in the 2D path (`ShewchukRefiner2D`); it does nothing in 3D. `EXPORT_MESH_EACH_ITERATION=1` makes the 3D RCDT meshers write numbered `rcdt_<n>_<label>` VTU+TSV surface snapshots (`seeded`, `balls` -- the protecting balls, every `EXPORT_MESH_EVERY_N`th `insertion`, `refined`, `smoothed`) to the working directory, or to `EXPORT_MESH_DIRECTORY`. Facet snapshots carry `BadnessCriterion`, `BadnessValue` and `Dropped` cell fields.
