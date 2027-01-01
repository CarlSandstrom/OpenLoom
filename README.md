# OpenLoom

OpenLoom generates triangle and tetrahedral meshes from CAD geometry. It reads STEP files through OpenCASCADE, meshes in 2D and 3D with Delaunay refinement, and writes VTU files for ParaView. It is a C++20 library with a set of example programs.

![Surface mesh of a STEP part, and a cut through its volume mesh](doc/Images/StepPartMesh.png)

*[PartDesignExample-Body.step](src/Examples/3D/STEP/PartDesignExample-Body.step): the surface mesh, and a cut through the volume mesh.*

> **OpenLoom is under heavy development and not ready for production use.** Interfaces change without notice.

## Status

| Component | Status |
|-----------|--------|
| 2D mesher | Working |
| 3D surface mesher | Under development: meshes real parts, may leave defects at very narrow features |
| 3D volume mesher | Under development: as above, and stops with an error if the boundary has holes |

## Features

- 2D constrained Delaunay triangulation with quality refinement
- 3D surface and volume meshing that keeps the corners and edges of the CAD model
- STEP import, in 2D and 3D
- Narrow surfaces are reported, and merged with neighbours they continue flat into
- Several CAD faces can be meshed as one surface, without changing the CAD model
- A report of the boundary defects left in a 3D mesh
- Badly shaped tetrahedra (slivers) are removed after refinement
- VTU export for ParaView, and tab-separated tables for scripts

## Building

You need Clang, CMake 3.16 or later, and these libraries:

| Library | Purpose |
|---------|---------|
| [OpenCASCADE](https://dev.opencascade.org) | CAD geometry and STEP import |
| [Eigen3](https://eigen.tuxfamily.org) | Linear algebra |
| [VTK](https://vtk.org) | Mesh export |
| [spdlog](https://github.com/gabime/spdlog) and [fmt](https://github.com/fmtlib/fmt) | Logging |
| [GoogleTest](https://github.com/google/googletest) | Tests |

### 1. Install the packaged dependencies (Fedora/RHEL)

```bash
sudo dnf install clang cmake vtk-devel eigen3-devel spdlog-devel fmt-devel gtest-devel
```

### 2. Build OpenCASCADE

OpenLoom looks for OpenCASCADE in `~/lib/opencascade`, so install it there. Development uses version 7.9.2. From the OpenCASCADE source directory:

```bash
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=$HOME/lib/opencascade \
    -DBUILD_LIBRARY_TYPE=Shared \
    -DBUILD_MODULE_DataExchange=ON \
    -DBUILD_MODULE_ApplicationFramework=OFF \
    -DBUILD_MODULE_Draw=OFF \
    -DBUILD_MODULE_Visualization=OFF \
    -DUSE_TK=OFF
cmake --build build -j$(nproc)
cmake --install build
```

### 3. Build OpenLoom

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release -j$(nproc)
```

Set the build type: the default, `RelWithDebInfo`, is optimized too but keeps the assertions on, which makes it slower.

## Mesh a STEP file

```bash
# Surface mesh, written to PartDesignExample-Body_surface.vtu
./build-release/src/Examples/3D/Surface/MeshStepFile3DSurface src/Examples/3D/STEP/PartDesignExample-Body.step

# Volume mesh, written to PartDesignExample-Body_volume.vtu
./build-release/src/Examples/3D/Volume/MeshStepFile3DVolume src/Examples/3D/STEP/PartDesignExample-Body.step

paraview PartDesignExample-Body_volume.vtu
```

Both programs take these options after the file name:

| Option | Effect |
|--------|--------|
| `--minimum-feature-width <width>` | The narrowest feature the mesh resolves, in model units. Surfaces narrower than this are reported |
| `--maximum-element-size <size>` | The longest edge the mesh should have, in model units. Edges beside a CAD curve may reach about 1.4 times it. Only makes the mesh finer |
| `--chord-tolerance <distance>` | How far the mesh may stray from the CAD surfaces and curves, in model units (default 0.1; 0 turns the check off) |
| `--maximum-insertions <count>` | Refinement stops after this many inserted points (default 50000). Stopping while elements are still larger than the maximum element size is an error |
| `--composite <id>=<face>,<face>,...` | Mesh the listed CAD faces as one surface. Can be repeated |

Set `SPDLOG_LEVEL` to `debug`, `info` or `warn` to control the logging.

## Use it from C++

```cpp
Readers::StepReader3D reader("part.step");
Readers::TopoDS_ShapeConverter converter(reader.getShape());

Meshing::VolumeMesher3D mesher(converter.getGeometryCollection(), converter.getTopology());
mesher.mesh();

Export::VtkExporter exporter;
exporter.writeVolumeMesh(*mesher.getMesh(), "part.vtu");
```

[MeshStepFile3DVolume.cc](src/Examples/3D/Volume/MeshStepFile3DVolume.cc) is the complete program, with quality and discretization settings.

## More examples

Every `.cc` file under [src/Examples](src/Examples) builds to a program at the same path under `build-release/`. Good places to start:

| Program | Shows |
|---------|-------|
| `2D/RectangleWithHole2D` | A 2D domain with a hole |
| `2D/MeshStepFile2D` | Meshing a 2D STEP sketch |
| `3D/Surface/TorusSurfaceMesh` | A closed curved surface |
| `3D/Volume/BoxWithHole` | A volume mesh of geometry built in code |

## Tests

```bash
# Fast tests
ctest --test-dir build-release/tests -j$(nproc) -LE slow --output-on-failure

# All tests, including full-model meshing
ctest --test-dir build-release/tests -j$(nproc) --output-on-failure
```

## How it works

**2D:** a constrained Delaunay triangulation is refined with Shewchuk's algorithm, which inserts points until the triangles meet the quality limits.

**3D:** the surface and volume meshers share one pipeline. Its design draws on several published methods, with [CGAL Mesh_3](https://doc.cgal.org/latest/Mesh_3/index.html) as the main inspiration. OpenLoom is a separate implementation and does not use the CGAL library.

1. Corners and edges of the CAD model are covered with protecting balls, which keep them in the mesh.
2. One weighted Delaunay tetrahedralization is built in 3D space. The surface mesh is the set of its faces whose dual edges cross a CAD surface.
3. Points are inserted until the surface triangles, and for a volume the tetrahedra, meet the size and shape criteria.
4. The nodes are smoothed and slivers are removed.

[doc/Meshing_Walkthrough.md](doc/Meshing_Walkthrough.md) is a short tour of the 3D algorithm.

## Documentation

- [Architecture overview](doc/Meshing_Core_Overview.md)
- [The 3D algorithm, phase by phase](doc/RCDT_Current.md)
- [Techniques used, and why](doc/RCDT_Techniques.md)
- [Terminology](doc/Terminology.md)
- [Error handling](doc/Error_Handling.md)

## Contributing

Bug reports, feedback and contributions are welcome. Please open an issue before starting significant work, so we can discuss the approach.

## References

- J.R. Shewchuk, "Delaunay Refinement Algorithms for Triangular Mesh Generation," *Computational Geometry: Theory and Applications*, 22(1-3):21-74, 2002. The basis of the 2D mesher.
- [CGAL 3D Mesh Generation](https://doc.cgal.org/latest/Mesh_3/index.html) (Mesh_3). The main inspiration for the 3D meshers.

## About

OpenLoom is developed by [Sandbricius Consulting AB](https://sandbricius.se). We offer consulting on mesh generation: custom adaptations, integration and domain-specific extensions.

## License

MIT, see [LICENSE](LICENSE).
