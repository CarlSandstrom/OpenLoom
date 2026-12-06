# 2D Example Authoring Guide

Quick reference for writing new 2D stress-test examples. Read this instead of reverse-engineering existing examples.

---

## File Layout

- Source: `src/Examples/2D/<Name>.cc`
- Register: add `<Name>.cc` to `EXAMPLE_SOURCES_2D` in `src/Examples/2D/CMakeLists.txt`
- Output: `build/src/Examples/2D/<Name>` (executable), `<Name>.vtu` (mesh output)

---

## Standard Includes

```cpp
#include "Export/VtkExporter.h"
#include "Geometry/2D/Base/Corner2D.h"
#include "Geometry/2D/Base/GeometryCollection2D.h"
#include "Geometry/2D/Base/LinearEdge2D.h"
#include "Geometry/2D/OpenCascade/OpenCascade2DCorner.h"   // curved corners
#include "Geometry/2D/OpenCascade/OpenCascade2DEdge.h"     // curved edges
#include "Meshing/Core/2D/ConstrainedDelaunay2D.h"
#include "Meshing/Core/2D/General/BoundaryDiscretizer2D.h"
#include "Meshing/Data/2D/MeshQualitySettings2D.h"
#include "Meshing/Core/2D/General/MeshingContext2D.h"
#include "Meshing/Core/2D/ShewchukRefiner2D.h"
#include "Meshing/Data/2D/MeshData2D.h"
#include "Topology2D/Topology2D.h"
#include "Common/Logging.h"
#include "spdlog/spdlog.h"

// Only when using OCC curved geometry (circles, arcs):
#include <Geom2d_Circle.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <gp_Ax2d.hxx>
#include <gp_Circ2d.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pnt2d.hxx>

#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

using namespace Meshing;
```

---

## main() Skeleton

```cpp
int main()
{
    Common::initializeLogging();

    auto geometry = std::make_unique<Geometry2D::GeometryCollection2D>();
    std::unordered_map<std::string, Topology2D::Corner2D> topologyCorners;
    std::unordered_map<std::string, Topology2D::Edge2D> topologyEdges;

    // 1. Build geometry + topology (see helpers below)
    std::vector<std::string> outerEdgeLoop;
    std::vector<std::vector<std::string>> holeEdgeLoops; // empty = no holes

    // 2. Create topology
    auto topology = std::make_unique<Topology2D::Topology2D>(
        topologyCorners, topologyEdges, outerEdgeLoop, holeEdgeLoops);

    // 3. Create context
    MeshingContext2D context(std::move(geometry), std::move(topology));

    // 4. Discretize
    BoundaryDiscretizer2D discretizer(context);
    auto discretization = discretizer.discretize();

    // 5. CDT
    ConstrainedDelaunay2D::triangulate(context, discretization);

    // 6. Refine (optional but typical)
    ShewchukRefiner2D refiner(context, Meshing::MeshQualitySettings2D{});
    refiner.refine();

    // 7. Export
    Export::VtkExporter exporter;
    exporter.exportMesh(context.getMeshData(), "OutputName.vtu");

    return 0;
}
```

---

## Reusable Helpers

Squares and circles come from the shared `ExampleShapes` library (`src/Examples/Shapes/ExampleShapes2D.h`); link `ExampleShapes` and `#include "ExampleShapes2D.h"`. Each helper adds its corners and edges, named `<prefix>_c<i>` and `<prefix>_e<i>`, and returns its edge ids in loop order:

```cpp
auto outerEdgeLoop = ExampleShapes2D::addSquare(*geometry, topologyCorners, topologyEdges, "outer", 10.0);
auto holeEdgeLoop = ExampleShapes2D::addCircle(*geometry, topologyCorners, topologyEdges, "hole",
                                               Point2D(5.0, 5.0), 1.0, 16);
```

`addSquare` takes an optional origin (default `(0, 0)`). `addCircle` takes the number of arc segments (see below).

---

## Circles: Hole vs Internal Constraint

| Use case | `holeEdgeLoops` arg | Effect |
|----------|---------------------|--------|
| Excluded region (void) | Pass each circle's edge loop | Flood-fill removes triangles inside |
| Internal partition | Pass empty vector `{}` | Full domain meshed; circles create constraint edges only |

**Collecting a hole loop** (one loop per circle):
```cpp
std::vector<std::string> holeLoop;
for (size_t i = 0; i < numberOfSegments; ++i)
    holeLoop.push_back(prefix + "_e" + std::to_string(i));
holeEdgeLoops.push_back(std::move(holeLoop));
```

---

## numberOfSegments Guidelines

| Value | Chord length (r=5) | When to use |
|-------|--------------------|-------------|
| 8     | ~3.8 units | Quick basic test |
| 16    | ~1.95 units | Standard stress test |
| 24    | ~1.30 units | Higher fidelity |
| 32    | ~0.98 units | Maximum stress (e.g. tightly packed rings) |

---

## Twin Edges (periodic boundary)

`TwinManager2D::registerTwin` pairs mesh node ids, so register the twins after `ConstrainedDelaunay2D::triangulate` (look up the corner nodes) and before constructing `ShewchukRefiner2D`. Then pass `BoundarySplitSynchronizer2D(context, twinManager)` to `refiner.setOnBoundarySplit(...)`. See `SquareWithCircleAndTwinEdges.cc` and `FullyPeriodicSquare.cc`.

---

## Running

```bash
# Normal run
SPDLOG_LEVEL=info ./build/src/Examples/2D/<Name>

# With mesh integrity checks (slow — O(n²) — avoid for large examples)
CHECK_MESH_EACH_ITERATION=1 SPDLOG_LEVEL=info ./build/src/Examples/2D/<Name>

# View output
paraview <Name>.vtu
```

---

## Existing Examples (reference)

| Example | Shape | Circles | Type | Segments | Notes |
|---------|-------|---------|------|----------|-------|
| `SimpleDelaunay2D` | Triangle | — | — | — | Minimal CDT |
| `RectangleWithHole2D` | Rectangle | 1 hole | Excluded | 8 | Basic hole |
| `RectangleWithCrack` | Rectangle | — | — | — | Crack constraint |
| `SquareWithCircularHole` | Square | 2 holes | Excluded | 8 | Multi-hole |
| `SquareWithInternalCircles` | Square | 2 | Internal | 8 | No exclusion |
| `SquareWithCircleAndTwinEdges` | Square | 1 hole | Excluded | 12 | Twin edge sync |
| `ThinSliverDomain` | Sliver | — | — | — | Extreme aspect ratio |
| `StarPolygon` | Star | — | — | — | Sharp angles; no refiner |
| `NestedConcentricRings` | Square | 4 concentric | Internal | 32 | Tight annular channels |
| `ManyCirclesInSquare` | Square | 25 (5×5) | Excluded | 16 | Multi-hole flood-fill |
| `SpiralChannel` | Square | — | — | — | Spiral constraint |
| `NearCoincidentConstraintEdges` | Square | — | — | — | Crack whose walls nearly coincide |
| `FullyPeriodicSquare` | Square | — | — | — | All four edges twinned in two pairs |
| `MeshStepFile2D` | Any STEP sketch (argv[1]) | — | — | — | Generic tool |
