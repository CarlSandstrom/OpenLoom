# Helpers shared by the 3D examples: their command-line options, the printing
# of a mesher's boundary defect report, and the surface mesh run that the
# comparison examples share.
add_library(ExampleSupport3D STATIC
    BoundaryDefectPrinter.cpp
    MeshingOptions.cpp
    SurfaceMeshExample.cpp
)

target_link_libraries(ExampleSupport3D PUBLIC
    Topology
    Meshing
    Export
)

target_include_directories(ExampleSupport3D PUBLIC
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}
)

add_subdirectory(Surface)
add_subdirectory(Volume)
