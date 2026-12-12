# Helpers shared by the 3D examples: their command-line options and the
# printing of a mesher's boundary defect report.
add_library(ExampleSupport3D STATIC
    BoundaryDefectPrinter.cpp
    MeshingOptions.cpp
)

target_link_libraries(ExampleSupport3D PUBLIC
    Topology
    Meshing
)

target_include_directories(ExampleSupport3D PUBLIC
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}
)

add_subdirectory(Surface)
add_subdirectory(Volume)
