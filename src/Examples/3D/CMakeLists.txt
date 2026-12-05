# The --composite option shared by the STEP examples.
add_library(CompositeSurfaceArguments STATIC
    CompositeSurfaceArguments.cpp
)

target_link_libraries(CompositeSurfaceArguments PUBLIC
    Topology
    Meshing
)

target_include_directories(CompositeSurfaceArguments PUBLIC
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}
)

add_subdirectory(Surface)
add_subdirectory(Volume)
