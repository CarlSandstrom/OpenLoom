# CMakeLists.txt for 3D Surface Examples

set(EXAMPLE_SOURCES_3D_SURFACE
    CylinderSurfaceMesh.cc
    BoxWithHoleSurface.cc
    TorusSurfaceMesh.cc
    ThinFinSurfaceMesh.cc
    SharpCreaseBracket.cc
    SaddleSurfaceMesh.cc
    HexNutSurfaceMesh.cc
    HexNutChamferedSurfaceMesh.cc
    ThinCapBoxSurface.cc
    SteppedCylinderSurfaceMesh.cc
    ThinStripBoxSurface.cc
    ZFoldSurface.cc
    MeshStepFile3DSurface.cc
)

# Link external libraries
find_package(VTK REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(fmt REQUIRED)

# Find OpenCASCADE for direct linking
set(OpenCASCADE_DIR "$ENV{HOME}/lib/opencascade/lib/cmake/opencascade")
find_package(OpenCASCADE REQUIRED)

foreach(example_source ${EXAMPLE_SOURCES_3D_SURFACE})
    get_filename_component(example_target "${example_source}" NAME_WE)
    add_executable(${example_target} ${example_source})

    # Link with all the project modules
    target_link_libraries(${example_target} PRIVATE
        ExampleSupport3D
        ExampleShapes
        Geometry
        Topology
        Readers
        Meshing
        Export
        Common
    )

    target_link_libraries(${example_target} PRIVATE
        VTK::CommonCore
        Eigen3::Eigen
        spdlog::spdlog
        fmt::fmt
        # OpenCASCADE libraries
        TKernel
        TKMath
        TKG3d
        TKG2d
        TKGeomBase
        TKBRep
        TKGeomAlgo
        TKTopAlgo
        TKFillet
        TKDESTEP
        # TKDESTEPBase
        # TKDESTEPAttr
        # TKDESTEP209
    )

    # Include OpenCASCADE headers
    target_include_directories(${example_target} PRIVATE
        ${CMAKE_SOURCE_DIR}/src
        ${OpenCASCADE_INCLUDE_DIR}
    )
endforeach()
