# CMakeLists.txt for tests
enable_testing()

# Collect all test source files
set(TEST_SOURCES
    test_main.cpp

    # Common tests
    Common/Exceptions/test_Exception.cpp
    Common/test_Identifier.cpp
    Common/test_DisjointSets.cpp

    # Geometry tests
    Geometry/test_Corner.cpp
    Geometry/test_Edge.cpp
    Geometry/test_Surface.cpp
    Geometry/test_OpenCascadeEdge.cpp
    Geometry/test_OpenCascadeSurface.cpp
    Geometry/TrimmedShapes.cpp
    
    # Meshing Data tests
    Meshing/Data/test_MeshConnectivity.cpp
    Meshing/Data/test_Node.cpp
    Meshing/Data/test_TetrahedronElement.cpp
    
    # Meshing Core tests
    Meshing/Core/test_ConstrainedDelaunay2D.cpp
    Meshing/Core/test_BoundaryDiscretizer2D.cpp
    Meshing/Core/test_GeometryUtilities2D.cpp
    Meshing/Core/test_ElementGeometry2D.cpp
    Meshing/Core/test_ElementQuality2D.cpp
    Meshing/Core/test_ConstraintChecker2D.cpp
    Meshing/Core/test_MeshVerifier2D.cpp
    Meshing/Core/test_NodeGrid2D.cpp
    Meshing/Core/test_ElementGeometry3D.cpp
    Meshing/Core/test_RobustPredicates3D.cpp
    Meshing/Core/test_BoundingBoxTree.cpp
    Meshing/Core/test_TriangleSoupIndex.cpp
    Meshing/Core/test_OrthocenterCache.cpp
    Meshing/Core/test_RegularPredicates3D.cpp
    Meshing/Core/test_MeshOperations3D.cpp
    Meshing/Core/test_ShewchukQualityController2D.cpp
    Meshing/Core/test_ShewchukRefiner2D.cpp
    Meshing/Core/test_BoundaryDiscretizer3D.cpp
    Meshing/Core/test_MinimumEdgeLengthEstimator.cpp
    Meshing/Core/test_SizingField3D.cpp
    Meshing/Core/test_SizingFieldBuilder3D.cpp
    Meshing/Core/SurfaceMeshTopology.cpp
    Meshing/Core/test_WeightedDualRestriction.cpp
    Meshing/Core/test_SurfaceDelaunayRefiner.cpp
    Meshing/Core/test_ProtectingBallPlacer.cpp
    Meshing/Core/SaddleShape.cpp
    Meshing/Core/OffsetCylindersShape.cpp
    Meshing/Core/ThinCapBox.cpp
    Meshing/Core/CoincidentFaceShapes.cpp
    Meshing/Core/VolumeMeshMeasure.cpp
    Meshing/Core/test_CoincidentSurfaceFinder.cpp
    Meshing/Core/test_RCDTMesherOffsetCylinders.cpp
    Meshing/Core/test_RCDTMesherSteppedCylinder.cpp
    Meshing/Core/test_RCDTMesherZFold.cpp
    Meshing/Core/test_RCDTMesherKeyhole.cpp
    Meshing/Core/test_RCDTMesher.cpp
    Meshing/Core/test_RCDTMesherBox.cpp
    Meshing/Core/test_RCDTMesherOpenShell.cpp
    Meshing/Core/test_RCDTMesherCoincidentFaces.cpp
    Meshing/Core/test_RCDTMesherMaximumElementSize.cpp
    Meshing/Core/test_VolumeMesher3DBoxWithHole.cpp
    Meshing/Core/test_SliverExuder.cpp
    Meshing/Core/test_SliverPerturber.cpp
    Meshing/Core/test_SliverSwapper.cpp
    Meshing/Core/test_WeightIncreaseRegion.cpp
    Meshing/Core/test_SurfaceMesh3D.cpp
    Meshing/Core/test_SurfaceMeshSmoother.cpp
    Meshing/Core/test_UnreferencedNodeRemover.cpp
    Meshing/Core/test_MeshSnapshotWriter.cpp
    Meshing/Core/test_CurveSegmentManager.cpp
    Meshing/Core/test_NonIncidentSurfaceDistance.cpp
    Meshing/Core/test_NarrowSurfaceFinder.cpp
    Meshing/Core/test_EdgeWedgeAngle.cpp
    Meshing/Core/test_NarrowSurfaceGrouper.cpp
    Meshing/Core/test_SurfaceProjector.cpp
    Meshing/Core/test_SurfaceTessellation.cpp
    Meshing/Core/test_RestrictedFaceAudit.cpp
    Meshing/Core/test_BoundaryDefectReporter.cpp
    Meshing/Core/test_TwinManager2D.cpp

    # Example support tests
    Examples/test_MeshingOptions.cpp

    # Topology tests
    Topology/test_Edge.cpp
    Topology/test_Surface.cpp
    Topology/test_CompositeTopologyBuilder.cpp
    Topology/test_SlitTopologyBuilder.cpp
    
    # Reader tests
    Readers/test_OpenCascadeGeometryCollection.cpp
    Readers/test_StepReader2D.cpp
    Readers/test_StepReader3D.cpp

    # Integration tests
    Integration/test_MeshWorkflow.cpp
    Integration/test_GeometryToMesh.cpp
    Integration/test_VtkExporter.cpp
)

add_executable(runTests ${TEST_SOURCES})

# Link against all the libraries we want to test
target_link_libraries(runTests PRIVATE
    # Google Test
    GTest::gtest
    GTest::gtest_main
    pthread

    # OpenLoom libraries
    Topology
    MeshingData

    # Interface libraries (automatically bring in dependencies)
    Geometry
    Meshing
    Export
    Readers
    ShapeConverter
    Common

    # Shapes shared with the examples
    ExampleShapes

    # The examples' command-line options
    ExampleSupport3D
)

# Only on the files that read a STEP file: the absolute path would otherwise
# keep ccache from sharing the other test files between worktrees.
set_source_files_properties(
    Meshing/Core/test_ProtectingBallPlacer.cpp
    Readers/test_StepReader2D.cpp
    Readers/test_StepReader3D.cpp
    PROPERTIES
    COMPILE_DEFINITIONS OPENLOOM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

# Include directories for accessing headers
target_include_directories(runTests PRIVATE 
    ${CMAKE_SOURCE_DIR}/src
)

# Register each TEST as its own ctest case, so a refactor can verify just the
# subset it touches (ctest -R <name>) and run the rest in parallel (ctest -j).
include(GoogleTest)

# Tests that mesh a full model take up to ~20 s each and account for about three
# quarters of the suite's total cost. They carry the "slow" label so the inner
# development loop can skip them (ctest -j$(nproc) -LE slow) and run them before a
# commit.
set(SLOW_TEST_FILTER
    "RCDTMesherTorusTest.*:RCDTMesherSphereTest.*:RCDTMesherCylinderTest.*"
    ":VolumeMesher3DBoxWithHoleTest.*:RCDTMesherOffsetCylindersTest.*:RCDTMesherSteppedCylinderTest.*:RCDTMesherZFoldTest.*:RCDTMesherKeyholeTest.*:RCDTMesherVolumeWithHoleInBoundaryTest.*:SizingFieldBuilder3DTest.*:SliverExuderTest.*:SliverPerturberTest.RaisesWorstAngleKeepingCurveNodesAndConnectivity:SliverSwapperTest.ThinCapKeepsBoundaryAndRaisesWorstAngle"
    ":ShewchukRefiner2D.*CurvedConstraintSplitProducesValidMesh"
    ":ShewchukRefiner2D.SquareWithInternalCirclesTerminates")
string(JOIN "" SLOW_TEST_FILTER ${SLOW_TEST_FILTER})

# Some tests write to fixed names in the temporary directory. One per build
# directory keeps worktrees that test at the same time out of each other's way.
set(TEST_TEMPORARY_DIRECTORY "${CMAKE_BINARY_DIR}/test-tmp")
file(MAKE_DIRECTORY "${TEST_TEMPORARY_DIRECTORY}")
set(TEST_ENVIRONMENT ENVIRONMENT "TMPDIR=${TEST_TEMPORARY_DIRECTORY}")

gtest_discover_tests(runTests
    TEST_FILTER "${SLOW_TEST_FILTER}"
    PROPERTIES LABELS slow ${TEST_ENVIRONMENT}
    DISCOVERY_TIMEOUT 60)

# Places protecting balls on a real STEP part: ~150 s in Debug, ~15 s in the
# default build. The timeout is 3x the Debug time, so the unbounded repair it
# guards against (OPE-249) fails fast.
set(TOUCHING_CURVES_TEST_FILTER "ProtectingBallPlacerTouchingCurvesTest.*")

gtest_discover_tests(runTests
    TEST_FILTER "${TOUCHING_CURVES_TEST_FILTER}"
    PROPERTIES LABELS slow TIMEOUT 450 ${TEST_ENVIRONMENT}
    DISCOVERY_TIMEOUT 60)

gtest_discover_tests(runTests
    TEST_FILTER "-${SLOW_TEST_FILTER}:${TOUCHING_CURVES_TEST_FILTER}"
    PROPERTIES ${TEST_ENVIRONMENT}
    DISCOVERY_TIMEOUT 60)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME StressTestScript
    COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/StressTest/test_stress_test.py
        $<TARGET_FILE:MeshStepFileReport>)
set_tests_properties(StressTestScript PROPERTIES ${TEST_ENVIRONMENT})
