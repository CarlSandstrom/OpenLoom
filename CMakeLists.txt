cmake_minimum_required(VERSION 3.16)

# Compiler selection
# To use clang (current):
set(CMAKE_C_COMPILER clang)
set(CMAKE_CXX_COMPILER clang++)
# To switch back to GCC, comment out the clang lines above and uncomment these:
# set(CMAKE_C_COMPILER gcc)
# set(CMAKE_CXX_COMPILER g++)

project(OpenLoom)

# Set C++ standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default to an optimized build with assertions on, but honour a build type the
# caller asked for. Without optimization Eigen is not inlined and the tests take
# many times longer.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

# Default configuration. Replaces CMake's own flags, whose -DNDEBUG would switch
# off assert() and Eigen's checks. -g1 keeps file and line numbers in backtraces;
# use the Debug build to inspect variables.
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g1")
set(CMAKE_C_FLAGS_RELWITHDEBINFO "-O2 -g1")

# Debug configuration - maximum debug information
set(CMAKE_CXX_FLAGS_DEBUG "-g3 -O0 -DDEBUG -fno-omit-frame-pointer")
set(CMAKE_C_FLAGS_DEBUG "-g3 -O0 -DDEBUG -fno-omit-frame-pointer")

# Additional clang-specific debug flags
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -fstandalone-debug -glldb")
    set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} -fstandalone-debug -glldb")
endif()

# Optimize CMake for faster builds
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY ON)
set(CMAKE_FIND_PACKAGE_NO_SYSTEM_PACKAGE_REGISTRY ON)

# Use system packages (only find if not already found)
if(NOT VTK_FOUND)
    find_package(VTK REQUIRED)
endif()
if(NOT Eigen3_FOUND)
    find_package(Eigen3 REQUIRED)
endif()
if(NOT spdlog_FOUND)
    find_package(spdlog REQUIRED)
endif()
if(NOT fmt_FOUND)
    find_package(fmt REQUIRED)
endif()
if(NOT GTest_FOUND)
    find_package(GTest REQUIRED)
endif()

# Optional OpenMP for parallel mesh verification
option(OPENLOOM_USE_OPENMP "Enable OpenMP parallelization for mesh verification" OFF)
if(OPENLOOM_USE_OPENMP)
    find_package(OpenMP REQUIRED)
endif()

# Add subdirectories
add_subdirectory(src)
add_subdirectory(tests)