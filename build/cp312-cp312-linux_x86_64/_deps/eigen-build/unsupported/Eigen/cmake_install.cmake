# Install script for directory: /home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/tmp/tmp01m1bbv0/wheel/platlib")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set path to fallback-tool for dependency-resolution.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/x86_64-linux-gnu-objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Devel" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/eigen3/unsupported/Eigen" TYPE FILE FILES
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/AdolcForward"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/AlignedVector3"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/ArpackSupport"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/AutoDiff"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/BVH"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/EulerAngles"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/FFT"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/IterativeSolvers"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/KroneckerProduct"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/LevenbergMarquardt"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/MatrixFunctions"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/MoreVectorization"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/MPRealSupport"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/NonLinearOptimization"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/NumericalDiff"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/OpenGLSupport"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/Polynomials"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/Skyline"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/SparseExtra"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/SpecialFunctions"
    "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/Splines"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Devel" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/eigen3/unsupported/Eigen" TYPE DIRECTORY FILES "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-src/unsupported/Eigen/src" FILES_MATCHING REGEX "/[^/]*\\.h$")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for each subdirectory.
  include("/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-build/unsupported/Eigen/CXX11/cmake_install.cmake")

endif()

string(REPLACE ";" "\n" CMAKE_INSTALL_MANIFEST_CONTENT
       "${CMAKE_INSTALL_MANIFEST_FILES}")
if(CMAKE_INSTALL_LOCAL_ONLY)
  file(WRITE "/home/aaron/projects/RAL_2026_Kurda_RetrospectiveRefinement/build/cp312-cp312-linux_x86_64/_deps/eigen-build/unsupported/Eigen/install_local_manifest.txt"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
endif()
