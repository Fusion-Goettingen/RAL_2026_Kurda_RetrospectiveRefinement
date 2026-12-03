cmake_minimum_required(VERSION 3.15)
project(retrospectiverefinement LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
set(FETCHCONTENT_BASE_DIR "${CMAKE_SOURCE_DIR}/.fetch_cache" CACHE PATH "FetchContent cache")
set(FETCHCONTENT_UPDATES_DISCONNECTED TRUE)  # ← Critical for offline builds

# -------------------------
# pybind11
# -------------------------
FetchContent_Declare(
    pybind11
    GIT_REPOSITORY https://github.com/pybind/pybind11.git
    GIT_TAG v3.0.4
)
FetchContent_MakeAvailable(pybind11)

# -------------------------
# Eigen (header-only)
# -------------------------
FetchContent_Declare(
  eigen
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG 3.4.1
)
FetchContent_MakeAvailable(eigen)

# -------------------------
# Sophus
# -------------------------
FetchContent_Declare(
  sophus
  GIT_REPOSITORY https://github.com/strasdat/Sophus.git
  GIT_TAG 1.22.10
)
FetchContent_MakeAvailable(sophus)

# -------------------------
# TSL
# -------------------------
FetchContent_Declare(
  tsl
  GIT_REPOSITORY https://github.com/Tessil/robin-map.git
  GIT_TAG v1.4.1
)
FetchContent_MakeAvailable(tsl)

# -------------------------
# OpenMP
# -------------------------
find_package(OpenMP REQUIRED)

# -------------------------
# Python module
# -------------------------
pybind11_add_module(_core
    src/cpp/bindings.cpp
)

target_include_directories(_core PRIVATE ${eigen_SOURCE_DIR} ${tsl_SOURCE_DIR}/include ${sophus_SOURCE_DIR})


# Add OpenMP flags to the target
if(OpenMP_CXX_FOUND)
    target_compile_options(_core PRIVATE ${OpenMP_CXX_FLAGS})
    target_link_libraries(_core PRIVATE ${OpenMP_CXX_LIBRARIES})
endif()

target_link_libraries(_core
    PRIVATE
    Eigen3::Eigen
    sophus
    tsl::robin_map
    OpenMP::OpenMP_CXX
)

#set_target_properties(_core PROPERTIES
#    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/cpp"
#)

#if(NOT TARGET Eigen3::Eigen)
#    add_library(Eigen3::Eigen INTERFACE IMPORTED)
#    target_include_directories(Eigen3::Eigen INTERFACE ${eigen_SOURCE_DIR})
#endif()

install(TARGETS _core DESTINATION retrospectiverefinement)