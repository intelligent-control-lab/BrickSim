## FetchSourceDeps.cmake
##
## Prepare and add source dependencies used by native targets.

include(PrepareArtifacts)

function(bricksim_fetch_source_deps)
  set(SOURCE_DEPS_ROOT "${CMAKE_BINARY_DIR}/_deps/source")
  prepare_artifacts(
    CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/source_deps.toml"
    OUTPUT_ROOT "${SOURCE_DEPS_ROOT}"
    OUT_ROOT_VARIABLE SOURCE_DEPS_ROOT
  )

  set(pybind11_SOURCE_DIR "${SOURCE_DEPS_ROOT}/pybind11")
  set(eigen_SOURCE_DIR "${SOURCE_DEPS_ROOT}/eigen")
  set(nlohmann_json_SOURCE_DIR "${SOURCE_DEPS_ROOT}/nlohmann_json")

  set(PYBIND11_FINDPYTHON ON CACHE BOOL "Use CMake FindPython in pybind11")
  add_subdirectory("${pybind11_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/_deps/pybind11-build" SYSTEM)

  set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
  set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
  set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
  add_subdirectory("${eigen_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/_deps/eigen-build" SYSTEM)

  add_subdirectory("${nlohmann_json_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/_deps/nlohmann_json-build" SYSTEM)
endfunction()
