# The linear algebra of the builder's lumped chain (BLD-019, BLD-040, INV-023) in plain numbers: Eigen at the
# baseline instruction set, bound to Python as `mechsim._core_ext.constrained_deflection` and
# `constrained_lowest_eigenvalue` (core/bindings/src/bind_structure.cpp). No engine type: it links Eigen only.
include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/Eigen.cmake)

add_library(mechsim_structure
    src/constrained.cpp
)
add_library(mechsim::structure ALIAS mechsim_structure)
target_include_directories(mechsim_structure PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mechsim_structure PUBLIC Eigen3::Eigen PRIVATE mechsim_warnings)

add_executable(mechsim_structure_tests
    tests/test_constrained.cpp
)
target_link_libraries(mechsim_structure_tests PRIVATE mechsim_structure mechsim_warnings Catch2::Catch2WithMain)
catch_discover_tests(mechsim_structure_tests TEST_PREFIX "structure.")
