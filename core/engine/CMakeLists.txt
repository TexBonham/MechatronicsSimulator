cmake_minimum_required(VERSION 3.28)
project(mechsim_engine LANGUAGES CXX)

if(PROJECT_IS_TOP_LEVEL)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/MechsimWarnings.cmake)
    include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/Catch2.cmake)
    enable_testing()
endif()
include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/Eigen.cmake)

add_library(mechsim_engine
    src/collision.cpp
    src/contact.cpp
    src/drag.cpp
    src/engine_error.cpp
    src/lumped_beam.cpp
    src/member_loads.cpp
    src/multibody_provider.cpp
    src/rope.cpp
    src/generalized_alpha.cpp
    src/semi_implicit_euler.cpp
    src/static_start.cpp
    src/joint_backlash.cpp
    src/transmission.cpp
)
add_library(mechsim::engine ALIAS mechsim_engine)
target_include_directories(mechsim_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mechsim_engine PUBLIC Eigen3::Eigen PRIVATE mechsim_warnings)

add_executable(mechsim_engine_tests
    tests/test_applied_reaction.cpp
    tests/test_carried_loads.cpp
    tests/test_carried_mass.cpp
    tests/test_carried_stability.cpp
    tests/test_carried_validity.cpp
    tests/test_constraints.cpp
    tests/test_contact.cpp
    tests/test_contact_manifold.cpp
    tests/test_drag.cpp
    tests/test_energy.cpp
    tests/test_errors.cpp
    tests/test_free_joint.cpp
    tests/test_joint_backlash.cpp
    tests/test_joint_limits.cpp
    tests/test_joint_springs.cpp
    tests/test_joints.cpp
    tests/test_lumped_beam.cpp
    tests/test_model_changes.cpp
    tests/test_multibody_errors.cpp
    tests/test_rope.cpp
    tests/test_rope_reaction.cpp
    tests/test_rope_taut.cpp
    tests/test_static_start.cpp
    tests/test_generalized_alpha.cpp
    tests/test_generalized_alpha_unilateral.cpp
    tests/test_generalized_alpha_elements.cpp
    tests/test_generalized_alpha_losses.cpp
    tests/test_generalized_alpha_carried.cpp
    tests/test_integrator.cpp
    tests/test_step_config.cpp
    tests/test_transmission_locking.cpp
    tests/test_transmissions.cpp
)
target_link_libraries(mechsim_engine_tests PRIVATE mechsim_engine mechsim_warnings Catch2::Catch2WithMain)
# Label `long`: the long-horizon tests, each over 60 s under unoptimised MSVC (brief M4-P1 report, section 4; 2,870 s to
# 159 s there). windows-debug skips them (`-LE "reference|long"`); windows-release and both Linux sanitizer jobs run
# them. One Catch2 spec selects them and its negation the rest, so every test is discovered exactly once.
set(MECHSIM_ENGINE_LONG_TESTS
    "\"carried validity gate: under gravity a settled loaded member*\""
    "\"carried validity: under gravity a force resonance is flagged*\""
    "\"carried validity: a ring at mid-span*\""
    "\"carried validity: the evaluation start is a whole number of steps*\""
    "\"energy: carried joints on a member with no drive*\""
    "\"carried: with the carried mass a free parent's lag stays below one half*\""
    "\"carried: a free parent just below the boundary*\""
    "\"carried validity: a member driven through another carried member*\""
    "\"carried validity: an impulse-like load is forgotten*\""
    "\"carried validity: loaded*\""
    "\"carried validity: a force at the member's first frequency*\""
    "\"a rope's snap evaluation start*\""
    "\"carried validity: the work and the flag are deterministic\""
    "\"carried: the parent's reaction from the world is the sum of the weights*\""
    "\"carried mass: a standing carriage steps bit-identically*\""
    "\"a hanging load lifted until its rope unloads*\""
    "\"carried validity: the same force at half the first frequency*\""
    "\"carried on the tier: a coasting carriage*\""
)
list(JOIN MECHSIM_ENGINE_LONG_TESTS "," mechsim_engine_long_spec)
list(TRANSFORM MECHSIM_ENGINE_LONG_TESTS PREPEND "~" OUTPUT_VARIABLE mechsim_engine_short_terms)
list(JOIN mechsim_engine_short_terms " " mechsim_engine_short_spec)
catch_discover_tests(mechsim_engine_tests TEST_SPEC "${mechsim_engine_long_spec}" PROPERTIES LABELS long)
catch_discover_tests(mechsim_engine_tests TEST_SPEC "${mechsim_engine_short_spec}")

# Analytical reference tier (T1): `ctest --preset debug-sanitize -L reference` runs exactly these.
add_executable(mechsim_engine_reference
    tests/test_reference_beam.cpp
    tests/test_reference_carried.cpp
    tests/test_reference_carried_mass.cpp
    tests/test_reference_belt.cpp
    tests/test_reference_buckling.cpp
    tests/test_reference_contact.cpp
    tests/test_reference_drag.cpp
    tests/test_reference_free_joint.cpp
    tests/test_reference_members.cpp
    tests/test_reference_pendulum.cpp
    tests/test_reference_rope.cpp
    tests/test_reference_second_order.cpp
    tests/test_reference_static_start.cpp
)
target_link_libraries(mechsim_engine_reference PRIVATE mechsim_engine mechsim_warnings Catch2::Catch2WithMain)
catch_discover_tests(mechsim_engine_reference PROPERTIES LABELS reference)
# Reference tests over 20 s in debug carry `long` as well (the windows-debug rule of `.github/workflows/cpp.yml`,
# step "Test windows-debug", and the label comment above, brief M4-P2a; TST-049 states the rule). Catch's discovery
# flattens a label list, so an include file read after the discovered tests sets both labels on these.
set(MECHSIM_ENGINE_REFERENCE_LONG_TESTS
    "second_order: distance-row pendulum on the tier: period, amplitude, energy and drift over 20 periods"
    "second_order: four-bar on the tier: second-order energy error within the bias bound, no secular growth"
    "second_order: tree double pendulum on the tier: rise within the bias bound, no secular growth over 100 periods"
    "second_order: distance-row pendulum with the bob on a free joint: period, amplitude, energy over 100 periods"
)
set(mechsim_engine_reference_long_file "${CMAKE_CURRENT_BINARY_DIR}/mechsim_engine_reference_long.cmake")
file(WRITE "${mechsim_engine_reference_long_file}" "")
foreach(name IN LISTS MECHSIM_ENGINE_REFERENCE_LONG_TESTS)
    file(APPEND "${mechsim_engine_reference_long_file}"
        "set_tests_properties([==[${name}]==] PROPERTIES LABELS \"reference;long\")\n")
endforeach()
set_property(DIRECTORY APPEND PROPERTY TEST_INCLUDE_FILES "${mechsim_engine_reference_long_file}")
