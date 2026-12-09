# Tier 1 structural integrity party (INT-023 to INT-028, ADR 0010): a kernel party over the physics outputs.
add_library(mechsim_integrity
    src/beam.cpp
    src/integrity_party.cpp
    src/limits.cpp
)
add_library(mechsim::integrity ALIAS mechsim_integrity)
target_include_directories(mechsim_integrity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mechsim_integrity PUBLIC mechsim_kernel PRIVATE mechsim_warnings)

add_executable(mechsim_integrity_tests
    tests/test_integrity_party.cpp
    tests/test_integrity_native.cpp
    tests/test_integrity_tier2.cpp
)
target_link_libraries(mechsim_integrity_tests PRIVATE
    mechsim_integrity mechsim_physics_native mechsim_warnings Catch2::Catch2WithMain)
# Label `long` (TST-049, the engine's rule, core/engine/CMakeLists.txt): the two tests that make two whole native
# runs each, left out of the Windows debug test step only.
set(mechsim_integrity_long_spec
    "\"tier 2 leaves the tier 1 events unchanged up to its first model change\",\"a native run with integrity runs twice bitwise\"")
set(mechsim_integrity_short_spec
    "~\"tier 2 leaves the tier 1 events unchanged up to its first model change\" ~\"a native run with integrity runs twice bitwise\"")
catch_discover_tests(mechsim_integrity_tests TEST_SPEC "${mechsim_integrity_long_spec}" TEST_PREFIX "integrity."
    PROPERTIES LABELS long)
catch_discover_tests(mechsim_integrity_tests TEST_SPEC "${mechsim_integrity_short_spec}" TEST_PREFIX "integrity.")
