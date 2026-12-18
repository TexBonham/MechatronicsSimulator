# Emulated-controller runtime on Renode (ADR 0019): the vendored External Control client and the runtime, Linux only
# (decision 7). On other hosts the runtime's entry points refuse emulated mode by name.
set(MECHSIM_RENODE_CLIENT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/external_control_client)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(Threads REQUIRED)
    # The client's own set (-Wall -Wextra -Werror); GCC's -Wmaybe-uninitialized is a false positive in
    # generic_request_handler at -O2 and above (README.md beside the sources), and -Wclobbered one in channel_get at -O3
    # (the Python extension's Release build: pthread_cleanup_push is setjmp-based). No clang-tidy: vendored C.
    add_library(mechsim_renode_client STATIC
        ${MECHSIM_RENODE_CLIENT_DIR}/lib/renode_api.c
        ${MECHSIM_RENODE_CLIENT_DIR}/lib/connection.c
    )
    target_include_directories(mechsim_renode_client SYSTEM PUBLIC ${MECHSIM_RENODE_CLIENT_DIR}/include)
    target_compile_options(mechsim_renode_client PRIVATE
        -Wall -Wextra -Werror -fno-strict-aliasing $<$<C_COMPILER_ID:GNU>:-Wno-maybe-uninitialized -Wno-clobbered>)
    target_link_libraries(mechsim_renode_client PRIVATE Threads::Threads)
    set_target_properties(mechsim_renode_client PROPERTIES
        C_CLANG_TIDY "" POSITION_INDEPENDENT_CODE ON)
endif()

# The runtime: standard types only in its header (CTL-017); the client and the board interface stay in src/.
add_library(mechsim_controller_renode)
add_library(mechsim::controller_renode ALIAS mechsim_controller_renode)
target_include_directories(mechsim_controller_renode PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mechsim_controller_renode PUBLIC mechsim_controller PRIVATE mechsim_warnings)
# Linked into the Python extension (core/bindings), a shared object.
set_target_properties(mechsim_controller_renode PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(mechsim_controller_renode PRIVATE src/renode_controller_runtime.cpp)
    target_include_directories(mechsim_controller_renode SYSTEM PRIVATE ${MECHSIM_BOARD_INTERFACE_DIR})
    target_link_libraries(mechsim_controller_renode PRIVATE mechsim_renode_client)
else()
    target_sources(mechsim_controller_renode PRIVATE src/renode_unavailable.cpp)
    target_compile_definitions(mechsim_controller_renode PRIVATE MECHSIM_HOST_SYSTEM="${CMAKE_SYSTEM_NAME}")
endif()

# Tests that need Renode run when MECHSIM_RENODE_PATH names the pinned release and skip otherwise (label renode).
# They use POSIX process control, so they build on Linux only; elsewhere one case checks the refusal by host.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(mechsim_controller_renode_tests tests/test_renode_runtime.cpp)
    target_compile_definitions(mechsim_controller_renode_tests PRIVATE
        MECHSIM_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../../.."
        MECHSIM_TEST_RENODE_WORK="${CMAKE_CURRENT_BINARY_DIR}/renode_work")
    # The tests also reach src/step_tally.hpp (no client types): the step accounting has no conforming image to drive it.
    target_include_directories(mechsim_controller_renode_tests PRIVATE src)
else()
    add_executable(mechsim_controller_renode_tests tests/test_renode_unavailable.cpp)
endif()
target_link_libraries(mechsim_controller_renode_tests
    PRIVATE mechsim_controller_renode mechsim_warnings Catch2::Catch2WithMain)
catch_discover_tests(mechsim_controller_renode_tests PROPERTIES LABELS renode)

# The refusing build compiled and tested on Linux as well, so its contract does not wait for a Windows job (brief
# M5-K5c); it links the controller core, not the Linux runtime it stands in for.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(mechsim_controller_renode_refusing_tests src/renode_unavailable.cpp tests/test_renode_unavailable.cpp)
    target_include_directories(mechsim_controller_renode_refusing_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_compile_definitions(mechsim_controller_renode_refusing_tests PRIVATE
        MECHSIM_HOST_SYSTEM="${CMAKE_SYSTEM_NAME} (refusing build under test)")
    target_link_libraries(mechsim_controller_renode_refusing_tests
        PRIVATE mechsim_controller mechsim_warnings Catch2::Catch2WithMain)
    catch_discover_tests(mechsim_controller_renode_refusing_tests)
endif()
