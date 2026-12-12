# Emulated-controller runtime on Renode (ADR 0019): the vendored External Control client and the runtime, Linux only
# (decision 7). On other hosts the runtime's entry points refuse emulated mode by name.
set(MECHSIM_RENODE_CLIENT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/external_control_client)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(Threads REQUIRED)
    # The client's own set (-Wall -Wextra -Werror); GCC's -Wmaybe-uninitialized is a false positive in
    # generic_request_handler at -O2 and above (README.md beside the sources). No clang-tidy: vendored C.
    add_library(mechsim_renode_client STATIC
        ${MECHSIM_RENODE_CLIENT_DIR}/lib/renode_api.c
        ${MECHSIM_RENODE_CLIENT_DIR}/lib/connection.c
    )
    target_include_directories(mechsim_renode_client SYSTEM PUBLIC ${MECHSIM_RENODE_CLIENT_DIR}/include)
    target_compile_options(mechsim_renode_client PRIVATE
        -Wall -Wextra -Werror -fno-strict-aliasing $<$<C_COMPILER_ID:GNU>:-Wno-maybe-uninitialized>)
    target_link_libraries(mechsim_renode_client PRIVATE Threads::Threads)
    set_target_properties(mechsim_renode_client PROPERTIES
        C_CLANG_TIDY "" POSITION_INDEPENDENT_CODE ON)
endif()

