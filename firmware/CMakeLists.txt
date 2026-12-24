# Firmware tree, configured on its own: cmake --preset host | arm-none-eabi (C2, FW-007).
cmake_minimum_required(VERSION 3.28)
project(mechsim_firmware LANGUAGES C)

option(MECHSIM_FW_BUILD_TESTS "Build the host test executable (Catch2, C++)" OFF)

include(cmake/FirmwareWarnings.cmake)

set(MECHSIM_FW_APP_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/app)
set(MECHSIM_FW_BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/board)
set(MECHSIM_FW_INCLUDE_CHECK ${CMAKE_CURRENT_SOURCE_DIR}/cmake/include_check.cmake)
set(MECHSIM_BOARD_INTERFACE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../board_interface)

set(MECHSIM_BOARD_HEADER ${MECHSIM_BOARD_INTERFACE_DIR}/mechsim_board.h)
set(MECHSIM_APP_TICK_HZ "" CACHE STRING "Control tick rate in Hz from the design (C4); empty keeps the header default")
set(MECHSIM_FW_BOARD "" CACHE STRING "Board layer under board/ that links one image per app in a target build (stm32h7)")
set(MECHSIM_FW_APPLICATION "" CACHE STRING
    "A design's own folder of C sources, built as target mechsim_application (FW-072); empty builds this tree's alone")

# The include check on one application root: at configure, and as target `name` before every build of what depends on it.
function(mechsim_fw_check_includes name root)
    set(check_command
        ${CMAKE_COMMAND} "-DAPP_ROOT=${root}" "-DBOARD_ROOT=${MECHSIM_FW_BOARD_ROOT}"
        "-DBOARD_HEADER=${MECHSIM_BOARD_HEADER}" -P "${MECHSIM_FW_INCLUDE_CHECK}")
    execute_process(COMMAND ${check_command} RESULT_VARIABLE check_result)
    if(NOT check_result EQUAL 0)
        message(FATAL_ERROR "firmware_include_check rejected ${root} at configure time")
    endif()
    file(GLOB_RECURSE checked_files CONFIGURE_DEPENDS "${root}/*.c" "${root}/*.h")
    add_custom_target(${name} ALL
        COMMAND ${check_command}
        DEPENDS ${checked_files} ${MECHSIM_FW_INCLUDE_CHECK}
        COMMENT "Checking the includes of ${root} (invariant 8)"
        VERBATIM)
endfunction()

mechsim_fw_check_includes(firmware_include_check "${MECHSIM_FW_APP_ROOT}")

function(mechsim_fw_configure_app name)
    set_target_properties(${name} PROPERTIES
        C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
    target_include_directories(${name} PUBLIC ${MECHSIM_BOARD_INTERFACE_DIR})
    target_compile_options(${name} PRIVATE ${MECHSIM_FW_WARNINGS})
    if(NOT MECHSIM_APP_TICK_HZ STREQUAL "")
        target_compile_definitions(${name} PUBLIC MECHSIM_APP_TICK_HZ=${MECHSIM_APP_TICK_HZ})
    endif()
    add_dependencies(${name} firmware_include_check)
endfunction()

# One app per set of entry points: the reference stub (default) or the sources passed after the name. A host build
# also gets <name>_native, the shared library the native controller runtime loads (CTL-007).
function(mechsim_fw_add_app name)
    set(sources ${ARGN})
    if(NOT sources)
        set(sources ${MECHSIM_FW_APP_ROOT}/main_tick.c)
    endif()
    add_library(${name} STATIC ${sources})
    mechsim_fw_configure_app(${name})
    if(CMAKE_CROSSCOMPILING AND NOT MECHSIM_FW_BOARD STREQUAL "")
        mechsim_fw_add_board_image(${name})
    endif()
    if(NOT CMAKE_CROSSCOMPILING)
        add_library(${name}_native SHARED ${sources})
        mechsim_fw_configure_app(${name}_native)
        # MSVC exports nothing from a DLL by default; the entry points stay free of vendor export macros (invariant 8).
        set_target_properties(${name}_native PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
    endif()
endfunction()

if(CMAKE_CROSSCOMPILING AND NOT MECHSIM_FW_BOARD STREQUAL "")
    include(${MECHSIM_FW_BOARD_ROOT}/${MECHSIM_FW_BOARD}/board.cmake)
endif()

mechsim_fw_add_app(mechsim_fw_app)

set(MECHSIM_FW_GANTRY_SOURCES ${MECHSIM_FW_APP_ROOT}/gantry/gantry.c ${MECHSIM_FW_APP_ROOT}/gantry/imu.c)
mechsim_fw_add_app(mechsim_fw_gantry ${MECHSIM_FW_GANTRY_SOURCES})
mechsim_fw_add_app(mechsim_fw_arm ${MECHSIM_FW_APP_ROOT}/arm/arm.c)

# The emulated runtime's pin map probe (core/controller/renode/tests): inputs mapped to outputs, no design. Target
# images only: it faults on purpose with an undefined instruction, which a host compiler (MSVC) need not accept.
if(CMAKE_CROSSCOMPILING AND NOT MECHSIM_FW_BOARD STREQUAL "")
    mechsim_fw_add_app(mechsim_fw_renode_probe ${MECHSIM_FW_APP_ROOT}/probe/renode_probe.c)
endif()

# A design's firmware beside its design file (firmware.application, DES-059): every C file of the folder, checked with
# the folder as its own root, under one name that no design name can make.
if(NOT MECHSIM_FW_APPLICATION STREQUAL "")
    file(GLOB_RECURSE MECHSIM_FW_APPLICATION_SOURCES CONFIGURE_DEPENDS "${MECHSIM_FW_APPLICATION}/*.c")
    if(NOT MECHSIM_FW_APPLICATION_SOURCES)
        message(FATAL_ERROR "MECHSIM_FW_APPLICATION: ${MECHSIM_FW_APPLICATION} holds no C source file")
    endif()
    mechsim_fw_check_includes(application_include_check "${MECHSIM_FW_APPLICATION}")
    # Every source depends on every header: a path the shell needs quoted ('~', '&') loses ninja the compiler's own list.
    file(GLOB_RECURSE MECHSIM_FW_APPLICATION_FILES CONFIGURE_DEPENDS LIST_DIRECTORIES false "${MECHSIM_FW_APPLICATION}/*")
    set_source_files_properties(${MECHSIM_FW_APPLICATION_SOURCES} PROPERTIES
        OBJECT_DEPENDS "${MECHSIM_FW_APPLICATION_FILES};${MECHSIM_BOARD_HEADER}")
    mechsim_fw_add_app(mechsim_application ${MECHSIM_FW_APPLICATION_SOURCES})
    add_dependencies(mechsim_application application_include_check)
    if(TARGET mechsim_application_native)
        add_dependencies(mechsim_application_native application_include_check)
    endif()
endif()

if(MECHSIM_FW_BUILD_TESTS)
    enable_language(CXX)
    enable_testing()
    add_subdirectory(tests)
endif()
