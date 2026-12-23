include(${CMAKE_CURRENT_SOURCE_DIR}/../../core/cmake/Catch2.cmake)

# Same sources as mechsim_fw_app, built with non-default sizes and timing to exercise the override macros.
mechsim_fw_add_app(mechsim_fw_app_variant)
target_compile_definitions(mechsim_fw_app_variant
    PRIVATE MECHSIM_APP_READY_TICKS=1u
    PUBLIC MECHSIM_APP_TICK_HZ=250u)

function(mechsim_fw_add_test name app)
    add_executable(${name} ${name}.cpp)
    set_target_properties(${name} PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
    target_compile_options(${name} PRIVATE ${MECHSIM_FW_WARNINGS})
    target_link_libraries(${name} PRIVATE ${app} Catch2::Catch2WithMain)
    catch_discover_tests(${name} TEST_PREFIX "${name}: ")
endfunction()

mechsim_fw_add_test(test_fw_reference mechsim_fw_app)
mechsim_fw_add_test(test_fw_variant mechsim_fw_app_variant)

# Gantry controller as shipped, and a variant with the queue policy and a 500 Hz tick to exercise the macros.
mechsim_fw_add_app(mechsim_fw_gantry_variant ${MECHSIM_FW_GANTRY_SOURCES})
target_compile_definitions(mechsim_fw_gantry_variant
    PRIVATE GANTRY_NEW_TARGET_POLICY=1 GANTRY_TX_QUEUE_BYTES=64u
    PUBLIC MECHSIM_APP_TICK_HZ=500u)
# A third with the lift at the 8 mm screw's own step scale (unequal per-axis scales).
mechsim_fw_add_app(mechsim_fw_gantry_scale ${MECHSIM_FW_GANTRY_SOURCES})
target_compile_definitions(mechsim_fw_gantry_scale
    PUBLIC GANTRY_STEPS_PER_M_LIFT=400000 GANTRY_COUNTS_PER_M_LIFT=300000)
mechsim_fw_add_test(test_gantry mechsim_fw_gantry)
mechsim_fw_add_test(test_gantry_variant mechsim_fw_gantry_variant)
mechsim_fw_add_test(test_gantry_scale mechsim_fw_gantry_scale)
mechsim_fw_add_test(test_gantry_sensors mechsim_fw_gantry)
target_include_directories(test_gantry_sensors PRIVATE ${MECHSIM_FW_APP_ROOT}/gantry)
mechsim_fw_add_test(test_gantry_sway mechsim_fw_gantry)
target_include_directories(test_gantry_sway PRIVATE ${MECHSIM_FW_APP_ROOT}/gantry)
target_include_directories(test_gantry PRIVATE ${MECHSIM_FW_APP_ROOT}/gantry)
target_include_directories(test_gantry_variant PRIVATE ${MECHSIM_FW_APP_ROOT}/gantry)
target_include_directories(test_gantry_scale PRIVATE ${MECHSIM_FW_APP_ROOT}/gantry)
mechsim_fw_add_test(test_arm mechsim_fw_arm)
target_include_directories(test_arm PRIVATE ${MECHSIM_FW_APP_ROOT}/arm)

# The H7 board layer's portable part (ADR 0019), built for the host checks only; the image is the stm32h7 preset's.
add_library(mechsim_board_stm32h7_core STATIC ${MECHSIM_FW_BOARD_ROOT}/stm32h7/board_core.c)
mechsim_fw_configure_app(mechsim_board_stm32h7_core)
target_include_directories(mechsim_board_stm32h7_core PUBLIC ${MECHSIM_FW_BOARD_ROOT}/stm32h7)
mechsim_fw_add_test(test_board_stm32h7 mechsim_board_stm32h7_core)

set(fixtures ${CMAKE_CURRENT_SOURCE_DIR}/fixtures)
function(mechsim_fw_add_include_check name file)
    add_test(NAME "fw_include_check: ${name}"
        COMMAND ${CMAKE_COMMAND} -DAPP_ROOT=${fixtures} -DBOARD_HEADER=${MECHSIM_BOARD_HEADER}
        -DFILES=${fixtures}/${file} -P ${MECHSIM_FW_INCLUDE_CHECK})
    set_tests_properties("fw_include_check: ${name}" PROPERTIES LABELS "FW-005;FW-006" ${ARGN})
endfunction()

mechsim_fw_add_include_check("accepts board, freestanding and local headers" good_include.c
    PASS_REGULAR_EXPRESSION "firmware_include_check: 1 files clean")
mechsim_fw_add_include_check("rejects stdio.h" bad_include.c
    PASS_REGULAR_EXPRESSION "bad_include.c:1: rejected include <stdio\\.h>")
mechsim_fw_add_include_check("rejects a path escaping the app tree" bad_escape.c
    PASS_REGULAR_EXPRESSION "bad_escape.c:1: rejected include \"\\.\\./\\.\\./app/app_debug\\.h\"")
mechsim_fw_add_include_check("rejects a simulator header" bad_simulator.c
    PASS_REGULAR_EXPRESSION "bad_simulator.c:2: rejected include \"core/signals/signal\\.h\"")
mechsim_fw_add_include_check("rejects a macro include" bad_macro.c
    PASS_REGULAR_EXPRESSION "bad_macro.c:2: rejected include form")
mechsim_fw_add_include_check("rejects a missing local header" bad_missing.c
    PASS_REGULAR_EXPRESSION "bad_missing.c:1: rejected include \"absent\\.h\"")
add_test(NAME "fw_include_check: rejects loose sources in firmware/board/"
    COMMAND ${CMAKE_COMMAND} -DAPP_ROOT=${fixtures} -DFILES=${fixtures}/good_include.c
    -DBOARD_HEADER=${MECHSIM_BOARD_HEADER} -DBOARD_ROOT=${fixtures}/board_loose -P ${MECHSIM_FW_INCLUDE_CHECK})
set_tests_properties("fw_include_check: rejects loose sources in firmware/board/" PROPERTIES
    LABELS "FW-012" PASS_REGULAR_EXPRESSION "loose_vendor.c: source outside firmware/board/<chip>/")
add_test(NAME "fw_include_check: accepts the shipped firmware/app/"
    COMMAND ${CMAKE_COMMAND} -DAPP_ROOT=${MECHSIM_FW_APP_ROOT} -DBOARD_ROOT=${MECHSIM_FW_BOARD_ROOT}
    -DBOARD_HEADER=${MECHSIM_BOARD_HEADER} -P ${MECHSIM_FW_INCLUDE_CHECK})
set_tests_properties("fw_include_check: accepts the shipped firmware/app/" PROPERTIES LABELS "FW-005;FW-006;FW-012")
mechsim_fw_add_include_check("rejects an absolute path" bad_absolute.c
    PASS_REGULAR_EXPRESSION "bad_absolute.c:1: rejected include \"/usr/include/stdio\\.h\"")
mechsim_fw_add_include_check("rejects a mismatched angle delimiter" bad_mismatch_angle.c
    PASS_REGULAR_EXPRESSION "bad_mismatch_angle.c:1: rejected include form")
mechsim_fw_add_include_check("rejects a mismatched quote delimiter" bad_mismatch_quote.c
    PASS_REGULAR_EXPRESSION "bad_mismatch_quote.c:1: rejected include form")
mechsim_fw_add_include_check("rejects trailing text after an include" bad_trailing.c
    PASS_REGULAR_EXPRESSION "bad_trailing.c:1: rejected include form")
mechsim_fw_add_include_check("rejects an include a comment, splice, digraph or literal hides" bad_hidden.c
    PASS_REGULAR_EXPRESSION "bad_hidden.c:1: rejected include <stdio\\.h>.*bad_hidden.c:2: rejected include <stdlib\\.h>.*bad_hidden.c:3: rejected include <string\\.h>.*bad_hidden.c:4: rejected include <math\\.h>.*bad_hidden.c:7: rejected include <time\\.h>.*bad_hidden.c:8: rejected include <errno\\.h>.*bad_hidden.c:11: rejected include <signal\\.h>.*bad_hidden.c:13: rejected include <locale\\.h>.*bad_hidden.c:17: rejected include <assert\\.h>")
mechsim_fw_add_include_check("rejects what a compiler warning alone would tell" bad_unread.c
    PASS_REGULAR_EXPRESSION "bad_unread.c:1: rejected include form '#import.*bad_unread.c:2: rejected include form '#embed.*bad_unread.c:3: rejected include form '#include_next.*bad_unread.c:4: rejected trigraph.*bad_unread.c:5: rejected trigraph.*bad_unread.c:6: rejected trigraph.*bad_unread.c:7: rejected header name.*bad_unread.c:8: rejected header name.*bad_unread.c:10: rejected pragma.*bad_unread.c:11: rejected pragma.*bad_unread.c:12: rejected pragma")
mechsim_fw_add_include_check("refuses a NUL byte" bad_nul.c
    PASS_REGULAR_EXPRESSION "bad_nul.c: holds the control byte 0x00")
mechsim_fw_add_include_check("refuses a control byte" bad_control_byte.c
    PASS_REGULAR_EXPRESSION "bad_control_byte.c: holds the control byte 0x05")
mechsim_fw_add_include_check("refuses a lone carriage return" bad_lone_cr.c
    PASS_REGULAR_EXPRESSION "bad_lone_cr.c: holds a carriage return without a line feed")
mechsim_fw_add_include_check("refuses a trigraph that joins lines" bad_trigraph_splice.c
    PASS_REGULAR_EXPRESSION "bad_trigraph_splice.c: ends a line with the trigraph")
mechsim_fw_add_include_check("refuses a comment left open" bad_open_comment.c
    PASS_REGULAR_EXPRESSION "bad_open_comment.c: ends inside a comment")
mechsim_fw_add_include_check("accepts text that only looks like an include" good_lookalikes.c
    PASS_REGULAR_EXPRESSION "firmware_include_check: 1 files clean")
add_test(NAME "fw_include_check: reads a file of any suffix in the app tree"
    COMMAND ${CMAKE_COMMAND} -DAPP_ROOT=${fixtures}/any_suffix -DBOARD_HEADER=${MECHSIM_BOARD_HEADER}
    -P ${MECHSIM_FW_INCLUDE_CHECK})
set_tests_properties("fw_include_check: reads a file of any suffix in the app tree" PROPERTIES
    LABELS "FW-005;FW-006" PASS_REGULAR_EXPRESSION "table\\.inc:2: rejected include <stdio\\.h>")
mechsim_fw_add_include_check("rejects a board header shadowed in the app tree" shadow/uses_board.c
    PASS_REGULAR_EXPRESSION "uses_board.c:1: mechsim_board.h resolves to .*shadow/mechsim_board\\.h, not .*board_interface/mechsim_board\\.h")
mechsim_fw_add_include_check("rejects a file named mechsim_board.h in the app tree" shadow/mechsim_board.h
    PASS_REGULAR_EXPRESSION "shadow/mechsim_board\\.h: shadows board_interface/mechsim_board\\.h")
add_test(NAME "fw_include_check: requires the board_interface header"
    COMMAND ${CMAKE_COMMAND} -DAPP_ROOT=${fixtures} -DBOARD_HEADER=${fixtures}/absent/mechsim_board.h
    -DFILES=${fixtures}/good_include.c -P ${MECHSIM_FW_INCLUDE_CHECK})
set_tests_properties("fw_include_check: requires the board_interface header" PROPERTIES
    LABELS "FW-005;FW-006" PASS_REGULAR_EXPRESSION "BOARD_HEADER does not name the board_interface")
