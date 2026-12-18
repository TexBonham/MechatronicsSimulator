# STM32 H7 board layer (ADR 0019): one linked image <app>.elf with <app>.map per application, target build only.
set(MECHSIM_H7_DIR ${CMAKE_CURRENT_LIST_DIR})
set(MECHSIM_H7_SOURCES ${MECHSIM_H7_DIR}/startup.c ${MECHSIM_H7_DIR}/board.c ${MECHSIM_H7_DIR}/board_core.c)
# The design's bus index, I2C clock and frame channel (FW-050 to FW-052) as cache variables, so a caller never passes
# CMAKE_C_FLAGS, which would replace the preset's CPU flags (CMAKE_C_FLAGS_INIT); empty keeps board_blocks.h's default.
set(MECHSIM_H7_I2C_BUS "" CACHE STRING "Board interface bus index I2C1 serves (empty: board_blocks.h's 0)")
set(MECHSIM_H7_I2C_HZ "" CACHE STRING "I2C1 clock in Hz (empty: board_blocks.h's 400000)")
set(MECHSIM_H7_FRAME_CHANNEL "" CACHE STRING "Frame channel the HX711 pins serve (empty: board_blocks.h's 0)")

function(mechsim_fw_add_board_image app)
    add_executable(${app}_image ${MECHSIM_H7_SOURCES})
    mechsim_fw_configure_app(${app}_image)
    target_include_directories(${app}_image PRIVATE ${MECHSIM_H7_DIR})
    # Vendor headers are system headers: the project's warning set applies to the board layer's own code.
    target_include_directories(${app}_image SYSTEM PRIVATE
        ${MECHSIM_H7_DIR}/vendor/cmsis_core ${MECHSIM_H7_DIR}/vendor/cmsis_device_h7)
    target_link_libraries(${app}_image PRIVATE ${app})
    foreach(setting MECHSIM_H7_I2C_BUS MECHSIM_H7_I2C_HZ MECHSIM_H7_FRAME_CHANNEL)
        if(NOT ${setting} STREQUAL "")
            target_compile_definitions(${app}_image PRIVATE ${setting}=${${setting}}u)
        endif()
    endforeach()
    target_link_options(${app}_image PRIVATE
        -T${MECHSIM_H7_DIR}/stm32h7.ld -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections
        -Wl,-Map=$<TARGET_FILE_DIR:${app}_image>/${app}.map)
    set_target_properties(${app}_image PROPERTIES OUTPUT_NAME ${app} SUFFIX .elf LINK_DEPENDS ${MECHSIM_H7_DIR}/stm32h7.ld)
endfunction()
