# STM32 H7 board layer (ADR 0019): one linked image <app>.elf with <app>.map per application, target build only.
set(MECHSIM_H7_DIR ${CMAKE_CURRENT_LIST_DIR})
set(MECHSIM_H7_SOURCES ${MECHSIM_H7_DIR}/startup.c ${MECHSIM_H7_DIR}/board.c ${MECHSIM_H7_DIR}/board_core.c)

function(mechsim_fw_add_board_image app)
    add_executable(${app}_image ${MECHSIM_H7_SOURCES})
    mechsim_fw_configure_app(${app}_image)
    target_include_directories(${app}_image PRIVATE ${MECHSIM_H7_DIR})
    # Vendor headers are system headers: the project's warning set applies to the board layer's own code.
    target_include_directories(${app}_image SYSTEM PRIVATE
        ${MECHSIM_H7_DIR}/vendor/cmsis_core ${MECHSIM_H7_DIR}/vendor/cmsis_device_h7)
    target_link_libraries(${app}_image PRIVATE ${app})
    target_link_options(${app}_image PRIVATE
        -T${MECHSIM_H7_DIR}/stm32h7.ld -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections
        -Wl,-Map=$<TARGET_FILE_DIR:${app}_image>/${app}.map)
    set_target_properties(${app}_image PROPERTIES OUTPUT_NAME ${app} SUFFIX .elf LINK_DEPENDS ${MECHSIM_H7_DIR}/stm32h7.ld)
endfunction()
