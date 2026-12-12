set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
# Core flags from the preset (stm32h7: Cortex-M7 with its double-precision FPU); the plain arm-none-eabi preset keeps
# a generic Cortex-M4 placeholder.
if(NOT DEFINED MECHSIM_FW_CPU_FLAGS)
    set(MECHSIM_FW_CPU_FLAGS "-mcpu=cortex-m4 -mthumb")
endif()
set(CMAKE_C_FLAGS_INIT "${MECHSIM_FW_CPU_FLAGS}")
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES MECHSIM_FW_CPU_FLAGS)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
