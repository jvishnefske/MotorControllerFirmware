# build as top level project for testing, and developement
project(signalProcessing)
cmake_minimum_required(VERSION 3.10)
list(APPEND CMAKE_PREFIX_PATH $CMAKE_CURRENT_SOURCE_DIR/cmake)
set(ARM_CPU "cortex-m4")

# Minimal in-tree copy of Arm CMSIS-DSP (CMSIS_5 5.9.0), see CMSIS-DSP/README.md.
# Only arm_pid_init_f32 is a library function the firmware links; the other
# controller functions it uses are static inline in dsp/controller_functions.h.
# The compile definitions and options below are the ones the upstream
# CMSIS-DSP CMake build (configCore/configDsp/Toolchain/GCC.cmake) applied to
# CMSISDSPController for ARM_CPU=cortex-m4, so the object code is unchanged.
set(CMSIS_DSP ${CMAKE_CURRENT_SOURCE_DIR}/CMSIS-DSP)
add_library(CMSISDSPController STATIC
        ${CMSIS_DSP}/Source/ControllerFunctions/arm_pid_init_f32.c
        )
target_include_directories(CMSISDSPController PUBLIC ${CMSIS_DSP}/Include)
target_compile_definitions(CMSISDSPController PUBLIC CORTEXM)
target_compile_definitions(CMSISDSPController PRIVATE ARMCM4_FP ARM_MATH_LOOPUNROLL)
target_compile_options(CMSISDSPController PUBLIC -mfloat-abi=hard -mlittle-endian -mthumb -mfpu=fpv4-sp-d16)
target_link_options(CMSISDSPController PUBLIC -mfloat-abi=hard -mcpu=${ARM_CPU} -mfpu=fpv4-sp-d16)

add_library(signalProcessing
        src/cppmain.cpp
        src/KalmanFilter.cpp
        src/ChainableObserver.cpp
        )
target_include_directories(signalProcessing PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/public
        )
target_include_directories(signalProcessing PRIVATE
        ../
        ${CMAKE_CURRENT_SOURCE_DIR}
        )
target_include_directories(signalProcessing PRIVATE ${CMSIS_DSP}/Include)
target_link_libraries(signalProcessing PRIVATE
        CMSISDSPController
        )
target_compile_options(signalProcessing PRIVATE ${COMPILE_WARN_OPTIONS})
# skip unit test if we are compiling with arm-none-eabi
message(STATUS "Compiling with ${CMAKE_SYSTEM_PROCESSOR}")
# add test folder only if system processor is x86
if("${CMAKE_SYSTEM_PROCESSOR}" STREQUAL "x86")
    message(STATUS "Adding test folder")
    add_subdirectory(test)
endif()
target_link_libraries(signalProcessing PRIVATE -Werror=pedantic -Werror=conversion)

