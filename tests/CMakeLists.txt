# Host-side tests of the firmware's signal processing (signalProcessing/)
# and of the in-tree CMSIS-DSP copy, against a recording fake of the few
# HAL calls cppmain.cpp makes (fakes/). Not the firmware build, which is
# the top-level CMakeLists.txt with the ARM toolchain:
#   cmake -S tests -B build-tests && cmake --build build-tests && ctest --test-dir build-tests
# -DCOVERAGE=ON adds gcc --coverage, for gcovr.
cmake_minimum_required(VERSION 3.16)
project(motor_controller_host_tests C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(COVERAGE "Build with gcc --coverage" OFF)
if(COVERAGE)
    add_compile_options(--coverage -O0 -g)
    add_link_options(--coverage)
endif()
add_compile_options(-Wall -Wextra)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(CMSIS_DSP ${REPO}/signalProcessing/CMSIS-DSP)

# CMSIS-DSP's own host configuration (the one its Python wrapper uses):
# plain-C intrinsics from dsp/none.h instead of Cortex-M instructions.
add_library(cmsis_dsp_host STATIC ${CMSIS_DSP}/Source/ControllerFunctions/arm_pid_init_f32.c)
target_include_directories(cmsis_dsp_host PUBLIC ${CMSIS_DSP}/Include)
target_compile_definitions(cmsis_dsp_host PUBLIC __GNUC_PYTHON__)

add_executable(test_cmsis_dsp test_cmsis_dsp.cpp)
target_include_directories(test_cmsis_dsp PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(test_cmsis_dsp PRIVATE cmsis_dsp_host)

# cppmain.cpp is compiled into the test (see test_cppmain.cpp); the fakes
# directory comes first, so its main.h and stm32f4xx*.h stand in for the HAL.
add_executable(test_cppmain test_cppmain.cpp fakes/fake_hal.cpp)
target_include_directories(test_cppmain PRIVATE
    fakes
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${REPO}/signalProcessing/src
    ${REPO}/signalProcessing/public)
target_link_libraries(test_cppmain PRIVATE cmsis_dsp_host)

# The USB device library with the firmware's descriptors and CDC interface,
# against the real STM32F4 headers; test_usb.c stands in for the low-level
# driver (USB_DEVICE/Target/usbd_conf.c), which needs the HAL.
set(USB_LIB ${REPO}/Middlewares/ST/STM32_USB_Device_Library)
add_executable(test_usb test_usb.c
    ${USB_LIB}/Core/Src/usbd_core.c
    ${USB_LIB}/Core/Src/usbd_ctlreq.c
    ${USB_LIB}/Core/Src/usbd_ioreq.c
    ${USB_LIB}/Class/CDC/Src/usbd_cdc.c
    ${REPO}/USB_DEVICE/App/usbd_desc.c
    ${REPO}/USB_DEVICE/App/usbd_cdc_if.c)
target_include_directories(test_usb PRIVATE
    ${REPO}/USB_DEVICE/App
    ${REPO}/USB_DEVICE/Target
    ${REPO}/Core/Inc
    ${REPO}/Drivers/STM32F4xx_HAL_Driver/Inc
    ${REPO}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${REPO}/Drivers/CMSIS/Include
    ${USB_LIB}/Core/Inc
    ${USB_LIB}/Class/CDC/Inc)
target_compile_definitions(test_usb PRIVATE STM32F407xx USE_HAL_DRIVER _GNU_SOURCE)
# The device headers turn 32-bit register addresses into pointers, which a
# 64-bit host warns about; nothing here dereferences one but the unique ID,
# which the test maps.
target_compile_options(test_usb PRIVATE -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Wno-overflow)

enable_testing()
add_test(NAME usb COMMAND test_usb)
add_test(NAME cmsis_dsp COMMAND test_cmsis_dsp)
add_test(NAME cppmain COMMAND test_cppmain)
