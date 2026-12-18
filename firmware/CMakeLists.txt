cmake_minimum_required(VERSION 3.22)
project(blimp_fc LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Ядро — чистая логика без HAL: собирается и в прошивку, и в хостовые тесты.
add_library(blimp_core STATIC
    src/core/control/control.cpp
    src/core/estimator/estimator.cpp
    src/core/failsafe/failsafe.cpp
    src/core/mavlink/link.cpp
    src/core/mixer/mixer.cpp
    src/core/motors/motor_output.cpp
    src/core/rc/crsf.cpp
)
target_include_directories(blimp_core PUBLIC src)
target_link_libraries(blimp_core PUBLIC mavlink_c)
target_compile_options(blimp_core PRIVATE -Wall)

# MAVLink C-диалект (сгенерированный из dialects/blimp.xml) — общий для
# прошивки, симулятора и тестов. Регенерация: scripts/generate_mavlink.py
# SYSTEM — подавляем предупреждения сгенерированных заголовков.
add_library(mavlink_c INTERFACE)
target_include_directories(mavlink_c SYSTEM INTERFACE ${CMAKE_SOURCE_DIR}/src/core/mavlink/generated)

if(CMAKE_CROSSCOMPILING)
    # Прошивка для STM32F722 (Mamba F722 APP).
    # Тулчейн: cmake -B build-fw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake
    include(cmake/firmware.cmake)
else()
    # Хостовая сборка: юнит-тесты + симулятор.
    message(STATUS "Host build: unit tests + sim (ctest)")
    enable_testing()
    add_subdirectory(tests)
    add_subdirectory(sim)
endif()
