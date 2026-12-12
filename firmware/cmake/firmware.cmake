# Цель прошивки blimp_fc (STM32F722, Mamba F722 APP).
# Подключается из корневого CMakeLists.txt при кросс-сборке.
#
# Требуется пакет STM32CubeF7 (только Drivers/): см. scripts/fetch_hal.sh

set(STM32CUBE_F7_DIR "${CMAKE_SOURCE_DIR}/third_party/STM32CubeF7"
    CACHE PATH "Путь к пакету STM32CubeF7")

if(NOT EXISTS "${STM32CUBE_F7_DIR}/Drivers/STM32F7xx_HAL_Driver")
    message(FATAL_ERROR
        "STM32CubeF7 не найден в ${STM32CUBE_F7_DIR}.\n"
        "Скачайте его: ./scripts/fetch_hal.sh")
endif()

set(HAL_DIR   "${STM32CUBE_F7_DIR}/Drivers/STM32F7xx_HAL_Driver")
set(CMSIS_DIR "${STM32CUBE_F7_DIR}/Drivers/CMSIS")
set(DEVICE_DIR "${CMSIS_DIR}/Device/ST/STM32F7xx")

# TODO: список модулей HAL пополняем по мере появления драйверов
# (DShot — DMA/timer, DShot, ADC батареи и т.д.).
set(HAL_SOURCES
    ${HAL_DIR}/Src/stm32f7xx_hal.c
    ${HAL_DIR}/Src/stm32f7xx_hal_cortex.c
    ${HAL_DIR}/Src/stm32f7xx_hal_rcc.c
    ${HAL_DIR}/Src/stm32f7xx_hal_rcc_ex.c
    ${HAL_DIR}/Src/stm32f7xx_hal_gpio.c
    ${HAL_DIR}/Src/stm32f7xx_hal_dma.c
    ${HAL_DIR}/Src/stm32f7xx_hal_flash.c
    ${HAL_DIR}/Src/stm32f7xx_hal_flash_ex.c
    ${HAL_DIR}/Src/stm32f7xx_hal_pwr.c
    ${HAL_DIR}/Src/stm32f7xx_hal_pwr_ex.c
    ${HAL_DIR}/Src/stm32f7xx_hal_pcd.c
    ${HAL_DIR}/Src/stm32f7xx_hal_pcd_ex.c
    ${HAL_DIR}/Src/stm32f7xx_ll_usb.c
    ${HAL_DIR}/Src/stm32f7xx_hal_spi.c
    ${HAL_DIR}/Src/stm32f7xx_hal_uart.c
)

set(LD_SCRIPT "${CMAKE_SOURCE_DIR}/src/board/stm32f722_flash.ld")

add_executable(blimp_fc
    src/main.cpp
    src/board/board_mamba_f722_app.cpp
    src/board/boot_diag.cpp
    src/board/clocks.cpp
    src/board/dfu.cpp
    src/board/led.cpp
    src/board/pins.cpp
    src/board/usb_pins.cpp
    src/board/watchdog.cpp
    src/board/stm32f7xx_it.c
    src/drivers/dshot_stm32.cpp
    src/drivers/imu_icm42688.cpp
    src/drivers/rng_stm32.cpp
    src/drivers/uart_stm32.cpp
    src/drivers/usb_cdc_stm32.cpp
    ${DEVICE_DIR}/Source/Templates/system_stm32f7xx.c
    ${DEVICE_DIR}/Source/Templates/gcc/startup_stm32f722xx.s
    ${HAL_SOURCES}
)

target_compile_definitions(blimp_fc PRIVATE
    USE_HAL_DRIVER
    STM32F722xx
)

target_include_directories(blimp_fc PRIVATE
    src
    src/board
    ${HAL_DIR}/Inc
    ${HAL_DIR}/Legacy
    ${CMSIS_DIR}/Include
    ${DEVICE_DIR}/Include
)

target_compile_options(blimp_core PRIVATE
    -ffunction-sections -fdata-sections
    "$<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>"
)
target_compile_options(blimp_fc PRIVATE
    -ffunction-sections -fdata-sections
    "$<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>"
    -Wall
)

target_link_options(blimp_fc PRIVATE
    -T${LD_SCRIPT}
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_BINARY_DIR}/blimp_fc.map
)

target_link_libraries(blimp_fc PRIVATE blimp_core mavlink_c)

# Диагностический blinky: минимальный бинарь БЕЗ HAL/libc (свой стартовый код +
# прямое мигание пинами). Проверяет гипотезу «код вообще выполняется» на плате.
add_executable(blimp_blinky
    ${CMAKE_SOURCE_DIR}/src/diag/startup_min.s
    ${CMAKE_SOURCE_DIR}/src/diag/blinky_main.cpp
)
target_link_options(blimp_blinky PRIVATE
    -T${LD_SCRIPT}
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,--gc-sections
)
add_custom_command(TARGET blimp_blinky POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:blimp_blinky> ${CMAKE_BINARY_DIR}/blimp_blinky.bin
    COMMENT "Generating blimp_blinky.bin")

# Артефакты для заливки: .bin/.hex (tools/flash.sh)
add_custom_command(TARGET blimp_fc POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:blimp_fc> ${CMAKE_BINARY_DIR}/blimp_fc.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:blimp_fc> ${CMAKE_BINARY_DIR}/blimp_fc.hex
    COMMENT "Generating blimp_fc.bin / blimp_fc.hex")
