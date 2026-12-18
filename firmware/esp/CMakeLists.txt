# Прошивка ESP-узла blimpnet (трек C3): роутер flood+TTL поверх ESP-NOW и UART.
# Ядро протокола — общий src/core/net (тот же код, что в прошивке FC и тестах).
#
# Сборка:
#   . $IDF_PATH/export.sh
#   idf.py set-target esp32s3   # или esp32
#   idf.py build flash monitor
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(blimp_node)
