idf_component_register(
    SRCS
        "app_main.cpp"
        "channel_mgr.cpp"
        "console.cpp"
        "led_status.cpp"
        "led_ws2812.cpp"
        "node_config.cpp"
        "ota.cpp"
        "rpc.cpp"
        "transport_espnow.cpp"
        "transport_uart.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES nvs_flash esp_wifi esp_netif esp_event esp_timer esp_driver_rmt app_update driver
)

# Общее ядро blimpnet (src/core) — тот же код, что в прошивке FC и хост-тестах.
target_include_directories(${COMPONENT_LIB} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../src)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_20)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall)
