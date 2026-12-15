idf_component_register(
    SRCS "app_main.c" "board.c" "board_rgb.c" "mission.c" "line_follow.c" "drift.c" "wheel_sync.c" "settings.c" "setup_web.c" "test_log.c" "cloud_control.c" "servo_probe.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_mcpwm esp_driver_pcnt esp_driver_rmt esp_driver_uart
                  esp_event esp_hal_gpio esp_http_client esp_http_server lwip mbedtls esp_hw_support esp_netif esp_system esp_timer esp_wifi nvs_flash
    EMBED_TXTFILES "setup.html"
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)
