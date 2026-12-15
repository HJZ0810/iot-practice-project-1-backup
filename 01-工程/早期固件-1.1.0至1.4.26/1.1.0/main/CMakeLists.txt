idf_component_register(
    SRCS "app_main.c" "board.c" "mission.c" "settings.c" "setup_web.c" "run_trace.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_driver_uart
                  esp_event esp_hal_gpio esp_http_server esp_hw_support esp_netif esp_system esp_timer esp_wifi nvs_flash
    EMBED_TXTFILES "setup.html"
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)
