idf_component_register(
    SRCS "race_preview.c" "lan_ota.c" "app_main.c" "board.c" "board_rgb.c" "imu.c" "mission.c" "line_follow.c" "gray_model.c" "ai_track.c" "track_record.c" "course.c" "race_nav.c" "race_drift.c" "settings.c" "setup_web.c" "test_log.c" "cloud_control.c" "servo_probe.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES app_update esp_app_format esp_driver_i2c esp_driver_gpio esp_driver_ledc esp_driver_mcpwm esp_driver_pcnt esp_driver_rmt esp_driver_uart
                  esp_event esp_hal_gpio esp_http_client esp_http_server lwip mbedtls esp_hw_support esp_netif esp_system esp_timer esp_wifi nvs_flash
)
idf_build_get_property(g2_version PROJECT_VER)
if(g2_version STREQUAL "1.6.48-g2")
    target_sources(${COMPONENT_LIB} PRIVATE "training.c")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE G2_TRAINING=1)
endif()
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

# The hardware atomic operations in board.c only access its internal DRAM
# guard words. The PSRAM workaround remains enabled for all other sources.
if(CONFIG_STDATOMIC_S32C1I_SPIRAM_WORKAROUND AND CONFIG_IDF_TOOLCHAIN_GCC)
    set_source_files_properties(board.c PROPERTIES COMPILE_OPTIONS "-mno-disable-hardware-atomics")
endif()

# Keep the real-time text footprint small when Wi-Fi competes for flash.
if(CONFIG_IDF_TOOLCHAIN_GCC)
    set_source_files_properties(line_follow.c app_main.c race_preview.c PROPERTIES COMPILE_OPTIONS "-Os")
endif()
