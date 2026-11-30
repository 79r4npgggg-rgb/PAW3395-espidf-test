idf_component_register(
    SRCS "main.c" "paw3395.c" "raw_web.c" "motion_ble.c" "sd_logger.c"
         "motion_wifi.c" "motion_webserver.c" "motion_logger.c" "motion_protocol.c"
         "bmi270.c" "bmi270_config.c" "imu_logger.c" "yaw_estimator.c" "nav_logger.c" "trajectory.c"
         "vl53l4cd.c" "ride_filter.c" "ride_height.c" "rpm_meter.c" "spur_speed.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES bt esp_driver_gpio esp_driver_i2c esp_driver_sdspi esp_driver_spi esp_rom esp_event
                  esp_http_server esp_netif esp_timer esp_wifi fatfs lwip nvs_flash
)

# The monitor page (phases 5 and 6) is embedded gzip-compressed to save flash;
# motion_webserver.c sends it with "Content-Encoding: gzip".
idf_build_get_property(python PYTHON)
foreach(asset "index.html" "style.css" "app.js")
    set(source "${CMAKE_CURRENT_SOURCE_DIR}/web/${asset}")
    set(packed "${CMAKE_CURRENT_BINARY_DIR}/${asset}.gz")
    add_custom_command(OUTPUT "${packed}"
        COMMAND "${python}" "${CMAKE_CURRENT_SOURCE_DIR}/../tools/gzip_asset.py" "${source}" "${packed}"
        DEPENDS "${source}" "${CMAKE_CURRENT_SOURCE_DIR}/../tools/gzip_asset.py"
        VERBATIM)
    target_add_binary_data(${COMPONENT_LIB} "${packed}" BINARY)
endforeach()
