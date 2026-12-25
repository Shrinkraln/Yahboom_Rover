idf_component_register(
    SRCS "main.c" "drive.c" "x3.c" "board.c" "bridge.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer esp_wifi esp_netif esp_event nvs_flash
             esp_driver_mcpwm esp_driver_pcnt esp_driver_uart esp_driver_ledc
             micro_ros_espidf_component
    PRIV_REQUIRES esp_driver_gpio
)
