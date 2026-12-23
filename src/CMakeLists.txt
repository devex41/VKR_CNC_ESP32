idf_component_register(
    SRCS "main.cpp" "linear_encoder.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_timer
    REQUIRES esp_driver_pcnt esp_driver_gpio
)
