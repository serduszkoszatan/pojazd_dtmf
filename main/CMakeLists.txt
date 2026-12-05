idf_component_register(
    SRCS
        "main.c"
        "src/dtmf.c"
        "src/microphone.c"
        "src/motor.c"
        "src/uart.c"

    INCLUDE_DIRS
        "."
        "inc"
    REQUIRES
        driver
        esp_driver_i2s
        esp_driver_gpio
        log
)