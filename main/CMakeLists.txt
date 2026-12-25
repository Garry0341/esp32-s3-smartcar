idf_component_register(
    SRCS "main.c"
         "motor.c" "sensor.c" "servo.c" "oled.c" "key.c" "adc.c"
         "line_follower.c" "intersection.c" "calibration.c" "nvs_config.c"
         "state_machine.c" "web_server.c"
    INCLUDE_DIRS "."
)
