idf_component_register(
    SRCS "trajectory_planner.c" "main.c" "navigation_math.c" "wheel_controller.c"
    INCLUDE_DIRS "."
    REQUIRES bmi160 vl53l0x i2cdev esp_driver_gpio esp_driver_i2c
            esp_driver_ledc esp_timer
)
