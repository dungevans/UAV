set(srcs "app_main.c" "drv_imu.c" "drv_motor.c" "drv_adc.c" "drv_cc1101.c" "virtual_handset.c")
idf_component_register(SRCS ${srcs} INCLUDE_DIRS "."
    REQUIRES common handset sim driver esp_adc esp_timer)
