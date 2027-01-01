idf_component_register(SRCS "fan_pwm.c" "fan_pwm_map.c"
                       INCLUDE_DIRS "include"
                       REQUIRES driver esp_common fan_protocol)
