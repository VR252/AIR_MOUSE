idf_component_register(SRCS "mouse_input.c" "main.c" "hid_device_le_prf.c" "hid_dev.c" "esp_hidd_prf_api.c" 
                    INCLUDE_DIRS "."
                    REQUIRES driver nvs_flash bt esp_hid Accelerometer Orientation)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-const-variable)
                    
