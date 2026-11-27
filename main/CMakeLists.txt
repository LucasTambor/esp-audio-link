idf_component_register(
    SRCS
        "main.c"
        "app_config.c"
        "board_init.c"
        "uac1_device.c"
        "ui.c"
    INCLUDE_DIRS
        "."
        "tusb"
    REQUIRES
        audio_module
        es8388_audio
        espressif__m5stack_core_s3_noglib
        espressif__esp_codec_dev
        espressif__tinyusb
        espressif__esp_lvgl_adapter
        lvgl__lvgl
        esp_lcd
        esp_driver_gpio
        esp_driver_i2c
        esp_hal_i2c
        esp_hw_support
        nvs_flash
)

idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PUBLIC "${CMAKE_CURRENT_LIST_DIR}/tusb")

# Work around upstream m5stack_core_s3_noglib v4.1.0 leaving unused static lv_indev_t* unguarded
idf_component_get_property(bsp_lib espressif__m5stack_core_s3_noglib COMPONENT_LIB)
target_compile_definitions(${bsp_lib} PRIVATE lv_indev_t=void)
