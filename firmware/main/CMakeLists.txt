idf_component_register(
    SRCS
        "app_main.c"
        "race_core.c"
        "render.c"
        "link_proto.c"
        "hid_gamepad.c"
        "display_tab5.c"
        "usb_gamepad.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer nvs_flash esp_lcd
)
