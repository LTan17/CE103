idf_component_register(
    SRCS "TaskManager.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        Controller 
        wifi_manager
        dashboard_client
        esp_driver_gptimer 
        esp_timer 
        Encoder 
        TFT 
        Button 
        esp_driver_uart 
        driver
        nvs_flash
)