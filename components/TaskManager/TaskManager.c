#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "TaskManager.h"
#include "Controller.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "esp_err.h"
#include "Encoder.h"
#include "TFT.h"
#include "Graph.h"
#include "Button.h"
#include "driver/uart.h"
#include "string.h"
#include "wifi_manager.h"
#include "dashboard_client.h"
#include "nvs_flash.h"
#include "nvs.h"

#define NVS_NAMESPACE           "wifi_cfg"
#define NVS_KEY_SSID            "ssid"
#define NVS_KEY_PASS            "pass"
#define WIFI_CONFIG_TIMEOUT_MS  20000

#define CONTROL_TIMER_ALARM_VALUE 50000
#define UART_PORT UART_NUM_0
#define UART_BAUD_RATE 115200
#define UART_RX_PIN UART_PIN_NO_CHANGE
#define UART_TX_PIN UART_PIN_NO_CHANGE

TaskHandle_t Controller_TaskHandle = NULL;
TaskHandle_t TFT_TaskHandle = NULL;

SemaphoreHandle_t btn_semaphore;
SemaphoreHandle_t param_mutex;

static const char *TAG = "TASK_MANAGER";

char rx_buf[UART_BUF_SIZE];
int idx = 0;

float temp_speed = 0.0f;
pid_t temp_pid = {.Kp = 0.0f, .Ki = 0.0f, .Kd = 0.0f, .prev_error = 0, .I = 0, .I_output_limit = 0.0f};
float setpoint = 0.0f;

bool btn1_trigger = false;
bool btn2_trigger = false;
bool btn3_trigger = false;
Button btn1, btn2, btn3;
Control_mode mode = SPEED;

bool uart_mode = false;
bool autotune_mode = false;

// Biến trạng thái giao diện: 0 = Đồng hồ tốc độ | 1 = Đồ thị
int ui_mode = 0;
static bool combo_trigger = false; // Cờ theo dõi việc nhấn giữ 2 nút

char dashboard_ip[32] = "192.168.1.224";
uint16_t dashboard_port = 9999;
char wifi_ssid[32] = "";
char wifi_pass[64] = "";
static volatile bool wifi_ssid_ready = false;
static volatile bool wifi_pass_ready = false;

static bool nvs_load_wifi_config(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return false;

    size_t ssid_len = sizeof(wifi_ssid);
    size_t pass_len = sizeof(wifi_pass);
    bool ok = (nvs_get_str(h, NVS_KEY_SSID, wifi_ssid, &ssid_len) == ESP_OK) &&
              (nvs_get_str(h, NVS_KEY_PASS, wifi_pass, &pass_len) == ESP_OK) &&
              (strlen(wifi_ssid) > 0);
    nvs_close(h);
    return ok;
}

static void nvs_save_wifi_config(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS: Không mở được namespace để ghi");
        return;
    }
    nvs_set_str(h, NVS_KEY_SSID, wifi_ssid);
    nvs_set_str(h, NVS_KEY_PASS, wifi_pass);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "NVS: Đã lưu SSID='%s'", wifi_ssid);
}

static bool wifi_initialized = false;

static void wifi_connect(const char *ssid, const char *pass) {
    if (wifi_initialized)
    {
        ESP_LOGI(TAG, "WiFi: deinit trước khi kết nối lại...");
        wifi_manager_deinit();
        wifi_initialized = false;
    }
    ESP_LOGI(TAG, "WiFi: kết nối tới SSID='%s'", ssid);
    wifi_manager_init_sta(ssid, pass);
    wifi_initialized = true;
}

void IRAM_ATTR isr_handler(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(btn_semaphore, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken)
    {
        portYIELD_FROM_ISR();
    }
}

static void uart_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_driver_install(UART_PORT, 1024, 1024, 0, NULL, 0);
    uart_param_config(UART_PORT, &uart_config);
    uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void uart_process_command(const char *cmd)
{
    char response[64];

    if (strncmp(cmd, "GET", 3) == 0)
    {
        float cs, kp, ki, kd;
        Controller_GetSpeed(&cs);
        kp = temp_pid.Kp;
        ki = temp_pid.Ki;
        kd = temp_pid.Kd;
        snprintf(response, sizeof(response),
                 "SPD:%.1f|KP:%.3f|KI:%.3f|KD:%.3f\n",
                 cs, kp, ki, kd);
        uart_write_bytes(UART_PORT, response, strlen(response));
        return;
    }
    if (strncmp(cmd, "AT", 2) == 0)
    {
        autotune_mode = true;
        snprintf(response, sizeof(response), "OK:AUTOTUNE_START\n");
        uart_write_bytes(UART_PORT, response, strlen(response));
        return; // Thoát hàm luôn, không chạy xuống đoạn check dấu ':' phía dưới
    }

    if (strncmp(cmd, "SSID:", 5) == 0)
    {
        strncpy(wifi_ssid, &cmd[5], sizeof(wifi_ssid) - 1);
        wifi_ssid[sizeof(wifi_ssid) - 1] = '\0';
        wifi_ssid_ready = true;

        snprintf(response, sizeof(response), "OK:SSID=%s\n", wifi_ssid);
        uart_write_bytes(UART_PORT, response, strlen(response));
        return;
    }

    if (strncmp(cmd, "PASS:", 5) == 0)
    {
        strncpy(wifi_pass, &cmd[5], sizeof(wifi_pass) - 1);
        wifi_pass[sizeof(wifi_pass) - 1] = '\0';
        wifi_pass_ready = true;

        uart_write_bytes(UART_PORT, "OK:PASS\n", 8);
        return;
    }

    if (strncmp(cmd, "WIFI", 4) == 0)
    {
        if (strlen(wifi_ssid) == 0)
        {
            uart_write_bytes(UART_PORT, "ERR:NO_SSID\n", 12);
            return;
        }
        nvs_save_wifi_config();
        uart_write_bytes(UART_PORT, "OK:WIFI_CONNECT\n", 16);
        wifi_connect(wifi_ssid, wifi_pass);
        return;
    }


    if(strncmp(cmd, "IP:", 3) == 0){
        strncpy(dashboard_ip, &cmd[3], sizeof(dashboard_ip) -1);
        dashboard_ip[sizeof(dashboard_ip) - 1] = '\0';
        dashboard_client_init(dashboard_ip, dashboard_port);
        snprintf(response, sizeof(response),
             "OK:IP=%s\n", dashboard_ip);
        uart_write_bytes(UART_PORT, response, strlen(response));
        return;
    }


    if (strlen(cmd) < 3 || cmd[1] != ':')
    {
        uart_write_bytes(UART_PORT, "ERR:FORMAT\n", 11);
        return;
    }

    float value = atof(&cmd[2]);
    char type = cmd[0];

    switch (type)
    {
    case 'S':
        if (value < 0 || value > 333.0f)
        {
            uart_write_bytes(UART_PORT, "ERR:RANGE\n", 10);
            return;
        }
        setpoint = value;
        temp_speed = value;
        snprintf(response, sizeof(response), "OK:SPD=%.1f\n", setpoint);
        break;

    case 'P':
        if (value < 0)
            return;
        pid.Kp = value;
        temp_pid.Kp = value;
        snprintf(response, sizeof(response), "OK:KP=%.3f\n", pid.Kp);
        break;

    case 'I':
        if (value < 0)
            return;
        pid.Ki = value;
        temp_pid.Ki = value;
        snprintf(response, sizeof(response), "OK:KI=%.3f\n", pid.Ki);
        break;

    case 'D':
        if (value < 0)
            return;
        pid.Kd = value;
        temp_pid.Kd = value;
        snprintf(response, sizeof(response), "OK:KD=%.3f\n", pid.Kd);
        break;

    default:
        uart_write_bytes(UART_PORT, "ERR:CMD\n", 8);
        return;
    }

    uart_write_bytes(UART_PORT, response, strlen(response));
}

void uart_task(void *pvParameters)
{
    uart_init();
    uart_write_bytes(UART_PORT, "UART_READY\n", 11);

    uint8_t byte;
    while (1)
    {
        // Khi không ở uart_mode thì vẫn drain buffer để tránh tràn
        if (!uart_mode)
        {
            uart_flush_input(UART_PORT);
            idx = 0;
            memset(rx_buf, 0, UART_BUF_SIZE);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int len = uart_read_bytes(UART_PORT, &byte, 1, pdMS_TO_TICKS(20));
        if (len <= 0)
            continue;
        if (byte == '\n' || byte == '\r')
        {
            printf("Received command: %s\n", rx_buf);
            if (idx > 0)
            {
                rx_buf[idx] = '\0';
                uart_process_command(rx_buf);
                idx = 0;
                memset(rx_buf, 0, UART_BUF_SIZE);
            }
        }
        else if (idx < UART_BUF_SIZE - 1)
        {
            rx_buf[idx++] = (char)byte;
        }
        else
        {
            // Buffer tràn, reset
            idx = 0;
            memset(rx_buf, 0, UART_BUF_SIZE);
            uart_write_bytes(UART_PORT, "ERR:OVERFLOW\n", 13);
        }
    }
}

bool control_timer_callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    xTaskNotifyFromISR(Controller_TaskHandle, 0, eNoAction, NULL);
    return true;
}

static void control_timer_init(void)
{
    gptimer_handle_t gptimer = NULL;
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1 * 1000 * 1000,
    };
    ESP_ERROR_CHECK_WITHOUT_ABORT(gptimer_new_timer(&timer_config, &gptimer));
    gptimer_alarm_config_t alarm_config = {
        .reload_count = 0,
        .alarm_count = CONTROL_TIMER_ALARM_VALUE,
        .flags.auto_reload_on_alarm = true,
    };

    ESP_ERROR_CHECK_WITHOUT_ABORT(gptimer_set_alarm_action(gptimer, &alarm_config));

    gptimer_event_callbacks_t cbs = {.on_alarm = control_timer_callback};
    ESP_ERROR_CHECK_WITHOUT_ABORT(gptimer_register_event_callbacks(gptimer, &cbs, NULL));
    ESP_ERROR_CHECK_WITHOUT_ABORT(gptimer_enable(gptimer));
    ESP_ERROR_CHECK_WITHOUT_ABORT(gptimer_start(gptimer));
}

void Controller_Task(void *pvParameters)
{
    float dt = 0;
    static int64_t last_time = 0;
    static int64_t current_time = 0;
    Controller_Init();
    control_timer_init();
    Controller_GetPIDParams(&temp_pid);
    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        current_time = esp_timer_get_time();
        dt = (current_time - last_time) / 1000000.0;
        last_time = current_time;
        if (autotune_mode)
        {
            if (Controller_AutoTune(700, dt) == 1)
            {
                autotune_mode = false;
                xSemaphoreTake(param_mutex, portMAX_DELAY);
                Controller_GetPIDParams(&temp_pid);
                xSemaphoreGive(param_mutex);
            }
        }
        else
        {
            Controller_Update(setpoint, dt);
        }
    }
}

void limit_temp_values(void)
{
    xSemaphoreTake(param_mutex, portMAX_DELAY);
    if (temp_speed > 200.0f)
        temp_speed = 200.0f;
    if (temp_speed < -200.0f)
        temp_speed = -200.0f;
    if (temp_pid.Kp < 0.0f)
        temp_pid.Kp = 0.0f;
    if (temp_pid.Ki < 0.0f)
        temp_pid.Ki = 0.0f;
    if (temp_pid.Kd < 0.0f)
        temp_pid.Kd = 0.0f;
    xSemaphoreGive(param_mutex);
}

void button_task(void *arg)
{
    button_startup();
    button_init(&btn1, BTN1);
    button_init(&btn2, BTN2);
    button_init(&btn3, BTN3);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BTN1, isr_handler, NULL);
    gpio_isr_handler_add(BTN2, isr_handler, NULL);
    gpio_isr_handler_add(BTN3, isr_handler, NULL);

    while (1)
    {
        xSemaphoreTake(btn_semaphore, pdMS_TO_TICKS(50));

        uint32_t now = xTaskGetTickCount();

        BtnEvent e1 = process_button(&btn1, gpio_get_level(BTN1), now);
        BtnEvent e2 = process_button(&btn2, gpio_get_level(BTN2), now);
        BtnEvent e3 = process_button(&btn3, gpio_get_level(BTN3), now);

        bool is_btn1_pressed = (gpio_get_level(BTN1) == 0);
        bool is_btn2_pressed = (gpio_get_level(BTN2) == 0);

        if (is_btn1_pressed && is_btn2_pressed)
        {
            if (btn1.state == HOLD && btn2.state == HOLD)
            {
                if (!combo_trigger)
                {
                    printf("COMBO HOLD: Chuyển UI\n");
                    combo_trigger = true;
                    ui_mode = (ui_mode == 0) ? 1 : 0; // Đổi giao diện

                    btn1_trigger = true;
                    btn2_trigger = true;
                }
            }
        }
        else
        {
            combo_trigger = false;
        }

        if (e1 == BTN_HOLD && !btn1_trigger && !is_btn2_pressed)
        {
            btn1_trigger = true;
            uart_mode = !uart_mode;
            if (uart_mode) {
                printf("BTN1: HOLD -> UART ON\n");}
            else {
                printf("BTN1: HOLD -> UART OFF\n");}
        }

        if (e1 == BTN_NONE || gpio_get_level(BTN1) == 1)
            btn1_trigger = false;
        if (!uart_mode)
        {
            if (e1 == BTN_SINGLE)
            {
                if (mode == SPEED)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_speed += STEP_SPEED;
                    xSemaphoreGive(param_mutex);
                }
                else if (mode == KP)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_pid.Kp += STEP_KP;
                    xSemaphoreGive(param_mutex);
                }
                else if (mode == KI)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_pid.Ki += STEP_KI;
                    xSemaphoreGive(param_mutex);
                }
                else if (mode == KD)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_pid.Kd += STEP_KD;
                    xSemaphoreGive(param_mutex);
                }
                limit_temp_values();
            }

            if (e2 == BTN_SINGLE)
            {
                if (mode == SPEED)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_speed -= STEP_SPEED;
                    xSemaphoreGive(param_mutex);
                }
                else if (mode == KP)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_pid.Kp -= STEP_KP;
                    xSemaphoreGive(param_mutex);
                }
                else if (mode == KI)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_pid.Ki -= STEP_KI;
                    xSemaphoreGive(param_mutex);
                }
                else if (mode == KD)
                {
                    xSemaphoreTake(param_mutex, portMAX_DELAY);
                    temp_pid.Kd -= STEP_KD;
                    xSemaphoreGive(param_mutex);
                }
                limit_temp_values();
            }

            if (e3 == BTN_SINGLE)
            {
                mode = (mode + 1) % MODE_COUNT;
            }

            if (e2 == BTN_HOLD && !btn2_trigger && !is_btn1_pressed)
            {
                printf("BTN2: HOLD -> Autotune Mode\n");
                btn2_trigger = true;
                autotune_mode = !autotune_mode;
            }

            if (e3 == BTN_HOLD && !btn3_trigger)
            {
                printf("BTN3: HOLD -> Set PID\n");
                btn3_trigger = true;
                setpoint = temp_speed;
                Controller_SetPIDParams(&temp_pid);
            }
        }

        if (e2 == BTN_NONE || gpio_get_level(BTN2) == 1)
            btn2_trigger = false;

        if (e3 == BTN_NONE || gpio_get_level(BTN3) == 1)
            btn3_trigger = false;
    }
}

void TFT_task(void *pvParameters)
{
    TFT_SPI_init();
    TFT_gpio_init();
    TFT_Init();
    TFT_InvertColors(false);
    gpio_reset_pin(GPIO_NUM_19);
    gpio_set_direction(GPIO_NUM_19, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_19, 1);

    float local_current_speed, local_setpoint, local_kP, local_kI, local_kD;

    int current_ui_mode = ui_mode;
    if (current_ui_mode == 1)
    {
        Graph_Init();
    }
    else
    {
        TFT_FillScreen(TFT_BLACK);
    }

    vTaskDelay(pdMS_TO_TICKS(500));

    while (1)
    {
        // Khi nhấn giữ Combo để lật giao diện
        if (current_ui_mode != ui_mode)
        {
            current_ui_mode = ui_mode;
            if (current_ui_mode == 1)
            {
                Graph_Init(); // Làm sạch và vẽ khung Đồ thị
            }
            else
            {
                TFT_ResetUI(); // Báo cho hệ thống vẽ lại khung Đồng hồ
            }
        }

        Controller_GetSpeed(&local_current_speed);
        xSemaphoreTake(param_mutex, portMAX_DELAY);
        local_kP = temp_pid.Kp;
        local_kI = temp_pid.Ki;
        local_kD = temp_pid.Kd;
        local_setpoint = temp_speed;
        xSemaphoreGive(param_mutex);

        // Hiển thị đồ họa theo biến UI Mode
        if (current_ui_mode == 0)
        {
            update_display(local_current_speed, local_setpoint, local_kP, local_kI, local_kD);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        else
        {
            Graph_Update(local_current_speed, local_setpoint);
            vTaskDelay(pdMS_TO_TICKS(50)); // Vẽ đồ thị cần quét nhanh hơn
        }
    }
}

void dashboard_task(void *pvParameters)
{
    dashboard_client_init(dashboard_ip, dashboard_port);
    float current_speed = 0.0f;
    float kp = 1.250f;
    float ki = 0.500f;
    float kd = 0.015f;

    uint32_t loop_counter = 0;

    while (1)
    {
        if (wifi_manager_is_connected())
        {
            Controller_GetSpeed(&current_speed);
            xSemaphoreTake(param_mutex, portMAX_DELAY);
            kp = temp_pid.Kp;
            ki = temp_pid.Ki;
            kd = temp_pid.Kd;
            xSemaphoreGive(param_mutex);
            bool tx_success = dashboard_client_send_data(current_speed, kp, ki, kd);

            if (tx_success)
            {
                // ESP_LOGI(TAG, "[TX OK] Đã gửi -> Speed: %.2f RPM | P: %.3f | I: %.3f | D: %.3f",
                //          current_speed, kp, ki, kd);
            }
            else
            {
                ESP_LOGW(TAG, "[TX FAIL] Lỗi kết nối Socket đến server. Sẽ tự động thử lại...");
            }
            loop_counter++;
        }
        else
        {
            ESP_LOGE(TAG, "Mất kết nối WiFi! Tạm dừng gửi dữ liệu...");
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void CreateTasks(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    uart_init();
    uart_mode = true; // Bật uart_mode tạm để nhận SSID/PASS

    if (nvs_load_wifi_config())
    {
        // Có config cũ → báo và hỏi có muốn đổi không
        char msg[80];
        snprintf(msg, sizeof(msg), "NVS: Found SSID=%s\n", wifi_ssid);
        uart_write_bytes(UART_PORT, msg, strlen(msg));
        wifi_ssid_ready = true;
        wifi_pass_ready = true;
    }
    else
    {
        uart_write_bytes(UART_PORT, "NVS: No config found. Please enter SSID and PASS.\n", 50);
    }

    uint32_t start_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    bool wifi_triggered = false;

    while (!wifi_triggered)
    {
        uint8_t byte;
        int len = uart_read_bytes(UART_PORT, &byte, 1, pdMS_TO_TICKS(20));
        if (len > 0)
        {
            if (byte == '\n' || byte == '\r')
            {
                if (idx > 0)
                {
                    rx_buf[idx] = '\0';
                    if (strncmp(rx_buf, "SSID:", 5) == 0)
                    {
                        strncpy(wifi_ssid, &rx_buf[5], sizeof(wifi_ssid) - 1);
                        wifi_ssid[sizeof(wifi_ssid) - 1] = '\0';
                        wifi_ssid_ready = true;
                        char resp[48];
                        snprintf(resp, sizeof(resp), "OK:SSID=%s\n", wifi_ssid);
                        uart_write_bytes(UART_PORT, resp, strlen(resp));
                    }
                    else if (strncmp(rx_buf, "PASS:", 5) == 0)
                    {
                        strncpy(wifi_pass, &rx_buf[5], sizeof(wifi_pass) - 1);
                        wifi_pass[sizeof(wifi_pass) - 1] = '\0';
                        wifi_pass_ready = true;
                        uart_write_bytes(UART_PORT, "OK:PASS\n", 8);
                    }
                    else if (strncmp(rx_buf, "WIFI", 4) == 0)
                    {
                        if (!wifi_ssid_ready)
                            uart_write_bytes(UART_PORT, "ERR:NO_SSID\n", 12);
                        else
                        {
                            nvs_save_wifi_config();
                            uart_write_bytes(UART_PORT, "OK:WIFI_CONNECT\n", 16);
                            wifi_triggered = true;
                        }
                    }
                    idx = 0;
                    memset(rx_buf, 0, UART_BUF_SIZE);
                }
            }
            else if (idx < UART_BUF_SIZE - 1)
            {
                rx_buf[idx++] = (char)byte;
            }
        }
        if (wifi_ssid_ready && wifi_pass_ready)
        {
            uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
            if ((now_ms - start_ms) >= WIFI_CONFIG_TIMEOUT_MS)
            {
                uart_write_bytes(UART_PORT, "Timeout: connecting with saved config...\n", 41);
                wifi_triggered = true;
            }
        }
    }

    // 5. Kết nối WiFi với config đã xác nhận
    uart_mode = false; // Tắt uart_mode setup, task uart sẽ quản lý lại
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "Đang khởi tạo kết nối mạng...");
    wifi_connect(wifi_ssid, wifi_pass);

    btn_semaphore = xSemaphoreCreateBinary();
    param_mutex = xSemaphoreCreateMutex();
    xTaskCreate(button_task, "button_task", 4096, NULL, 10, NULL);
    xTaskCreate(uart_task, "uart_task", 4096, NULL, 1, NULL);
    xTaskCreatePinnedToCore(Controller_Task, "ControllerTask", 4096, NULL, 1, &Controller_TaskHandle, 0);
    xTaskCreatePinnedToCore(TFT_task, "TFTTask", 4096, NULL, 1, &TFT_TaskHandle, 1);
    xTaskCreatePinnedToCore(dashboard_task, "dashboard_task", 4096, NULL, 1, NULL, 1);
}