#include "wifi_manager.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <string.h>

static const char *TAG = "WIFI_MANAGER";

#define NVS_NAMESPACE "wifi_cfg"
#define NVS_KEY_SSID "ssid"
#define NVS_KEY_PASS "pass"

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1
#define MAXIMUM_RETRY 2

static EventGroupHandle_t s_wifi_event_group = NULL;
static int s_retry_num = 0;

static esp_netif_t *s_sta_netif = NULL;
static esp_event_handler_instance_t s_instance_any_id = NULL;
static esp_event_handler_instance_t s_instance_got_ip = NULL;

static bool s_lwip_initialized = false;

static bool nvs_load_wifi_config(char *ssid, size_t ssid_max, char *pass, size_t pass_max)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return false;

    bool ok = (nvs_get_str(h, NVS_KEY_SSID, ssid, &ssid_max) == ESP_OK) &&
              (nvs_get_str(h, NVS_KEY_PASS, pass, &pass_max) == ESP_OK) &&
              (strlen(ssid) > 0);
    nvs_close(h);
    return ok;
}

static void nvs_save_wifi_config(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS: Failed to open namespace for writing WiFi configuration");
        return;
    }
    nvs_set_str(h, NVS_KEY_SSID, ssid);
    nvs_set_str(h, NVS_KEY_PASS, pass);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "NVS: Saved new WiFi configuration");
}

static void event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        if (s_wifi_event_group)
        {
            xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        }

        if (s_retry_num < MAXIMUM_RETRY)
        {
            s_retry_num++;
            ESP_LOGW(TAG, "Connection lost. Retrying %d/%d...", s_retry_num, MAXIMUM_RETRY);
            esp_wifi_connect();
        }
        else
        {
            if (s_wifi_event_group)
            {
                xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
            }
            ESP_LOGE(TAG, "Failed to connect after %d retry attempts.", MAXIMUM_RETRY);
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        if (s_wifi_event_group)
        {
            xEventGroupClearBits(s_wifi_event_group, WIFI_FAIL_BIT);
            xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        }
    }
}

bool wifi_manager_load_saved_credentials(char *out_ssid, size_t ssid_max, char *out_pass, size_t pass_max)
{
    return nvs_load_wifi_config(out_ssid, ssid_max, out_pass, pass_max);
}

void wifi_manager_save_credentials(const char *ssid, const char *pass)
{
    nvs_save_wifi_config(ssid, pass);
}

void wifi_manager_init_sta(const char *ssid, const char *password)
{
    esp_wifi_set_max_tx_power(60);
    if (!s_lwip_initialized)
    {
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());
        s_lwip_initialized = true;
    }

    if (s_wifi_event_group == NULL)
    {
        s_wifi_event_group = xEventGroupCreate();
    }

    s_retry_num = 0;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);

    s_sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &event_handler,
                                                        NULL,
                                                        &s_instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &event_handler,
                                                        NULL,
                                                        &s_instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strncpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid));
    strncpy((char *)wifi_config.sta.password, password, sizeof(wifi_config.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // ĐÃ SỬA: Hiển thị thông tin mạng chuẩn bị kết nối
    ESP_LOGI(TAG, "------------------------------------------------------");
    ESP_LOGI(TAG, "CONNECTING TO WIFI:");
    ESP_LOGI(TAG, " * SSID: %s", ssid);
    ESP_LOGI(TAG, " * PASS: %s", (strlen(password) > 0) ? password : "none");
    ESP_LOGI(TAG, "------------------------------------------------------");

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE,
                                           pdFALSE,
                                           portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT)
    {
        ESP_LOGI(TAG, "======================================================");
        ESP_LOGI(TAG, " SUCCESS!");
        ESP_LOGI(TAG, " WiFi Network: %s", ssid);
        ESP_LOGI(TAG, " Password:  %s", (strlen(password) > 0) ? password : "[Empty]");
        ESP_LOGI(TAG, "======================================================");
    }
    else if (bits & WIFI_FAIL_BIT)
    {
        ESP_LOGE(TAG, "======================================================");
        ESP_LOGE(TAG, " ERROR: FAILED TO CONNECT!");
        ESP_LOGE(TAG, " Unable to connect to AP with the following information:");
        ESP_LOGE(TAG, "  -> Incorrect SSID or out of range:  [%s]", ssid);
        ESP_LOGE(TAG, "  -> Incorrect password (check for leading/trailing spaces): [%s]", password);
        ESP_LOGE(TAG, "======================================================");
    }
}

bool wifi_manager_is_connected(void)
{
    if (s_wifi_event_group == NULL)
        return false;
    EventBits_t bits = xEventGroupGetBits(s_wifi_event_group);
    return (bits & WIFI_CONNECTED_BIT) != 0;
}

void wifi_manager_deinit(void)
{
    if (s_instance_any_id)
    {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, s_instance_any_id);
        s_instance_any_id = NULL;
    }
    if (s_instance_got_ip)
    {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, s_instance_got_ip);
        s_instance_got_ip = NULL;
    }

    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();

    if (s_sta_netif)
    {
        esp_netif_destroy_default_wifi(s_sta_netif);
        s_sta_netif = NULL;
    }

    if (s_wifi_event_group)
    {
        vEventGroupDelete(s_wifi_event_group);
        s_wifi_event_group = NULL;
    }

    s_retry_num = 0;
    ESP_LOGI(TAG, "WiFi manager deinitialized.");
}