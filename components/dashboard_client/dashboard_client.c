#include "dashboard_client.h"
#include "esp_log.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <string.h>
#include <fcntl.h>

static const char *TAG = "DASHBOARD_CLIENT";

#define DASHBOARD_NVS_NAMESPACE "dash_cfg"
#define DASHBOARD_NVS_KEY_IP "srv_ip"

static char host_ip[32] = "0.0.0.0";
static uint16_t host_port;
static int sock = -1;

static void _nvs_save_server_ip(const char *ip)
{
    nvs_handle_t h;
    if (nvs_open(DASHBOARD_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS: Failed to open namespace for writing server IP");
        return;
    }
    nvs_set_str(h, DASHBOARD_NVS_KEY_IP, ip);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "NVS: Saved new server IP: %s", ip);
}

static void _nvs_load_server_ip(void)
{
    nvs_handle_t h;
    if (nvs_open(DASHBOARD_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
    {
        ESP_LOGW(TAG, "NVS: No existing server IP configuration found, using default IP");
        return;
    }

    size_t ip_len = sizeof(host_ip);
    if (nvs_get_str(h, DASHBOARD_NVS_KEY_IP, host_ip, &ip_len) == ESP_OK)
    {
        ESP_LOGI(TAG, "NVS: Found server IP: %s", host_ip);
    }
    nvs_close(h);
}

// =========================================================================
// CÁC PUBLIC API ĐƯỢC GỌI TỪ BÊN NGOÀI
// =========================================================================

void dashboard_client_init(const char *server_ip, uint16_t port)
{
    host_port = port;

    _nvs_load_server_ip();

    if (server_ip != NULL && strlen(server_ip) > 0 && strcmp(host_ip, server_ip) != 0)
    {
        strncpy(host_ip, server_ip, sizeof(host_ip) - 1);
        host_ip[sizeof(host_ip) - 1] = '\0';
    }

    if (sock != -1)
    {
        close(sock);
        sock = -1;
    }
    ESP_LOGI(TAG, "Successfully initialized. Target server: %s:%d", host_ip, host_port);
}

static bool _connect_to_server()
{
    if (sock != -1)
        return true;

    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = inet_addr(host_ip);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(host_port);

    sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (sock < 0)
    {
        ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
        return false;
    }

    ESP_LOGI(TAG, "Connecting to %s:%d...", host_ip, host_port);
    int err = connect(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err != 0)
    {
        ESP_LOGE(TAG, "Socket unable to connect: errno %d", errno);
        close(sock);
        sock = -1;
        return false;
    }

    int flag = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, (char *)&flag, sizeof(int));

    int flags = fcntl(sock, F_GETFL, 0);
    if (flags != -1)
    {
        fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    }

    ESP_LOGI(TAG, "Successfully connected");
    return true;
}
static bool _send_payload(const char *payload)
{
    if (!_connect_to_server())
        return false;

    int len = strlen(payload);

    int written = send(sock, payload, len, 0);

    if (written < 0)
    {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
        {
            return false;
        }

        ESP_LOGE(TAG, "Error occurred while sending data: errno %d", errno);
        close(sock);
        sock = -1;
        return false;
    }

    return true;
}
bool dashboard_client_send_data(float speed, float p, float i, float d)
{
    char payload[64];
    snprintf(payload, sizeof(payload), "S%.2fP%.3fI%.3fD%.3f\n", speed, p, i, d);
    return _send_payload(payload);
}

bool dashboard_client_send_error(bool is_overflow)
{
    if (is_overflow)
    {
        return _send_payload("OF\n");
    }
    else
    {
        return _send_payload("ERR\n");
    }
}

void dashboard_client_set_server(const char *server_ip, uint16_t port)
{
    if (sock != -1)
    {
        ESP_LOGI(TAG, "Disconnecting from old server");
        close(sock);
        sock = -1;
    }

    strncpy(host_ip, server_ip, sizeof(host_ip) - 1);
    host_ip[sizeof(host_ip) - 1] = '\0';
    host_port = port;

    _nvs_save_server_ip(host_ip);

    ESP_LOGI(TAG, "New IP: %s, Port: %d", host_ip, host_port);
}

bool dashboard_client_load_saved_ip(char *out_ip, size_t max_len)
{
    nvs_handle_t h;
    if (nvs_open(DASHBOARD_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
    {
        return false; // Chưa có cấu hình lưu trong NVS
    }

    bool success = (nvs_get_str(h, DASHBOARD_NVS_KEY_IP, out_ip, &max_len) == ESP_OK);
    nvs_close(h);
    return success;
}