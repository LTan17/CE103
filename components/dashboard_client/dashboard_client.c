#include "dashboard_client.h"
#include "esp_log.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include <string.h>

static const char *TAG = "DASHBOARD_CLIENT";

static char host_ip[32];
static uint16_t host_port;
static int sock = -1;

void dashboard_client_init(const char *server_ip, uint16_t port)
{
    strncpy(host_ip, server_ip, sizeof(host_ip) - 1);
    host_ip[sizeof(host_ip) - 1] = '\0';
    host_port = port;
    if(sock != -1){
        close(sock);
        sock = -1;
    }
    ESP_LOGI(TAG, "Initialized. Target: %s:%d", host_ip, host_port);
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

    // ==========================================================
    // KHÓA CHỐNG LAG: Ép bên gộp gói đẩy data đi ngay lập tức khi gọi send
    // ==========================================================
    int flag = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, (char *)&flag, sizeof(int));

    // Thiết lập timeout cho hàm send (Tránh treo luồng nếu mạng đứt ngầm)
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 50 * 1000; // 50ms timeout
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

    ESP_LOGI(TAG, "Successfully connected");
    return true;
}

static bool _send_payload(const char *payload)
{
    if (!_connect_to_server())
        return false;

    int err = send(sock, payload, strlen(payload), 0);
    if (err < 0)
    {
        ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
        close(sock); // Đóng socket để lần sau gọi sẽ connect lại
        sock = -1;
        return false;
    }
    return true;
}

bool dashboard_client_send_data(float speed, float p, float i, float d)
{
    char payload[64];
    // Format bắt buộc phải khớp với Regex của Python: S[speed]P[p]I[i]D[d] + '\n'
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
    // 1. Kiểm tra nếu socket hiện tại đang kết nối thì phải đóng lại
    if (sock != -1)
    {
        ESP_LOGI(TAG, "Đang ngắt kết nối với Server cũ...");
        close(sock);
        sock = -1; // Reset về -1 để hàm gửi kích hoạt kết nối lại
    }

    // 2. Cập nhật thông tin IP và Port mới
    strncpy(host_ip, server_ip, sizeof(host_ip) - 1);
    host_ip[sizeof(host_ip) - 1] = '\0'; // Đảm bảo chuỗi luôn có ký tự kết thúc
    host_port = port;

    ESP_LOGI(TAG, "Đã đổi cấu hình mục tiêu sang Server IP: %s, Port: %d", host_ip, host_port);
}