#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief Khởi tạo và kết nối WiFi ở chế độ Station (STA)
     * @note Hàm này sẽ BLOCK (chờ) cho đến khi kết nối thành công hoặc thất bại hoàn toàn.
     * * @param ssid Tên mạng WiFi (SSID)
     * @param password Mật khẩu WiFi
     */
    void wifi_manager_init_sta(const char *ssid, const char *password);

    /**
     * @brief Kiểm tra xem ESP32 hiện tại có đang kết nối mạng và có IP hay không
     * * @return true nếu đã có mạng, false nếu bị mất kết nối
     */
    void wifi_manager_deinit(void);
    bool wifi_manager_is_connected(void);
#ifdef __cplusplus
}
#endif

#endif // WIFI_MANAGER_H