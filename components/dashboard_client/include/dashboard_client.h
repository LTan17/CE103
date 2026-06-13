#ifndef DASHBOARD_CLIENT_H
#define DASHBOARD_CLIENT_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/**
 * @brief Khởi tạo client kết nối đến Dashboard
 *
 * @param server_ip Địa chỉ IP của máy tính chạy Python Dashboard (VD: "192.168.1.100")
 * @param port Cổng kết nối (Mặc định: 9999)
 */
void dashboard_client_init(const char *server_ip, uint16_t port);

/**
 * @brief Gửi dữ liệu tốc độ và PID lên Dashboard
 *
 * @param speed Tốc độ hiện tại (RPM)
 * @param p Hệ số P
 * @param i Hệ số I
 * @param d Hệ số D
 * @return true nếu gửi thành công, false nếu lỗi (mất kết nối, v.v.)
 */
bool dashboard_client_send_data(float speed, float p, float i, float d);

/**
 * @brief Gửi thông báo lỗi lên Dashboard
 *
 * @param is_overflow Bằng true sẽ gửi lỗi "OF", false sẽ gửi lỗi "ERR"
 * @return true nếu gửi thành công, false nếu lỗi
 */
bool dashboard_client_send_error(bool is_overflow);

/**
 * @brief Thay đổi cấu hình IP và Port của Dashboard Server khi đang chạy
 * @note Hàm này sẽ ngắt kết nối hiện tại (nếu có) để chuẩn bị kết nối sang IP mới.
 * * @param server_ip Địa chỉ IP mới của máy tính (VD: "192.168.1.150")
 * @param port Cổng kết nối mới
 */
void dashboard_client_set_server(const char *server_ip, uint16_t port);

/**
 * @brief Tải địa chỉ IP đã lưu từ NVS
 *
 * @param out_ip Con trỏ đến buffer để lưu IP tải về
 * @param max_len Độ dài tối đa của buffer
 * @return true nếu tải thành công, false nếu lỗi
 */
bool dashboard_client_load_saved_ip(char *out_ip, size_t max_len);

#endif // DASHBOARD_CLIENT_H