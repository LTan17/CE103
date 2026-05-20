#include "Graph.h"
#include <stdio.h>
#include <string.h>

static int curr_y[GRAPH_WIDTH];
static int targ_y[GRAPH_WIDTH];
static int data_count = 0;

// Hàm chuyển đổi Tốc độ (RPM) sang Tọa độ điểm ảnh Y
static int speed_to_y(float speed) {
    if (speed < 0) speed = 0;
    if (speed > GRAPH_MAX_VAL) speed = GRAPH_MAX_VAL;
    return GRAPH_Y_ORIGIN - (int)((speed / GRAPH_MAX_VAL) * GRAPH_HEIGHT);
}

// Khởi tạo khung đồ thị
void Graph_Init(void) {
    TFT_FillScreen(TFT_BLACK);

    // Vẽ 2 trục X và Y
    TFT_DrawLine(GRAPH_X_ORIGIN, GRAPH_Y_ORIGIN, GRAPH_X_ORIGIN + GRAPH_WIDTH, GRAPH_Y_ORIGIN, TFT_WHITE);
    TFT_DrawLine(GRAPH_X_ORIGIN, GRAPH_Y_ORIGIN, GRAPH_X_ORIGIN, GRAPH_Y_ORIGIN - GRAPH_HEIGHT, TFT_WHITE);

    // Vẽ nhãn mốc số trục Y (Gồm 8 mốc từ 0 đến 200)
    for (int i = 0; i <= 8; i++) {
        int y = GRAPH_Y_ORIGIN - (i * GRAPH_HEIGHT / 8);
        int val = (int)(i * GRAPH_MAX_VAL / 8);
        char buf[10];
        snprintf(buf, sizeof(buf), "%d", val);
        TFT_WriteString_Solid(2, y - 5, buf, Font_7x10, TFT_WHITE, TFT_BLACK);
    }

    // Vẽ lưới nền ban đầu
    for (int i = 1; i <= 8; i++) {
        int y_grid = GRAPH_Y_ORIGIN - (i * GRAPH_HEIGHT / 8);
        for (int gx = GRAPH_X_ORIGIN + 1; gx < GRAPH_X_ORIGIN + GRAPH_WIDTH; gx++) {
            if (gx % 10 == 0) TFT_DrawPixel(gx, y_grid, TFT_DGRAY);
        }
    }

    // Ghi chú (Legend) trên cùng
    TFT_WriteString_Solid(GRAPH_X_ORIGIN + 30, 5, "Target Speed", Font_7x10, TFT_ORANGE, TFT_BLACK);
    TFT_WriteString_Solid(GRAPH_X_ORIGIN + 150, 5, "Current Speed", Font_7x10, TFT_GREEN, TFT_BLACK);

    // Reset bộ nhớ mảng
    for (int i = 0; i < GRAPH_WIDTH; i++) {
        curr_y[i] = -1;
        targ_y[i] = -1;
    }
    data_count = 0;
}

// Cập nhật biểu đồ cuộn liên tục siêu tốc (Column-buffered streaming)
void Graph_Update(float current_speed, float target_speed) {
    int new_curr_y = speed_to_y(current_speed);
    int new_targ_y = speed_to_y(target_speed);

    if (data_count < GRAPH_WIDTH) {
        //GIAI ĐOẠN 1: Màn hình chưa đầy, vẽ nối tiếp dần sang phải
        curr_y[data_count] = new_curr_y;
        targ_y[data_count] = new_targ_y;

        if (data_count > 0) {
            int abs_x = GRAPH_X_ORIGIN + data_count;
            TFT_DrawLine(abs_x - 1, targ_y[data_count - 1], abs_x, targ_y[data_count], TFT_ORANGE);
            TFT_DrawLine(abs_x - 1, curr_y[data_count - 1], abs_x, curr_y[data_count], TFT_GREEN);
        }
        data_count++;
    } else {
        //GIAI ĐOẠN 2: Màn hình đã đầy, dịch chuyển dữ liệu mảng sang trái
        for (int i = 0; i < GRAPH_WIDTH - 1; i++) {
            curr_y[i] = curr_y[i+1];
            targ_y[i] = targ_y[i+1];
        }
        curr_y[GRAPH_WIDTH - 1] = new_curr_y;
        targ_y[GRAPH_WIDTH - 1] = new_targ_y;

        // Tiến hành render siêu tốc song song theo Cột dọc (Column streaming)
        uint16_t col_buf[GRAPH_HEIGHT];
        int y_top = GRAPH_Y_ORIGIN - GRAPH_HEIGHT; // Tọa độ Y đỉnh đồ thị (Thường là 30)

        for (int i = 1; i < GRAPH_WIDTH; i++) {
            int abs_x = GRAPH_X_ORIGIN + i;

            // 1. Tạo sẵn nền đen hoàn chỉnh cho toàn bộ cột dọc
            for (int h = 0; h < GRAPH_HEIGHT; h++) {
                col_buf[h] = TFT_BLACK;
            }

            // 2. Tái tạo chấm lưới đứt nét dựa trên tọa độ cột hiện tại
            if (abs_x % 10 == 0) {
                for (int j = 1; j <= 8; j++) {
                    int grid_y = GRAPH_Y_ORIGIN - (j * GRAPH_HEIGHT / 8);
                    int buf_idx = grid_y - y_top;
                    if (buf_idx >= 0 && buf_idx < GRAPH_HEIGHT) {
                        col_buf[buf_idx] = TFT_DGRAY;
                    }
                }
            }

            // 3. Khắc vạch Target Speed (nối giữa điểm dữ liệu i-1 và i) vào bộ đệm cột
            int y0_t = targ_y[i-1];
            int y1_t = targ_y[i];
            int y_min_t = (y0_t < y1_t) ? y0_t : y1_t;
            int y_max_t = (y0_t > y1_t) ? y0_t : y1_t;
            for (int y = y_min_t; y <= y_max_t; y++) {
                int idx = y - y_top;
                if (idx >= 0 && idx < GRAPH_HEIGHT) col_buf[idx] = TFT_ORANGE;
            }

            // 4. Khắc vạch Current Speed (nối giữa điểm dữ liệu i-1 và i) vào bộ đệm cột
            int y0_c = curr_y[i-1];
            int y1_c = curr_y[i];
            int y_min_c = (y0_c < y1_c) ? y0_c : y1_c;
            int y_max_c = (y0_c > y1_c) ? y0_c : y1_c;
            for (int y = y_min_c; y <= y_max_c; y++) {
                int idx = y - y_top;
                if (idx >= 0 && idx < GRAPH_HEIGHT) col_buf[idx] = TFT_GREEN;
            }

            // 5. Đẩy nguyên một cột 190 pixel xuống màn hình qua hàm tối ưu bằng 1 phát bắn SPI
            TFT_WriteColumn(abs_x, y_top, col_buf, GRAPH_HEIGHT);
        }
        
        // Vẽ bảo vệ đè lại đường trục Y màu trắng để không bị lem màu đen
        TFT_DrawLine(GRAPH_X_ORIGIN, GRAPH_Y_ORIGIN, GRAPH_X_ORIGIN, GRAPH_Y_ORIGIN - GRAPH_HEIGHT, TFT_WHITE);
    }
}