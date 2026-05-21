#ifndef GRAPH_H
#define GRAPH_H

#include "TFT.h"
#include <stdint.h>

// --- Cấu hình kích thước biểu đồ ---
#define GRAPH_X_ORIGIN 35     // Tọa độ X gốc tọa độ (Dịch vào để nhường chỗ cho chữ)
#define GRAPH_Y_ORIGIN 220    // Tọa độ Y gốc tọa độ (Nằm sát dưới)
#define GRAPH_WIDTH    275    // Chiều rộng của trục X
#define GRAPH_HEIGHT   190    // Chiều cao của trục Y
#define GRAPH_MAX_VAL  200.0f // Tốc độ tối đa trên trục Y

// --- Hàm giao tiếp ---
void Graph_Init(void);
void Graph_Update(float current_speed, float target_speed);

#endif /* GRAPH_H */