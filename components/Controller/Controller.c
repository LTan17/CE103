#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "Controller.h"
#include "Encoder.h"
#include "Motor.h"
#include "nvs_flash.h"

#define MOTOR_MAX_RPM 333

static const char *TAG = "Controller";

pid_t pid = {.Kp = 0.0f, .Ki = 0.0f, .Kd = 0.0f, .prev_error = 0, .I = 0, .I_output_limit = 700.0};

float display_current_speed, display_target_speed = 0.0;

#define RELAY_STEP 50
#define HYSTERESIS 1.0f
#define MAX_SAMPLES 300

#define NVS_NAMESPACE "pid_storage"
#define NVS_KEY_KP "pid_kp"
#define NVS_KEY_KI "pid_ki"
#define NVS_KEY_KD "pid_kd"

/**
 * @brief Lưu các hệ số PID hiện tại vào NVS
 * @return esp_err_t ESP_OK nếu thành công, ngược lại trả về mã lỗi
 */
esp_err_t Controller_SavePIDToNVS(void)
{
    nvs_handle_t my_handle;
    esp_err_t err;

    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &my_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Lỗi nvs_open khi lưu: %s", esp_err_to_name(err));
        return err;
    }

    union
    {
        float f;
        uint32_t u;
    } kp_cast, ki_cast, kd_cast;

    kp_cast.f = pid.Kp;
    ki_cast.f = pid.Ki;
    kd_cast.f = pid.Kd;

    err = nvs_set_u32(my_handle, NVS_KEY_KP, kp_cast.u);
    if (err == ESP_OK)
        err = nvs_set_u32(my_handle, NVS_KEY_KI, ki_cast.u);
    if (err == ESP_OK)
        err = nvs_set_u32(my_handle, NVS_KEY_KD, kd_cast.u);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Lỗi ghi hệ số PID vào NVS: %s", esp_err_to_name(err));
        nvs_close(my_handle);
        return err;
    }

    err = nvs_commit(my_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Lỗi nvs_commit: %s", esp_err_to_name(err));
    }
    else
    {
        ESP_LOGI(TAG, "Đã lưu PID thành công vào NVS: Kp=%.4f, Ki=%.4f, Kd=%.4f", pid.Kp, pid.Ki, pid.Kd);
    }

    nvs_close(my_handle);
    return err;
}

/**
 * @brief Trích xuất các hệ số PID từ NVS và cập nhật vào biến toàn cục 'pid'
 * @return esp_err_t ESP_OK nếu đọc thành công, ngược lại trả về mã lỗi (ví dụ chưa từng lưu)
 */
esp_err_t Controller_LoadPIDFromNVS(void)
{
    nvs_handle_t my_handle;
    esp_err_t err;

    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &my_handle);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Không thể mở NVS (Có thể chưa từng lưu PID): %s", esp_err_to_name(err));
        return err;
    }

    union
    {
        float f;
        uint32_t u;
    } kp_cast, ki_cast, kd_cast;

    err = nvs_get_u32(my_handle, NVS_KEY_KP, &kp_cast.u);
    if (err == ESP_OK)
        err = nvs_get_u32(my_handle, NVS_KEY_KI, &ki_cast.u);
    if (err == ESP_OK)
        err = nvs_get_u32(my_handle, NVS_KEY_KD, &kd_cast.u);

    if (err != ESP_OK)
    {
        if (err == ESP_ERR_NVS_NOT_FOUND)
        {
            ESP_LOGW(TAG, "Không tìm thấy dữ liệu PID trong NVS (Sẽ dùng giá trị mặc định)");
        }
        else
        {
            ESP_LOGE(TAG, "Lỗi đọc dữ liệu từ NVS: %s", esp_err_to_name(err));
        }
        nvs_close(my_handle);
        return err;
    }

    pid.Kp = kp_cast.f;
    pid.Ki = ki_cast.f;
    pid.Kd = kd_cast.f;

    ESP_LOGI(TAG, "Đã trích xuất PID thành công từ NVS: Kp=%.4f, Ki=%.4f, Kd=%.4f", pid.Kp, pid.Ki, pid.Kd);

    nvs_close(my_handle);
    return ESP_OK;
}

static int32_t pid_calculate(pid_t *pid, float setpoint, float measured_value, float dt)
{
    static float alpha = 0.5;
    static float D_out_filter = 0;
    float error = setpoint - measured_value;
    float P_output = pid->Kp * error;

    pid->I += error * dt;
    float I_limit = pid->I_output_limit / pid->Ki;
    pid->I = pid->I > I_limit ? I_limit : (pid->I < -I_limit ? -I_limit : pid->I);

    float I_output = pid->Ki * pid->I;

    float derivative = pid->Kd * (error - pid->prev_error) / dt;
    D_out_filter = alpha * derivative + (1 - alpha) * D_out_filter;

    float output = P_output + I_output + D_out_filter;
    pid->prev_error = error;
    return (int32_t)output;
}

esp_err_t Controller_Init(void)
{
    ESP_ERROR_CHECK_WITHOUT_ABORT(Encoder_Init());
    motor_pwm_init();
    motor_gpio_init();
    Controller_LoadPIDFromNVS();
    return ESP_OK;
}

static float Controller_Cal_RPM(float dt)
{
    static int pre_encoder_count = 0;
    int encoder_count, diff_encoder_count;
    Encoder_Read(&encoder_count);
    // printf("encoder count: %d\n", encoder_count);
    diff_encoder_count = (encoder_count - pre_encoder_count);
    if (diff_encoder_count > ENCODER_COUNT / 2)
    {
        diff_encoder_count -= ENCODER_COUNT;
    }
    else if (diff_encoder_count < -ENCODER_COUNT / 2)
    {
        diff_encoder_count += ENCODER_COUNT;
    }
    pre_encoder_count = encoder_count;
    float current_speed = ((float)diff_encoder_count / (ENCODER_PPR) / dt) * 60.0;
    return current_speed;
}

static int16_t Controller_PID(float target_speed, float dt)
{
    float current_speed = Controller_Cal_RPM(dt);
    display_current_speed = current_speed;
    display_target_speed = target_speed;

    int16_t control_signal = pid_calculate(&pid, (float)target_speed, current_speed, dt);
    // printf(">speed:%.2f\n", current_speed);

    // printf("Target speed: %.2f, Current speed: %.2f, Control signal: %d ", target_speed, current_speed, control_signal);
    return control_signal;
}

void Controller_Update(float target_speed, float dt)
{
    int16_t base_duty = target_speed / MOTOR_MAX_RPM * MOTOR_MAX_DUTY;
    int16_t duty = Controller_PID(target_speed, dt);
    // printf("target_speed: %.2f, base_duty: %d, pid output: %d -- ", target_speed, base_duty, duty);
    duty = base_duty + duty;
    duty = duty > MOTOR_MAX_DUTY ? MOTOR_MAX_DUTY : duty;
    duty = duty < -MOTOR_MAX_DUTY ? -MOTOR_MAX_DUTY : duty;
    // duty = duty < 0 ? 0 : duty;
    // duty = duty * abs(target_speed) / target_speed;
    if (target_speed > 0 && duty < 0)
        duty = 0;
    if (target_speed < 0 && duty > 0)
        duty = 0;
    // printf("setpoint: %.2f, duty: %d\n", target_speed, duty);
    motor_set_duty(target_speed == 0 ? 0 : duty);
}

// int16_t Controller_AutoTune(int tune_pwm, float dt)
// {
//     static int tune_state = 0;
//     static int sample_count = 0;
//     static bool relay_state = true;
//     static float data[MAX_SAMPLES];
//     static float time_period = 0, peak = 0, bottom = 0;
//     static int start_up = 0;
//     static float target_speed = 0.0f;
//     float current = Controller_Cal_RPM(dt);

//     if (start_up++ < 100)
//     {
//         target_speed = current;
//         motor_set_duty(tune_pwm);
//         printf("target: %.2f\n", target_speed);
//         return 0;
//     }
//     if (tune_state == 0)
//     {
//         if (sample_count < MAX_SAMPLES)
//             data[sample_count++] = current;
//         else
//             tune_state = 1;

//         if (relay_state && current > (target_speed + HYSTERESIS))
//             relay_state = false;
//         else if (!relay_state && current < (target_speed - HYSTERESIS))
//             relay_state = true;
//         if (relay_state == true)
//         {
//             motor_set_duty(tune_pwm + (int16_t)RELAY_STEP);
//             printf("tang\n");
//             return 0;
//         }
//         else
//         {
//             motor_set_duty(tune_pwm - (int16_t)RELAY_STEP);
//             printf("giam\n");
//             return 0;
//         }
//     }

//     if (tune_state == 1)
//     {
//         motor_set_duty(tune_pwm);

//         float peak_array[MAX_SAMPLES / 2];
//         float peak_index[MAX_SAMPLES / 2];
//         float bottom_array[MAX_SAMPLES / 2];
//         float bottom_index[MAX_SAMPLES / 2];

//         int p_index = 0;
//         int b_index = 0;

//         for (int i = 1; i < MAX_SAMPLES - 1; i++)
//         {
//             printf("%.2f, ", data[i]);
//             if (data[i] > (data[i - 1] + HYSTERESIS) && data[i] > (data[i + 1] + HYSTERESIS))
//             {
//                 peak_array[p_index] = data[i];
//                 peak_index[p_index] = i;
//                 p_index++;
//             }
//             if (data[i] < (data[i - 1] - HYSTERESIS) && data[i] < (data[i + 1] - HYSTERESIS))
//             {
//                 bottom_array[b_index] = data[i];
//                 bottom_index[b_index] = i;
//                 b_index++;
//             }
//         }

//         if (p_index >= 3 && b_index >= 3)
//         {
//             printf("\nnum index: %d \n", p_index);
//             for (int i = 1; i < p_index; i++)
//             {
//                 printf("%.5f, ", peak_index[i]);
//                 peak += peak_array[i];
//             }
//             peak /= (p_index - 1);
//             time_period = ((peak_index[p_index - 1] - peak_index[1]) / (p_index - 2)) * dt;
//             for (int i = 1; i < b_index; i++)
//             {
//                 bottom += bottom_array[i];
//             }
//             bottom /= (b_index - 1);
//             tune_state = 2;
//         }
//         else
//         {
//             ESP_LOGE(TAG, "Loi: Khong tim du dinh/day! P_idx: %d, B_idx: %d", p_index, b_index);
//             tune_state = -1;
//         }
//     }
//     if (tune_state == 2)
//     {
//         float A = (peak - bottom) / 2.0f;
//         float Ku = (4.0f * RELAY_STEP) / (3.14159f * A);
//         float Tu = time_period;
//         pid.Kp = 0.6 * Ku;
//         pid.Ki = 1.2 * Ku / Tu;
//         pid.Kd = 0.075 * Ku * Tu;
//         printf("peak: %.2f, bottom: %.2f, Ku: %.2f, Tu: %.2f\n", peak, bottom, Ku, Tu);
//         printf("Auto-tune complete! Kp: %.2f, Ki: %.2f, Kd: %.2f\n", pid.Kp, pid.Ki, pid.Kd);
//         tune_state = 3;
//     }
//     if (tune_state == 3)
//     {
//         ESP_LOGI(TAG, "Auto-tune complete! Kp: %.2f, Ki: %.2f, Kd: %.2f", pid.Kp, pid.Ki, pid.Kd);
//         return 1;
//     }
//     return -1;
// }

// int16_t Controller_AutoTune(int tune_pwm, float dt)
// {
//     static int tune_state = 0;
//     static int sample_count = 0;
//     static float data[MAX_SAMPLES];
//     static float base_speed = 0.0f;
//     static float max_speed = 0.0f;

//     float current = Controller_Cal_RPM(dt);

//     // TRẠNG THÁI 0: Ổn định và lấy tốc độ nền (Base Speed)
//     if (tune_state == 0)
//     {
//         motor_set_duty(tune_pwm);
//         if (sample_count < 100) // Lấy trung bình 100 mẫu cho chắc
//         {
//             base_speed += current;
//             sample_count++;
//             return 0;
//         }
//         else
//         {
//             base_speed /= 100.0f;
//             sample_count = 0;
//             tune_state = 1;
//             printf("Base speed: %.2f\n", base_speed);
//             return 0;
//         }
//     }

//     // TRẠNG THÁI 1: Bơm Step PWM và ghi nhận đặc tuyến (Step Response)
//     if (tune_state == 1)
//     {
//         // Kích xung Step (Đạp ga)
//         motor_set_duty(tune_pwm + (int16_t)RELAY_STEP);

//         if (sample_count < MAX_SAMPLES)
//         {
//             data[sample_count++] = current;
//             return 0;
//         }
//         else
//         {
//             tune_state = 2;           // Thu thập đủ data, sang bước tính toán
//             motor_set_duty(tune_pwm); // Trả PWM về mức an toàn
//         }
//     }

//     // TRẠNG THÁI 2: Tính toán FOPDT và IMC Tuning
//     if (tune_state == 2)
//     {
//         // 1. Tìm Max Speed (Lấy trung bình 20 mẫu cuối để lọc nhiễu)
//         max_speed = 0;
//         int avg_samples = 20;
//         for (int i = MAX_SAMPLES - avg_samples; i < MAX_SAMPLES; i++)
//         {
//             max_speed += data[i];
//         }
//         max_speed /= avg_samples;

//         float delta_V = max_speed - base_speed;
//         float K = delta_V / RELAY_STEP; // Độ lợi tĩnh

//         if (K <= 0.01f) // Báo lỗi nếu động cơ không nhúc nhích
//         {
//             ESP_LOGE("AUTOTUNE", "Loi: Motor khong tang toc. K = %.4f", K);
//             // RESET TRẠNG THÁI TRƯỚC KHI THOÁT ĐỂ LẦN SAU TUNE LẠI ĐƯỢC
//             tune_state = 0;
//             sample_count = 0;
//             base_speed = 0.0f;
//             return -1;
//         }

//         // 2. Tìm thời gian trễ (L) và hằng số thời gian (T)
//         float target_63 = base_speed + 0.632f * delta_V;

//         // Ngưỡng nhiễu (Tránh việc nhận diện sai thời điểm bắt đầu tăng tốc)
//         float noise_margin = base_speed + 0.05f * delta_V;
//         if (noise_margin < base_speed + HYSTERESIS)
//             noise_margin = base_speed + HYSTERESIS;

//         int index_L = -1;
//         int index_T = -1;

//         for (int i = 0; i < MAX_SAMPLES; i++)
//         {
//             if (index_L == -1 && data[i] > noise_margin)
//                 index_L = i; // Đã tìm thấy điểm bắt đầu vọt lên

//             if (index_T == -1 && data[i] >= target_63)
//             {
//                 index_T = i; // Đã tìm thấy điểm đạt 63.2%
//                 break;
//             }
//         }

//         if (index_L == -1 || index_T == -1 || index_T <= index_L)
//         {
//             ESP_LOGE("AUTOTUNE", "Loi: Tuyen tinh kem! Khong tim duoc L hoac T. idx_L:%d, idx_T:%d", index_L, index_T);
//             // RESET TRẠNG THÁI TRƯỚC KHI THOÁT ĐỂ LẦN SAU TUNE LẠI ĐƯỢC
//             tune_state = 0;
//             sample_count = 0;
//             base_speed = 0.0f;
//             return -1;
//         }

//         float L = index_L * dt;             // Thời gian trễ
//         float T = (index_T - index_L) * dt; // Hằng số thời gian

//         // 3. Công thức IMC (Lambda Tuning)
//         float lambda = T; // Đặt lambda = T cho đáp ứng cân bằng, mượt mà

//         pid.Kp = T / (K * (lambda + L));
//         pid.Ki = pid.Kp / T;
//         pid.Kd = 0.0f; // Bắt buộc bằng 0 cho motor speed

//         printf("FOPDT Model: K=%.4f, L=%.4f, T=%.4f\n", K, L, T);
//         printf("Auto-tune complete! Kp: %.4f, Ki: %.4f, Kd: %.4f\n", pid.Kp, pid.Ki, pid.Kd);

//         tune_state = 3;
//     }

//     // TRẠNG THÁI 3: Hoàn thành
//     if (tune_state == 3)
//     {
//         ESP_LOGI("AUTOTUNE", "Auto-tune Done! Kp: %.4f, Ki: %.4f, Kd: %.4f", pid.Kp, pid.Ki, pid.Kd);

//         tune_state = 0;
//         sample_count = 0;
//         base_speed = 0.0f;
//         max_speed = 0.0f;

//         Controller_SavePIDToNVS();
//         return 1;
//     }
//     return -1;
// }

// int16_t Controller_AutoTune(int tune_pwm, float dt)
// {
//     static int tune_state = 0;
//     static int sample_count = 0;
//     static bool relay_state = true;
//     static float data[MAX_SAMPLES];

//     // Đảm bảo khởi tạo các biến tính toán là biến cục bộ trong state, không dùng static tích lũy sai
//     float peak_val = 0.0f, bottom_val = 0.0f;
//     float time_period = 0.0f;

//     static int start_up = 0;
//     static float target_speed = 0.0f;
//     float current = Controller_Cal_RPM(dt);

//     // GIAI ĐOẠN KHỞI ĐỘNG: Ổn định tốc độ nền
//     if (start_up < 100)
//     {
//         start_up++;
//         target_speed += current;
//         motor_set_duty(tune_pwm);
//         if (start_up == 100)
//         {
//             target_speed /= 100.0f; // Lấy trung bình tốc độ nền thực tế
//             printf("Target Speed On State: %.2f\n", target_speed);
//         }
//         return 0;
//     }

//     // TRẠNG THÁI 0: Chạy Relay vòng kín và ghi mẫu
//     if (tune_state == 0)
//     {
//         if (sample_count < MAX_SAMPLES)
//         {
//             data[sample_count++] = current;
//         }
//         else
//         {
//             tune_state = 1;           // Mảng đầy, chuyển sang phân tích offline
//             motor_set_duty(tune_pwm); // Trả về mức an toàn ngay
//             return 0;
//         }

//         // Cơ chế rơ-le có trễ (Hysteresis) chuẩn
//         if (relay_state && current > (target_speed + HYSTERESIS))
//         {
//             relay_state = false;
//         }
//         else if (!relay_state && current < (target_speed - HYSTERESIS))
//         {
//             relay_state = true;
//         }

//         if (relay_state)
//         {
//             motor_set_duty(tune_pwm + (int16_t)RELAY_STEP);
//         }
//         else
//         {
//             motor_set_duty(tune_pwm - (int16_t)RELAY_STEP);
//         }
//         return 0;
//     }

//     // TRẠNG THÁI 1: Phân tích mảng dữ liệu Offline (Tìm Đỉnh/Đáy an toàn)
//     if (tune_state == 1)
//     {
//         int p_index = 0, b_index = 0;
//         float peak_sum = 0.0f, bottom_sum = 0.0f;
//         int first_peak_idx = -1, last_peak_idx = -1;

//         // Dùng thuật toán trạng thái xu hướng để tìm đỉnh đáy thay vì so sánh biên độ cứng với HYSTERESIS
//         // 1: đang hướng lên, -1: đang hướng xuống
//         int trend = (data[1] > data[0]) ? 1 : -1;

//         for (int i = 1; i < MAX_SAMPLES - 1; i++)
//         {
//             if (trend == 1 && data[i] > data[i - 1] && data[i] >= data[i + 1])
//             {
//                 // Tìm thấy điểm cực đại cục bộ (Đỉnh)
//                 trend = -1; // Đổi hướng xu hướng

//                 if (p_index > 0)
//                 { // Bỏ qua đỉnh đầu tiên (thường bị nhiễu quá độ)
//                     peak_sum += data[i];
//                     if (first_peak_idx == -1)
//                         first_peak_idx = i;
//                     last_peak_idx = i;
//                 }
//                 p_index++;
//             }
//             else if (trend == -1 && data[i] < data[i - 1] && data[i] <= data[i + 1])
//             {
//                 // Tìm thấy điểm cực tiểu cục bộ (Đáy)
//                 trend = 1; // Đổi hướng xu hướng

//                 if (b_index > 0)
//                 { // Bỏ qua đáy đầu tiên
//                     bottom_sum += data[i];
//                 }
//                 b_index++;
//             }
//         }

//         // Cần ít nhất 3 đỉnh thực tế (tương đương p_index >= 4 vì bỏ đỉnh đầu)
//         if (p_index >= 4 && b_index >= 4)
//         {
//             peak_val = peak_sum / (float)(p_index - 1);
//             bottom_val = bottom_sum / (float)(b_index - 1);

//             // Tính chu kỳ dựa trên khoảng cách giữa đỉnh ổn định đầu tiên và đỉnh cuối cùng
//             time_period = ((float)(last_peak_idx - first_peak_idx) * dt) / (float)(p_index - 2);

//             tune_state = 2;
//         }
//         else
//         {
//             ESP_LOGE("AUTOTUNE", "Loi: Bo loc nhieu khong bat du dinh/day hop le! P:%d B:%d", p_index, b_index);
//             // Reset chuẩn bị cho lần tune sau
//             tune_state = 0;
//             sample_count = 0;
//             start_up = 0;
//             return -1;
//         }
//     }

//     // TRẠNG THÁI 2: Tính toán thông số PID (Ziegler-Nichols chuẩn cho Relay)
//     if (tune_state == 2)
//     {
//         float A = (peak_val - bottom_val) / 2.0f;
//         if (A <= 0.1f)
//             A = 0.1f; // Chống chia cho 0

//         float Ku = (4.0f * (float)RELAY_STEP) / (3.1415926f * A);
//         float Tu = time_period;

//         // Luật chỉnh định Ziegler-Nichols cho đồ thị tự dao động vòng kín (Classic PID)
//         pid.Kp = 0.1f * Ku;
//         pid.Ki = 0.12f * Ku / Tu;
//         pid.Kd = 0.04f * Ku * Tu;

//         printf("--- AUTOTUNE SUCCESS ---\n");
//         printf("Peak Avg: %.2f | Bottom Avg: %.2f\n", peak_val, bottom_val);
//         printf("Ku: %.4f | Tu: %.4f s\n", Ku, Tu);
//         printf("Params -> Kp: %.2f | Ki: %.2f | Kd: %.2f\n", pid.Kp, pid.Ki, pid.Kd);

//         tune_state = 3;
//     }

//     if (tune_state == 3)
//     {
//         Controller_SavePIDToNVS();
//         tune_state = 0;
//         sample_count = 0;
//         start_up = 0;
//         return 1;
//     }

//     return -1;
// }

// int16_t Controller_AutoTune(int tune_pwm, float dt)
// {
//     static int tune_state = 0;
//     static int sample_count = 0;
//     static float data[MAX_SAMPLES];
//     static float base_speed = 0.0f;
//     static float max_speed = 0.0f;
//     static float filtered_current = 0.0f; // Lưu trữ giá trị RPM sau khi lọc nhiễu LPF

//     // 0. ĐỌC DỮ LIỆU & LỌC NHIỄU THÔNG THẤP (Low-Pass Filter)
//     float raw_current = Controller_Cal_RPM(dt);

//     if (tune_state == 0 && sample_count == 0)
//     {
//         filtered_current = raw_current; // Khởi tạo giá trị ban đầu cho bộ lọc
//     }
//     else
//     {
//         // Bộ lọc số thông thấp IIR bậc 1, làm mịn tín hiệu RPM đầu vào
//         filtered_current = 0.7f * filtered_current + 0.3f * raw_current;
//     }

//     // =========================================================================
//     // TRẠNG THÁI 0: Ổn định và lấy tốc độ nền (Base Speed)
//     // =========================================================================
//     if (tune_state == 0)
//     {
//         motor_set_duty(tune_pwm);
//         if (sample_count < 100) // Lấy trung bình 100 mẫu để có Base Speed chuẩn nhất
//         {
//             base_speed += filtered_current;
//             sample_count++;
//             return 0;
//         }
//         else
//         {
//             base_speed /= 100.0f;
//             sample_count = 0;
//             tune_state = 1;
//             printf("[AUTOTUNE] Base speed ổn định: %.2f RPM\n", base_speed);
//             return 0;
//         }
//     }

//     // =========================================================================
//     // TRẠNG THÁI 1: Bơm xung Step PWM và ghi nhận đặc tuyến (Step Response)
//     // =========================================================================
//     if (tune_state == 1)
//     {
//         // Kích xung Step (Đạp ga đột ngột tại mảng dữ liệu vị trí i = 0)
//         motor_set_duty(tune_pwm + (int16_t)RELAY_STEP);

//         if (sample_count < MAX_SAMPLES)
//         {
//             data[sample_count++] = filtered_current; // Ghi lại đáp ứng đã được lọc
//             return 0;
//         }
//         else
//         {
//             tune_state = 2;           // Thu thập đủ data, sang bước tính toán
//             motor_set_duty(tune_pwm); // Trả PWM về mức nền an toàn
//         }
//     }

//     // =========================================================================
//     // TRẠNG THÁI 2: Tính toán FOPDT Model và thiết lập tham số PID
//     // =========================================================================
//     if (tune_state == 2)
//     {
//         // 1. Tìm Max Speed (Lấy trung bình 20 mẫu cuối để lọc sạch các dao động nhỏ)
//         max_speed = 0.0f;
//         int avg_samples = 20;
//         for (int i = MAX_SAMPLES - avg_samples; i < MAX_SAMPLES; i++)
//         {
//             max_speed += data[i];
//         }
//         max_speed /= (float)avg_samples;

//         float delta_V = max_speed - base_speed;
//         float K = delta_V / (float)RELAY_STEP; // Độ lợi tĩnh hệ thống

//         if (K <= 0.01f) // Báo lỗi nếu động cơ không nhúc nhích hoặc kẹt cơ khí
//         {
//             ESP_LOGE("AUTOTUNE", "Loi: Motor khong tang toc. K = %.4f", K);
//             goto autotune_error_handling;
//         }

//         // 2. Định vị mục tiêu đạt 63.2% giá trị xác lập
//         float target_63 = base_speed + 0.632f * delta_V;

//         // Thiết lập biên noise_margin an toàn để tìm điểm bắt đầu tăng tốc thực sự
//         float noise_margin = base_speed + 0.05f * delta_V;
//         if (noise_margin < base_speed + (float)HYSTERESIS)
//         {
//             noise_margin = base_speed + (float)HYSTERESIS;
//         }

//         int index_L = -1;
//         int index_T = -1;

//         for (int i = 0; i < MAX_SAMPLES; i++)
//         {
//             // Tìm điểm bắt đầu vọt lên vượt ngưỡng nhiễu nền
//             if (index_L == -1 && data[i] > noise_margin)
//             {
//                 index_L = i;
//             }

//             // Tìm điểm đạt mốc 63.2%
//             if (index_L != -1 && index_T == -1 && data[i] >= target_63)
//             {
//                 // KIỂM TRA CHỐNG NHIỄU ĐỈNH: Đảm bảo phần tử kế tiếp cũng duy trì xu hướng đạt đỉnh
//                 if (i < MAX_SAMPLES - 2 && data[i + 1] >= (target_63 - 1.0f))
//                 {
//                     index_T = i;
//                     break; // Tìm đủ 2 thông số cốt lõi, thoát vòng lặp
//                 }
//             }
//         }

//         // Kiểm tra tính hợp lệ toán học của đồ thị thu được
//         if (index_L == -1 || index_T == -1 || index_T <= index_L)
//         {
//             ESP_LOGE("AUTOTUNE", "Loi: Dac tuyen kem, nhiễu nặng! Khong tim duoc L hoac T. idx_L:%d, idx_T:%d", index_L, index_T);
//             goto autotune_error_handling;
//         }

//         // Quy đổi chỉ số mảng ra thời gian thực
//         float L = (float)index_L * dt;             // Thời gian trễ (Dead Time)
//         float T = (float)(index_T - index_L) * dt; // Hằng số thời gian (Time Constant)

//         // BẢO VỆ TOÁN HỌC: Nếu cơ cấu phản ứng cực nhạy khiến L = 0, ép L bằng 1 chu kỳ dt tránh chia cho 0
//         if (L < dt)
//         {
//             L = dt;
//         }

//         // 3. ÁP DỤNG CÔNG THỨC TINH CHỈNH PID (Sử dụng IMC Lambda cải tiến)
//         // Đặt lambda = T để tối ưu hóa việc khử vọt lố (Overshoot) khi thay đổi bước tốc độ lớn
//         float lambda = T;

//         pid.Kp = T / (K * (lambda + L));
//         pid.Ki = pid.Kp / T;
//         pid.Kd = 0.0f; // Bắt buộc giữ bằng 0 cho motor speed để tránh dội xung nhiễu vi phân lên PWM

//         printf("FOPDT Model nhận dạng: K=%.4f, L=%.4f, T=%.4f\n", K, L, T);
//         printf("Auto-tune complete! Kp: %.4f, Ki: %.4f, Kd: %.4f\n", pid.Kp, pid.Ki, pid.Kd);

//         tune_state = 3;
//     }

//     // =========================================================================
//     // TRẠNG THÁI 3: Hoàn thành và lưu trữ cấu hình
//     // =========================================================================
//     if (tune_state == 3)
//     {
//         ESP_LOGI("AUTOTUNE", "Auto-tune Thành công! Kp: %.4f, Ki: %.4f, Kd: %.4f", pid.Kp, pid.Ki, pid.Kd);

//         // Khởi tạo lại toàn bộ trạng thái biến static cho các lần chạy Auto-tune sau
//         tune_state = 0;
//         sample_count = 0;
//         base_speed = 0.0f;
//         max_speed = 0.0f;
//         filtered_current = 0.0f;

//         Controller_SavePIDToNVS(); // Gọi hàm lưu trữ bộ nhớ Flash của bạn
//         return 1;                  // Báo hiệu hoàn tất thành công
//     }

//     return -1;

// // Khối xử lý dọn dẹp biến khi gặp lỗi đặc tuyến để tránh treo máy trạng thái
// autotune_error_handling:
//     tune_state = 0;
//     sample_count = 0;
//     base_speed = 0.0f;
//     max_speed = 0.0f;
//     filtered_current = 0.0f;
//     return -1;
// }

int16_t Controller_AutoTune(int tune_pwm, float dt)
{
    static int tune_state = 0;
    static int sample_count = 0;
    static float data[MAX_SAMPLES];
    static float base_speed = 0.0f;
    static float max_speed = 0.0f;
    static float filtered_current = 0.0f; // Lưu trữ giá trị RPM sau khi lọc nhiễu LPF

    // 0. ĐỌC DỮ LIỆU & LỌC NHIỄU THÔNG THẤP (Low-Pass Filter)
    float raw_current = Controller_Cal_RPM(dt);

    if (tune_state == 0 && sample_count == 0)
    {
        filtered_current = raw_current; // Khởi tạo giá trị ban đầu cho bộ lọc
    }
    else
    {
        // Bộ lọc số thông thấp IIR bậc 1, làm mịn tín hiệu RPM đầu vào
        filtered_current = 0.7f * filtered_current + 0.3f * raw_current;
    }

    // =========================================================================
    // TRẠNG THÁI 0: Ổn định và lấy tốc độ nền (Base Speed)
    // =========================================================================
    if (tune_state == 0)
    {
        motor_set_duty(tune_pwm);
        if (sample_count < 100) // Lấy trung bình 100 mẫu để có Base Speed chuẩn nhất
        {
            base_speed += filtered_current;
            sample_count++;
            return 0;
        }
        else
        {
            base_speed /= 100.0f;
            sample_count = 0;
            tune_state = 1;
            printf("[AUTOTUNE] Base speed ổn định: %.2f RPM\n", base_speed);
            return 0;
        }
    }

    // =========================================================================
    // TRẠNG THÁI 1: Bơm xung Step PWM và ghi nhận đặc tuyến (Step Response)
    // =========================================================================
    if (tune_state == 1)
    {
        // Kích xung Step (Đạp ga đột ngột tại mảng dữ liệu vị trí i = 0)
        motor_set_duty(tune_pwm + (int16_t)RELAY_STEP);

        if (sample_count < MAX_SAMPLES)
        {
            data[sample_count++] = filtered_current; // Ghi lại đáp ứng đã được lọc
            return 0;
        }
        else
        {
            tune_state = 2;           // Thu thập đủ data, sang bước tính toán
            motor_set_duty(tune_pwm); // Trả PWM về mức nền an toàn
        }
    }

    // =========================================================================
    // TRẠNG THÁI 2: Tính toán FOPDT Model và thiết lập tham số PID
    // =========================================================================
    if (tune_state == 2)
    {
        // 1. Tìm Max Speed (Lấy trung bình 20 mẫu cuối để lọc sạch các dao động nhỏ)
        max_speed = 0.0f;
        int avg_samples = 20;
        for (int i = MAX_SAMPLES - avg_samples; i < MAX_SAMPLES; i++)
        {
            max_speed += data[i];
        }
        max_speed /= (float)avg_samples;

        float delta_V = max_speed - base_speed;
        float K = delta_V / (float)RELAY_STEP;

        if (K <= 0.01f) // Báo lỗi nếu động cơ không nhúc nhích hoặc kẹt cơ khí
        {
            ESP_LOGE("AUTOTUNE", "Loi: Motor khong tang toc. K = %.4f", K);
            goto autotune_error_handling;
        }

        // 2. Định vị mục tiêu đạt 63.2% giá trị xác lập
        float target_63 = base_speed + 0.632f * delta_V;

        // Thiết lập biên noise_margin an toàn để tìm điểm bắt đầu tăng tốc thực sự
        float noise_margin = base_speed + 0.05f * delta_V;
        if (noise_margin < base_speed + (float)HYSTERESIS)
        {
            noise_margin = base_speed + (float)HYSTERESIS;
        }

        int index_L = -1;
        int index_T = -1;

        for (int i = 0; i < MAX_SAMPLES; i++)
        {
            // Tìm điểm bắt đầu vọt lên vượt ngưỡng nhiễu nền
            if (index_L == -1 && data[i] > noise_margin)
            {
                index_L = i;
            }

            // Tìm điểm đạt mốc 63.2%
            if (index_L != -1 && index_T == -1 && data[i] >= target_63)
            {
                // KIỂM TRA CHỐNG NHIỄU ĐỈNH: Đảm bảo phần tử kế tiếp cũng duy trì xu hướng đạt đỉnh
                if (i < MAX_SAMPLES - 2 && data[i + 1] >= (target_63 - 1.0f))
                {
                    index_T = i;
                    break; // Tìm đủ 2 thông số cốt lõi, thoát vòng lặp
                }
            }
        }

        // Kiểm tra tính hợp lệ toán học của đồ thị thu được
        if (index_L == -1 || index_T == -1 || index_T <= index_L)
        {
            ESP_LOGE("AUTOTUNE", "Loi: Dac tuyen kem, nhiễu nặng! Khong tim duoc L hoac T. idx_L:%d, idx_T:%d", index_L, index_T);
            goto autotune_error_handling;
        }

        // Quy đổi chỉ số mảng ra thời gian thực
        float L = (float)index_L * dt;             // Thời gian trễ (Dead Time)
        float T = (float)(index_T - index_L) * dt; // Hằng số thời gian (Time Constant)

        // BẢO VỆ TOÁN HỌC: Nếu cơ cấu phản ứng cực nhạy khiến L = 0, ép L bằng 1 chu kỳ dt tránh chia cho 0
        if (L < dt)
        {
            L = dt;
        }

        // =====================================================================
        // 3. ÁP DỤNG CÔNG THỨC TINH CHỈNH FULL PID (Cải tiến từ gốc IMC Lambda)
        // =====================================================================
        float lambda = T; // Giữ nguyên tiêu chí đáp ứng mượt mà của bạn

        pid.Kp = (T + 0.5f * L) / (K * (lambda + 0.5f * L));
        pid.Ki = pid.Kp / (T + 0.5f * L);
        pid.Kd = pid.Kp * ((T * L) / (2.0f * T + L));

        printf("FOPDT Model nhận dạng: K=%.4f, L=%.4f, T=%.4f\n", K, L, T);
        printf("Auto-tune complete! Kp: %.4f, Ki: %.4f, Kd: %.4f\n", pid.Kp, pid.Ki, pid.Kd);

        tune_state = 3;
    }

    // =========================================================================
    // TRẠNG THÁI 3: Hoàn thành và lưu trữ cấu hình
    // =========================================================================
    if (tune_state == 3)
    {
        ESP_LOGI("AUTOTUNE", "Auto-tune Thành công! Kp: %.4f, Ki: %.4f, Kd: %.4f", pid.Kp, pid.Ki, pid.Kd);

        // Khởi tạo lại toàn bộ trạng thái biến static cho các lần chạy Auto-tune sau
        tune_state = 0;
        sample_count = 0;
        base_speed = 0.0f;
        max_speed = 0.0f;
        filtered_current = 0.0f;

        Controller_SavePIDToNVS(); // Gọi hàm lưu trữ bộ nhớ Flash của bạn
        return 1;                  // Báo hiệu hoàn tất thành công
    }

    return -1;

// Khối xử lý dọn dẹp biến khi gặp lỗi đặc tuyến để tránh treo máy trạng thái
autotune_error_handling:
    tune_state = 0;
    sample_count = 0;
    base_speed = 0.0f;
    max_speed = 0.0f;
    filtered_current = 0.0f;
    return -1;
}
void Controller_GetSpeed(float *current_speed)
{
    *current_speed = display_current_speed;
}

void Controller_SetPIDParams(pid_t *pid_params)
{
    pid.Kp = pid_params->Kp;
    pid.Ki = pid_params->Ki;
    pid.Kd = pid_params->Kd;
    printf("PID parameters updated: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", pid.Kp, pid.Ki, pid.Kd);
}

void Controller_GetPIDParams(pid_t *pid_params)
{
    pid_params->Kp = pid.Kp;
    pid_params->Ki = pid.Ki;
    pid_params->Kd = pid.Kd;
}