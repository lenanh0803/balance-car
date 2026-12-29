/*
 * =============================================================================
 * ESP32 Real-Time Balancing Firmware for ME6615 - Topic 5 (TWSBR)
 * Supports hot-switching between:
 *   Mode 0: Cascade PID (with back-calculation anti-windup)
 *   Mode 1: Discrete-time LQR (from R4 Bond Graph model)
 *   Mode 2: Embedded PPO RL Policy (rl_policy.h) + 3-Level Safety Shield
 *
 * Hardware Pinout matches hardware/electronics/electrical_design.md (Mini ~605k VND):
 *   I2C (MPU6050):   SDA=21, SCL=22 (400 kHz)
 *   TB6612FNG Left:  PWMA=25, AIN1=26, AIN2=27
 *   TB6612FNG Right: PWMB=14, BIN1=18, BIN2=13   (GPIO 18 avoids strapping pin 12)
 *   TB6612FNG STBY:  GPIO 33 (Hardware E-Stop)
 *   Encoders (4x):   Left(A=34, B=35), Right(A=32, B=19)  [GA25-370 12V 280RPM]
 *   Battery ADC:     GPIO 36 (33kOhm / 10kOhm divider, k_div = 4.30)
 *   UI:              Button=4, LED=2, Buzzer=23  (GPIO 23 avoids strapping pin 15)
 * =============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>

#include "kalman_filter.h"
#include "safety_shield.h"
#include "rl_policy.h"

// ---------------------- Wi-Fi Telemetry Config ----------------------
static const char* WIFI_SSID = "ME6615_TWSBR";
static const char* WIFI_PASS = "12345678";
static const char* PC_IP     = "192.168.1.100";   // Update to your PC IP
static const uint16_t UDP_PORT = 5005;
static const bool ENABLE_WIFI = false;            // Set true once Wi-Fi credentials are configured

// ---------------------- Hardware Pinout -----------------------------
#define PIN_SDA       21
#define PIN_SCL       22

#define PIN_PWMA      25
#define PIN_AIN1      26
#define PIN_AIN2      27

#define PIN_PWMB      14
#define PIN_BIN1      18          // Safe non-strapping GPIO (replaces GPIO 12)
#define PIN_BIN2      13

#define PIN_STBY      33

#define PIN_ENC_L_A   34
#define PIN_ENC_L_B   35
#define PIN_ENC_R_A   32
#define PIN_ENC_R_B   19

#define PIN_VBAT_ADC  36          // 33kOhm / 10kOhm battery voltage divider (ADC1_CH0)
#define VBAT_DIV_GAIN 4.30f       // (33k + 10k) / 10k
#define PIN_BTN_MODE   4
#define PIN_LED        2
#define PIN_BUZZER    23          // Safe non-strapping GPIO (replaces GPIO 15)

// ---------------------- Physical & Control Constants (Mini GA25-370) -
#define CONTROL_DT_S        0.005f        // 200 Hz (5 ms)
#define WHEEL_RADIUS_M      0.0325f       // 65 mm rubber wheel
#define ENCODER_CPR         1496.0f       // 11 PPR * 4 * 34 (Note: use 937.0f if your GA25-370 is 1:21.3)
#define U_MAX_V             11.1f
#define PWM_DEADZONE_V      0.45f         // Static friction deadzone compensation
#define PITCH_MOUNT_OFFSET  0.000f        // Calibrate upright balance angle [rad]

// MPU6050 I2C Address
#define MPU6050_ADDR        0x68

// Discrete LQR Gain K (from mini config/robot_params.yaml, 200 Hz)
static const float LQR_K[4] = {-10.64402f, -24.36704f, -48.30346f, -7.11704f};

// Cascade PID Gains (matching simulation/controllers/pid_controller.py)
static const float PID_KP_TH = 52.0f, PID_KI_TH = 110.0f, PID_KD_TH = 4.8f;
static const float PID_KP_X  = 0.22f, PID_KI_X  = 0.04f,  PID_KD_X  = 0.20f;

// ---------------------- Shared State --------------------------------
volatile long enc_left_cnt  = 0;
volatile long enc_right_cnt = 0;

volatile int ctrl_mode = 2;               // 0=PID, 1=LQR, 2=RL_PPO+Shield
volatile float target_x_ref = 0.0f;
volatile float target_v_ref = 0.0f;
volatile float g_vbat_v     = 11.1f;
volatile float g_curr_a     = 0.0f;
volatile bool  g_reset_req  = false;

struct TelemetryFrame {
    unsigned long t_ms;
    int mode;
    float x, x_dot, theta_deg, theta_dot_dps;
    float u_raw, u_safe;
    int shield_lvl;
    float vbat, curr_a;
    uint32_t loop_us;
};

static TelemetryFrame g_telem;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static PitchKalman g_kf;
static SafetyShieldState g_shield;
static float g_gyro_zero = 0.0f;
static float g_prev_x = 0.0f, g_xdot_filt = 0.0f;
static float g_u_prev = 0.0f;
static float g_pid_int_th = 0.0f, g_pid_int_x = 0.0f, g_pid_d_filt = 0.0f;
static unsigned long g_last_imu_ms = 0;

WiFiUDP udp;

// ---------------------- 4x Quadrature Encoder ISRs (1496 CPR exact) -
static const int8_t QEM_TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
volatile uint8_t enc_l_prev = 0;
volatile uint8_t enc_r_prev = 0;

void IRAM_ATTR isr_enc_left() {
    uint8_t cur = ((uint8_t)digitalRead(PIN_ENC_L_A) << 1) | (uint8_t)digitalRead(PIN_ENC_L_B);
    enc_left_cnt += QEM_TABLE[(enc_l_prev << 2) | cur];
    enc_l_prev = cur;
}

void IRAM_ATTR isr_enc_right() {
    uint8_t cur = ((uint8_t)digitalRead(PIN_ENC_R_A) << 1) | (uint8_t)digitalRead(PIN_ENC_R_B);
    enc_right_cnt -= QEM_TABLE[(enc_r_prev << 2) | cur];   // Mirrored mounting on right side
    enc_r_prev = cur;
}

// ---------------------- Low-Level MPU6050 Driver --------------------
bool mpu6050_init() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B);  // PWR_MGMT_1
    Wire.write(0x00);  // Wake up
    if (Wire.endTransmission(true) != 0) return false;

    // DLPF = 42 Hz (CONFIG = 0x03) -> clean anti-aliasing for 200 Hz loop
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission(true);

    // Gyro full scale = +/-500 deg/s (FS_SEL = 1 -> 65.5 LSB/(deg/s))
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1B);
    Wire.write(0x08);
    Wire.endTransmission(true);

    // Accel full scale = +/-4g (AFS_SEL = 1 -> 8192 LSB/g)
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1C);
    Wire.write(0x08);
    Wire.endTransmission(true);
    return true;
}

bool mpu6050_read(float* theta_acc_rad, float* gyro_y_rads) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();
    (void)ay;
    Wire.read(); Wire.read();  // temperature
    int16_t gx = (Wire.read() << 8) | Wire.read();
    int16_t gy = (Wire.read() << 8) | Wire.read();
    int16_t gz = (Wire.read() << 8) | Wire.read();
    (void)gx; (void)gz;

    *theta_acc_rad = atan2f((float)ax, (float)az) - PITCH_MOUNT_OFFSET;
    *gyro_y_rads   = (((float)gy / 65.5f) * (M_PI / 180.0f)) - g_gyro_zero;
    return true;
}

// ---------------------- Arduino-ESP32 v2.x & v3.x PWM Compat --------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  static inline void motor_pwm_setup() {
      ledcAttach(PIN_PWMA, 20000, 10);
      ledcAttach(PIN_PWMB, 20000, 10);
  }
  static inline void motor_pwm_write(int pin, uint32_t duty) {
      ledcWrite(pin, duty);
  }
#else
  #define PWM_CH_A 0
  #define PWM_CH_B 1
  static inline void motor_pwm_setup() {
      ledcSetup(PWM_CH_A, 20000, 10); ledcAttachPin(PIN_PWMA, PWM_CH_A);
      ledcSetup(PWM_CH_B, 20000, 10); ledcAttachPin(PIN_PWMB, PWM_CH_B);
  }
  static inline void motor_pwm_write(int pin, uint32_t duty) {
      ledcWrite((pin == PIN_PWMA) ? PWM_CH_A : PWM_CH_B, duty);
  }
#endif

// ---------------------- Motor PWM Output (TB6612FNG) ----------------
void set_motor_voltage(float u_volts, float yaw_trim_v) {
    if (g_shield.estop_latched) {
        digitalWrite(PIN_STBY, LOW);
        motor_pwm_write(PIN_PWMA, 0);
        motor_pwm_write(PIN_PWMB, 0);
        return;
    }
    digitalWrite(PIN_STBY, HIGH);

    float u_l = u_volts - yaw_trim_v;
    float u_r = u_volts + yaw_trim_v;

    // Compensate static friction deadzone when command is non-trivial
    auto drive_ch = [](float u, int pin_pwm, int pin_in1, int pin_in2) {
        if (fabsf(u) < 0.05f) {
            digitalWrite(pin_in1, LOW);
            digitalWrite(pin_in2, LOW);
            motor_pwm_write(pin_pwm, 0);
            return;
        }
        float u_eff = fabsf(u) * ((U_MAX_V - PWM_DEADZONE_V) / U_MAX_V) + PWM_DEADZONE_V;
        int duty = (int)(shield_clip(u_eff / U_MAX_V, 0.0f, 1.0f) * 1023.0f);
        if (u > 0.0f) {
            digitalWrite(pin_in1, HIGH);
            digitalWrite(pin_in2, LOW);
        } else {
            digitalWrite(pin_in1, LOW);
            digitalWrite(pin_in2, HIGH);
        }
        motor_pwm_write(pin_pwm, duty);
    };

    drive_ch(u_l, PIN_PWMA, PIN_AIN1, PIN_AIN2);
    drive_ch(u_r, PIN_PWMB, PIN_BIN1, PIN_BIN2);
}

// ---------------------- Controllers ---------------------------------
float compute_cascade_pid(float x, float x_dot, float theta, float theta_dot, float x_ref, float v_ref) {
    float e_x = x_ref - x;
    float e_v = v_ref - x_dot;
    float th_ref_raw = PID_KP_X * e_x + PID_KI_X * g_pid_int_x + PID_KD_X * e_v;
    float th_ref = shield_clip(th_ref_raw, -0.21f, 0.21f);
    g_pid_int_x = shield_clip(g_pid_int_x + (e_x + 2.0f * (th_ref - th_ref_raw)) * CONTROL_DT_S, -2.0f, 2.0f);

    float e_th = theta - th_ref;
    g_pid_d_filt = 0.25f * theta_dot + 0.75f * g_pid_d_filt;
    float u_raw = PID_KP_TH * e_th + PID_KI_TH * g_pid_int_th + PID_KD_TH * g_pid_d_filt;
    float u_sat = shield_clip(u_raw, -U_MAX_V, U_MAX_V);
    g_pid_int_th = shield_clip(
        g_pid_int_th + (e_th + 8.0f * (u_sat - u_raw) / PID_KI_TH) * CONTROL_DT_S,
        -0.5f, 0.5f
    );
    return u_sat;
}

float compute_lqr(float x, float x_dot, float theta, float theta_dot, float x_ref, float v_ref) {
    float u = -(LQR_K[0] * (x - x_ref) + LQR_K[1] * (x_dot - v_ref)
              + LQR_K[2] * theta + LQR_K[3] * theta_dot);
    return shield_clip(u, -U_MAX_V, U_MAX_V);
}

// ---------------------- Core 1: 200 Hz Control Task -----------------
void control_task(void* pvParameters) {
    (void)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(5);  // 200 Hz

    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        int64_t t0_us = esp_timer_get_time();

        if (g_reset_req) {
            g_reset_req = false;
            shield_reset(&g_shield);
            g_pid_int_th = 0.0f; g_pid_int_x = 0.0f; g_u_prev = 0.0f;
            enc_left_cnt = 0; enc_right_cnt = 0; g_prev_x = 0.0f; g_xdot_filt = 0.0f;
            target_x_ref = 0.0f;
        }

        // 1. Read IMU & Encoders
        float th_acc = 0.0f, gyro_y = 0.0f;
        unsigned long now_ms = millis();
        if (mpu6050_read(&th_acc, &gyro_y)) {
            g_last_imu_ms = now_ms;
            kalman_update(&g_kf, th_acc, gyro_y, CONTROL_DT_S);
        }
        unsigned long imu_age_ms = now_ms - g_last_imu_ms;

        long cnt_l, cnt_r;
        portENTER_CRITICAL(&g_mux);
        cnt_l = enc_left_cnt;
        cnt_r = enc_right_cnt;
        portEXIT_CRITICAL(&g_mux);

        float avg_ticks = 0.5f * (float)(cnt_l + cnt_r);
        float x_meas = (avg_ticks / ENCODER_CPR) * (2.0f * M_PI * WHEEL_RADIUS_M);
        float raw_vel = (x_meas - g_prev_x) / CONTROL_DT_S;
        g_prev_x = x_meas;
        g_xdot_filt = 0.30f * raw_vel + 0.70f * g_xdot_filt;

        float theta = g_kf.angle;
        float theta_dot = g_kf.rate;

        // 2. Compute control action (PID / LQR / Embedded RL)
        float u_lqr_track = compute_lqr(x_meas, g_xdot_filt, theta, theta_dot, target_x_ref, target_v_ref);
        // Survival LQR prioritizes upright recovery in-place (x_ref = x_meas, v_ref = 0)
        float u_lqr_safe  = compute_lqr(x_meas, g_xdot_filt, theta, theta_dot, x_meas, 0.0f);
        float u_raw = 0.0f;
        int mode = ctrl_mode;
        if (mode == 0) {
            u_raw = compute_cascade_pid(x_meas, g_xdot_filt, theta, theta_dot, target_x_ref, target_v_ref);
        } else if (mode == 1) {
            u_raw = u_lqr_track;
        } else {
            u_raw = rl_policy_infer(
                x_meas, g_xdot_filt, theta, theta_dot,
                target_x_ref, target_v_ref, g_u_prev, U_MAX_V
            );
        }

        // 3. Pass through Independent 3-Level Safety Shield
        float u_safe = shield_filter(
            &g_shield, u_raw, u_lqr_safe, theta, theta_dot, g_vbat_v, imu_age_ms
        );
        g_u_prev = u_safe;

        // 4. Actuate Motors, Estimate Bond-Graph Current & Safety LED/Buzzer
        set_motor_voltage(u_safe, 0.0f);
        float omega_rel = (g_xdot_filt / WHEEL_RADIUS_M) - theta_dot;
        g_curr_a = 2.0f * fabsf(u_safe - (0.0118f * 34.0f * omega_rel)) / 6.5f;
        digitalWrite(PIN_LED, (g_shield.last_level >= 2) ? HIGH : LOW);
        digitalWrite(PIN_BUZZER, (g_shield.last_level == 3) ? HIGH : LOW);

        uint32_t loop_us = (uint32_t)(esp_timer_get_time() - t0_us);

        // 5. Publish snapshot for Telemetry Task on Core 0
        portENTER_CRITICAL(&g_mux);
        g_telem.t_ms          = now_ms;
        g_telem.mode          = mode;
        g_telem.x             = x_meas;
        g_telem.x_dot         = g_xdot_filt;
        g_telem.theta_deg     = theta * (180.0f / M_PI);
        g_telem.theta_dot_dps = theta_dot * (180.0f / M_PI);
        g_telem.u_raw         = u_raw;
        g_telem.u_safe        = u_safe;
        g_telem.shield_lvl    = g_shield.last_level;
        g_telem.vbat          = g_vbat_v;
        g_telem.curr_a        = g_curr_a;
        g_telem.loop_us       = loop_us;
        portEXIT_CRITICAL(&g_mux);
    }
}

// ---------------------- Core 0: Telemetry & Command Task ------------
void telemetry_task(void* pvParameters) {
    (void)pvParameters;
    char buf[160];
    bool prev_btn = HIGH;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));  // 50 Hz telemetry stream

        // Read 3S 18650 battery voltage via 33k/10k ADC divider on GPIO 36
        uint32_t adc_mv = analogReadMilliVolts(PIN_VBAT_ADC);
        float v_read = ((float)adc_mv * 0.001f) * VBAT_DIV_GAIN;
        if (v_read > 2.0f) {
            // Smooth filter when battery divider is connected (ignores USB-only bench test)
            g_vbat_v = 0.10f * v_read + 0.90f * g_vbat_v;
        }

        // Physical mode switch button (debounced edge)
        bool btn = digitalRead(PIN_BTN_MODE);
        if (prev_btn == HIGH && btn == LOW) {
            ctrl_mode = (ctrl_mode + 1) % 3;
            g_reset_req = true;
        }
        prev_btn = btn;

        // Serial CLI commands: '0'/'1'/'2' mode, 'r' reset E-Stop, 'f' forward 0.5m, 'b' back 0m
        while (Serial.available()) {
            char c = Serial.read();
            if (c == '0') ctrl_mode = 0;
            else if (c == '1') ctrl_mode = 1;
            else if (c == '2') ctrl_mode = 2;
            else if (c == 'r' || c == 'R') g_reset_req = true;
            else if (c == 'f' || c == 'F') target_x_ref = 0.5f;
            else if (c == 'b' || c == 'B') target_x_ref = 0.0f;
        }

        TelemetryFrame f;
        portENTER_CRITICAL(&g_mux);
        f = g_telem;
        portEXIT_CRITICAL(&g_mux);

        int n = snprintf(
            buf, sizeof(buf),
            "%lu,%d,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.2f,%lu",
            f.t_ms, f.mode, f.x, f.x_dot, f.theta_deg, f.theta_dot_dps,
            f.u_raw, f.u_safe, f.shield_lvl, f.vbat, f.curr_a, (unsigned long)f.loop_us
        );
        Serial.println(buf);

        if (ENABLE_WIFI && WiFi.status() == WL_CONNECTED && n > 0) {
            udp.beginPacket(PC_IP, UDP_PORT);
            udp.write((const uint8_t*)buf, n);
            udp.endPacket();
        }
    }
}

void setup() {
    Serial.begin(115200);
    Wire.begin(PIN_SDA, PIN_SCL, 400000);

    pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
    pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
    pinMode(PIN_LED, OUTPUT);  pinMode(PIN_BUZZER, OUTPUT);
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);  // Full 0..3.1V ADC range for 12.6V/4.3=2.93V

    // 20 kHz, 10-bit LEDC PWM (compatible with both Arduino-ESP32 v2.x and v3.x)
    motor_pwm_setup();

    pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
    enc_l_prev = ((uint8_t)digitalRead(PIN_ENC_L_A) << 1) | (uint8_t)digitalRead(PIN_ENC_L_B);
    enc_r_prev = ((uint8_t)digitalRead(PIN_ENC_R_A) << 1) | (uint8_t)digitalRead(PIN_ENC_R_B);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isr_enc_left, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isr_enc_left, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isr_enc_right, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isr_enc_right, CHANGE);

    if (!mpu6050_init()) {
        Serial.println("[ERR] MPU6050 not detected! Check SDA=21, SCL=22.");
    }

    // 1.5-second stationary Gyro Bias & Initial Pitch Calibration
    Serial.println("[CAL] Hold robot still for gyro bias calibration...");
    float sum_g = 0.0f, sum_th = 0.0f, th0 = 0.0f, gy = 0.0f;
    int valid_cnt = 0;
    for (int i = 0; i < 300; ++i) {
        if (mpu6050_read(&th0, &gy)) {
            sum_g += gy;
            sum_th += th0;
            valid_cnt++;
        }
        delay(5);
    }
    if (valid_cnt > 0) {
        g_gyro_zero = sum_g / (float)valid_cnt;
        th0 = sum_th / (float)valid_cnt;
    }
    kalman_init(&g_kf, th0);
    shield_reset(&g_shield);
    g_last_imu_ms = millis();

    if (ENABLE_WIFI) {
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        udp.begin(UDP_PORT);
    }

    Serial.println("[OK] Starting 200 Hz Control Task (Core 1) & Telemetry Task (Core 0)");
    xTaskCreatePinnedToCore(control_task,   "Ctrl200Hz", 8192, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(telemetry_task, "Telem50Hz", 4096, NULL, 1, NULL, 0);
}

void loop() {
    vTaskDelay(portMAX_DELAY);  // All work handled by pinned FreeRTOS tasks
}
