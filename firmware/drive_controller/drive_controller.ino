#include <Arduino.h>
#include <esp_arduino_version.h>
#include <esp_system.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/int64_multi_array.h>
#include "control_math.h"

const int PWM[2] = {18, 4}, DIR[2] = {13, 15};
const int EA[2] = {32, 27}, EB[2] = {33, 26};
const int ENC_SIGN[2] = {1, 1};
const bool MOTOR_INVERT[2] = {false, false};
const float R = 0.0367f, TRACK = 0.239f, CPR[2] = {3510.0f, 3510.0f};
const float MAX_RPM = 20, MAX_V = 0.075f, MAX_W = 0.6f;
const int PWM_LIMIT = 100;
const uint32_t PERIOD_US = 20000, TIMEOUT_MS = 250;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t ticks[2] = {0, 0};
PI pi[2] = {PI(2, 10, PWM_LIMIT), PI(2, 10, PWM_LIMIT)};
float target[2] = {}, rpm[2] = {}, feedback[6] = {};
int applied[2] = {};
uint32_t last_cmd = 0, last_control = 0, last_feedback = 0;
bool received = false;
rcl_node_t node;
rcl_subscription_t sub;
rcl_publisher_t pub, ticks_pub;
int64_t wheel_ticks[4] = {};
std_msgs__msg__Int64MultiArray ticks_msg;
rclc_support_t support;
rclc_executor_t executor;
geometry_msgs__msg__Twist cmd;
std_msgs__msg__Float32MultiArray msg;

void IRAM_ATTR enc_left() {
    portENTER_CRITICAL_ISR(&mux);
    ticks[0] += digitalRead(EB[0]) ? -ENC_SIGN[0] : ENC_SIGN[0];
    portEXIT_CRITICAL_ISR(&mux);
}
void IRAM_ATTR enc_right() {
    portENTER_CRITICAL_ISR(&mux);
    ticks[1] += digitalRead(EB[1]) ? -ENC_SIGN[1] : ENC_SIGN[1];
    portEXIT_CRITICAL_ISR(&mux);
}
void pwm_write(int i, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PWM[i], duty);
#else
    ledcWrite(i, duty);
#endif
}
void motor(int i, int value) {
    value = constrain(value, -PWM_LIMIT, PWM_LIMIT);
    if (value * applied[i] < 0) value = 0;
    pwm_write(i, 0);
    if (value) digitalWrite(DIR[i], (value > 0) != MOTOR_INVERT[i]);
    pwm_write(i, abs(value));
    applied[i] = value;
}
void stop_motors() {
    for (int i = 0; i < 2; ++i) { motor(i, 0); pi[i].reset(); target[i] = 0; }
}
void check(rcl_ret_t ret) {
    if (ret == RCL_RET_OK) return;
    stop_motors();
    while (true) delay(100);
}
void on_command(const void *data) {
    const auto *m = static_cast<const geometry_msgs__msg__Twist *>(data);
    if (!isfinite(m->linear.x) || !isfinite(m->angular.z)) {
        received = false;
        stop_motors();
        return;
    }
    auto t = wheel_targets(clampf(m->linear.x, -MAX_V, MAX_V),
                           clampf(m->angular.z, -MAX_W, MAX_W), R, TRACK, MAX_RPM);
    target[0] = t.left; target[1] = t.right;
    last_cmd = millis(); received = true;
}
void setup() {
    for (int i = 0; i < 2; ++i) {
        pinMode(PWM[i], OUTPUT); digitalWrite(PWM[i], LOW);
        pinMode(DIR[i], OUTPUT); digitalWrite(DIR[i], LOW);
        pinMode(EA[i], INPUT_PULLUP); pinMode(EB[i], INPUT_PULLUP);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
        if (!ledcAttach(PWM[i], 20000, 8)) { stop_motors(); while (true) delay(100); }
#else
        ledcSetup(i, 20000, 8); ledcAttachPin(PWM[i], i);
#endif
        pwm_write(i, 0);
    }
    attachInterrupt(digitalPinToInterrupt(EA[0]), enc_left, RISING);
    attachInterrupt(digitalPinToInterrupt(EA[1]), enc_right, RISING);
    Serial.begin(115200);
    set_microros_transports();
    auto allocator = rcl_get_default_allocator();
    rcl_init_options_t options = rcl_get_zero_initialized_init_options();
    check(rcl_init_options_init(&options, allocator));
    check(rcl_init_options_set_domain_id(&options, 42));
    check(rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator));
    check(rcl_init_options_fini(&options));
    check(rclc_node_init_default(&node, "drive", "", &support));
    check(rclc_subscription_init_default(&sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel1"));
    check(rclc_publisher_init_best_effort(&pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/drive_feedback"));
    check(rclc_publisher_init_best_effort(&ticks_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int64MultiArray), "/wheel_ticks"));
    ticks_msg.data.data = wheel_ticks;
    ticks_msg.data.size = 4;
    ticks_msg.data.capacity = 4;
    wheel_ticks[3] = esp_random();
    msg.data.data = feedback; msg.data.size = 6; msg.data.capacity = 6;
    check(rclc_executor_init(&executor, &support.context, 1, &allocator));
    check(rclc_executor_add_subscription(&executor, &sub, &cmd, on_command, ON_NEW_DATA));
    last_control = micros();
}
void loop() {
    if (received && millis() - last_cmd > TIMEOUT_MS) {
        received = false; stop_motors();
    }
    auto ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
    if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) { received = false; stop_motors(); }
    uint32_t now = micros();
    uint32_t elapsed = now - last_control;
    if (elapsed < PERIOD_US) return;
    last_control = now;
    int32_t delta[2];
    portENTER_CRITICAL(&mux);
    for (int i = 0; i < 2; ++i) { delta[i] = ticks[i]; ticks[i] = 0; }
    portEXIT_CRITICAL(&mux);
    wheel_ticks[0] += delta[0];
    wheel_ticks[1] += delta[1];
    wheel_ticks[2] += elapsed;
    float dt = elapsed * 1e-6f;
    if (elapsed > 100000 || !received || millis() - last_cmd > TIMEOUT_MS) {
        received = false; stop_motors();
    }
    for (int i = 0; i < 2; ++i) {
        rpm[i] = encoder_rpm(delta[i], CPR[i], dt);
        if (received) motor(i, lroundf(pi[i].update(target[i], rpm[i], dt)));
    }
    if (millis() - last_feedback >= 100) {
        last_feedback = millis();
        feedback[0] = target[0]; feedback[1] = target[1];
        feedback[2] = rpm[0]; feedback[3] = rpm[1];
        feedback[4] = R * 6.2831853f / 60.0f * (rpm[0] + rpm[1]) * 0.5f;
        feedback[5] = R * 6.2831853f / 60.0f * (rpm[1] - rpm[0]) / TRACK;
        if (rcl_publish(&ticks_pub, &ticks_msg, nullptr) != RCL_RET_OK ||
            rcl_publish(&pub, &msg, nullptr) != RCL_RET_OK) {
            received = false; stop_motors();
        }
    }
}
