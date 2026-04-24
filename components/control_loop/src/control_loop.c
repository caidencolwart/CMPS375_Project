#include "control_loop.h"
#include "crsf_radio.h"
#include "motor_control.h"
#include "communication.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <stdbool.h>
#include <math.h>

static const char *TAG = "CONTROL_LOOP";

// =====================================================
// LOOP SETTINGS
// =====================================================
#define LOOP_DT 0.001f

// =====================================================
// FLIGHT STATES
// =====================================================
typedef enum
{
    STATE_DISARMED = 0,
    STATE_ARMED,
    STATE_EMERGENCY
} flight_state_t;

// =====================================================
// MODES
// =====================================================
typedef enum
{
    MODE_MANUAL = 0,
    MODE_TRACKING
} control_mode_t;

// =====================================================
// PID STRUCT
// =====================================================
typedef struct
{
    float kp, ki, kd;
    float integral;
    float prev_error;
} pid_controller_t;

// =====================================================
// GLOBALS
// =====================================================
static flight_state_t flight_state = STATE_DISARMED;
static control_mode_t control_mode = MODE_MANUAL;

static imu_data_t imu = {0};

// =====================================================
// SAFE START PID GAINS (F450)
// =====================================================
static pid_controller_t pid_roll  = {.kp=3.2f, .ki=0.015f, .kd=0.12f};
static pid_controller_t pid_pitch = {.kp=3.2f, .ki=0.015f, .kd=0.12f};
static pid_controller_t pid_yaw   = {.kp=2.0f, .ki=0.010f, .kd=0.05f};

static bool last_tracking = false;
static float hold_throttle = 1050.0f;

// =====================================================
// HELPERS
// =====================================================
static float clampf(float v, float minv, float maxv)
{
    if (v < minv) return minv;
    if (v > maxv) return maxv;
    return v;
}

static float deadzone(float v, float d)
{
    return (fabsf(v) < d) ? 0.0f : v;
}

static void pid_reset(pid_controller_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

static float pid_step(pid_controller_t *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;

    pid->integral += error * dt;
    pid->integral = clampf(pid->integral, -100.0f, 100.0f);

    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    return (pid->kp * error) +
           (pid->ki * pid->integral) +
           (pid->kd * derivative);
}

// =====================================================
// MOTOR MIX (F450 X FRAME)
// M1 FR, M2 RR, M3 RL, M4 FL
// =====================================================
static void mix(float throttle, float roll, float pitch, float yaw,
                uint16_t *m1, uint16_t *m2, uint16_t *m3, uint16_t *m4)
{
    // F450 X layout:
    // M1 FR, M2 RR, M3 RL, M4 FL

    float m1f = throttle + pitch + roll - yaw; // FR
    float m2f = throttle - pitch + roll + yaw; // RR
    float m3f = throttle - pitch - roll - yaw; // RL
    float m4f = throttle + pitch - roll + yaw; // FL

    m1f = clampf(m1f, 1000, 2000);
    m2f = clampf(m2f, 1000, 2000);
    m3f = clampf(m3f, 1000, 2000);
    m4f = clampf(m4f, 1000, 2000);

    *m1 = (uint16_t)m1f;
    *m2 = (uint16_t)m2f;
    *m3 = (uint16_t)m3f;
    *m4 = (uint16_t)m4f;
}

// =====================================================
// MAIN CONTROL LOOP
// =====================================================
static void control_loop_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "1kHz control loop started");

    while (1)
    {
        // =================================================
        // ATTITUDE UPDATE
        // =================================================
        const imu_data_t *s = control_loop_get_imu();

        imu.roll  = s->roll;
        imu.pitch = s->pitch;
        imu.yaw   = s->yaw;
        
        // =================================================
        // RADIO INPUT
        // =================================================
        const crsf_data_t *crsf = crsf_get_data();

        if (crsf->signal_lost)
            flight_state = STATE_EMERGENCY;

        switch (flight_state)
        {

        // ================= DISARMED =================
        case STATE_DISARMED:
        {
            motor_control_set_speeds(1000,1000,1000,1000);

            if (crsf->channels[4] > 1500)
            {
                pid_reset(&pid_roll);
                pid_reset(&pid_pitch);
                pid_reset(&pid_yaw);

                flight_state = STATE_ARMED;
                ESP_LOGI(TAG, "ARMED");
            }
            break;
        }

        // ================= ARMED =================
        case STATE_ARMED:
        {
            bool tracking = (crsf->channels[6] > 1500);

            // ---------------- INPUTS ----------------
            float roll_in  = deadzone((crsf->channels[0] - 1500) / 500.0f, 0.05f);
            float pitch_in = deadzone((crsf->channels[1] - 1500) / 500.0f, 0.05f);
            float yaw_in   = deadzone((crsf->channels[3] - 1500) / 500.0f, 0.05f);

            float thr_in = (crsf->channels[2] - 1000) / 1000.0f;
            thr_in = clampf(thr_in, 0.0f, 1.0f);

            // SAFER THROTTLE RANGE (IMPORTANT)
            float throttle = 1050.0f + thr_in * 800.0f;

            float roll_sp = 0, pitch_sp = 0, yaw_sp = 0;

            // ================= MANUAL =================
            if (!tracking)
            {
                control_mode = MODE_MANUAL;

                roll_sp  = roll_in * 25.0f;
                pitch_sp = pitch_in * 25.0f;
                yaw_sp   = yaw_in * 90.0f;

                last_tracking = false;
            }

            // ================= TRACKING =================
            else
            {
                control_mode = MODE_TRACKING;

                if (!last_tracking)
                {
                    hold_throttle = throttle;
                    last_tracking = true;
                }

                throttle = hold_throttle;

                yaw_sp = yaw_in * 90.0f;

                pi_command_t cmd = {0};

                if (communication_get_latest_cmd(&cmd))
                {
                    roll_sp  = clampf(cmd.roll,  -20, 20);
                    pitch_sp = clampf(cmd.pitch, -20, 20);
                    yaw_sp   = clampf(cmd.yaw,   -90, 90);
                }
            }

            // ================= SAFETY =================
            if (throttle < 1120.0f)
            {
                motor_control_set_speeds(1000,1000,1000,1000);

                pid_reset(&pid_roll);
                pid_reset(&pid_pitch);
                pid_reset(&pid_yaw);
                break;
            }

            // ================= PID =================
            float roll_out  = pid_step(&pid_roll,  roll_sp,  imu.roll,  LOOP_DT);
            float pitch_out = pid_step(&pid_pitch, pitch_sp, imu.pitch, LOOP_DT);

            // IMPORTANT FIX: yaw uses gyro rate, NOT angle
            float yaw_out   = pid_step(&pid_yaw, yaw_sp, imu.gyro_yaw, LOOP_DT);

            roll_out  = clampf(roll_out,  -180, 180);
            pitch_out = clampf(pitch_out, -180, 180);
            yaw_out   = clampf(yaw_out,   -120, 120);

            // ================= MIX =================
            uint16_t m1,m2,m3,m4;

            mix(throttle, roll_out, pitch_out, yaw_out,
                &m1,&m2,&m3,&m4);

            motor_control_set_speeds(m1,m2,m3,m4);

            // DISARM
            if (crsf->channels[4] < 1500)
                flight_state = STATE_DISARMED;

            break;
        }

        // ================= FAILSAFE =================
        case STATE_EMERGENCY:
        {
            motor_control_set_speeds(1000,1000,1000,1000);

            if (!crsf->signal_lost && crsf->channels[4] > 1500)
                flight_state = STATE_ARMED;

            break;
        }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}

// =====================================================
// INIT
// =====================================================
void control_loop_setup(void)
{
    ESP_LOGI(TAG, "Init control loop");

    xTaskCreatePinnedToCore(
        control_loop_task,
        "ctrl_loop",
        4096,
        NULL,
        15,
        NULL,
        0
    );
}

// =====================================================
// API
// =====================================================
const imu_data_t *control_loop_get_imu(void)
{
    return &imu;
}

bool control_loop_is_armed(void)
{
    return (flight_state == STATE_ARMED);
}

void control_loop_emergency_stop(void)
{
    flight_state = STATE_EMERGENCY;
    motor_control_set_speeds(1000,1000,1000,1000);
}