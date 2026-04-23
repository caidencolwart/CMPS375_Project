#include "control_loop.h"
#include "crsf_radio.h"
#include "motor_control.h"
#include "stabilizer.h"
#include "communication.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "CONTROL_LOOP";

// =============================
// LOOP SETTINGS
// =============================
#define LOOP_HZ 1000
#define LOOP_DT 0.001f

// =============================
// STATES
// =============================
typedef enum {
    STATE_DISARMED = 0,
    STATE_ARMED,
    STATE_EMERGENCY
} flight_state_t;

// =============================
// MODES
// =============================
typedef enum {
    MODE_MANUAL = 0,
    MODE_TRACKING
} control_mode_t;

// =============================
// PID
// =============================
typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;
    float prev_error;
} pid_controller_t;

// =============================
// GLOBALS
// =============================
static flight_state_t flight_state = STATE_DISARMED;
static control_mode_t control_mode = MODE_MANUAL;

static imu_data_t imu = {0};

// PID tuning
static pid_controller_t pid_roll  = {.kp=4.5f, .ki=0.05f, .kd=0.25f};
static pid_controller_t pid_pitch = {.kp=4.5f, .ki=0.05f, .kd=0.25f};
static pid_controller_t pid_yaw   = {.kp=2.0f, .ki=0.02f, .kd=0.10f};

// tracking
static bool last_tracking = false;
static float hold_throttle = 1300;

// =============================
// PID STEP
// =============================
static float pid_step(pid_controller_t *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;

    pid->integral += error * dt;

    if (pid->integral > 100.0f) pid->integral = 100.0f;
    if (pid->integral < -100.0f) pid->integral = -100.0f;

    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    return (pid->kp * error) +
           (pid->ki * pid->integral) +
           (pid->kd * derivative);
}

// =============================
// MOTOR MIXER (X QUAD)
// =============================
static void mix(float throttle, float roll, float pitch, float yaw,
                uint16_t *m0, uint16_t *m1,
                uint16_t *m2, uint16_t *m3)
{
    float a = throttle + roll + pitch + yaw;
    float b = throttle - roll + pitch - yaw;
    float c = throttle - roll - pitch + yaw;
    float d = throttle + roll - pitch - yaw;

    #define CLAMP(x) ((x) < 1000 ? 1000 : ((x) > 2000 ? 2000 : (x)))

    *m0 = CLAMP(a);
    *m1 = CLAMP(b);
    *m2 = CLAMP(c);
    *m3 = CLAMP(d);
}

// =============================
// CONTROL LOOP
// =============================
static void control_loop_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "1kHz control loop started");

    while (1)
    {
        // =============================
        // GET ATTITUDE
        // =============================
        const state_t *s = stabilizerGetState();

        imu.roll  = s->attitude.roll;
        imu.pitch = s->attitude.pitch;
        imu.yaw   = s->attitude.yaw;

        imu.gyro_roll  = 0.0f;
        imu.gyro_pitch = 0.0f;
        imu.gyro_yaw   = 0.0f;

        // =============================
        // RECEIVER
        // =============================
        const crsf_data_t *crsf = crsf_get_data();

        if (crsf->signal_lost)
        {
            flight_state = STATE_EMERGENCY;
        }

        switch (flight_state)
        {
            // =====================================
            // DISARMED
            // =====================================
            case STATE_DISARMED:
            {
                motor_control_set_speeds(1000,1000,1000,1000);

                if (crsf->channels[4] > 1500)
                {
                    flight_state = STATE_ARMED;

                    pid_roll.integral = 0;
                    pid_pitch.integral = 0;
                    pid_yaw.integral = 0;

                    ESP_LOGI(TAG, "ARMED");
                }
                break;
            }

            // =====================================
            // ARMED
            // =====================================
            case STATE_ARMED:
            {
                bool tracking = (crsf->channels[6] > 1500);

                // --------------------------
                // STICK INPUTS
                // --------------------------
                float roll_in  = (crsf->channels[0] - 1500) / 500.0f;
                float pitch_in = (crsf->channels[1] - 1500) / 500.0f;
                float thr_in   = (crsf->channels[2] - 1000) / 1000.0f;
                float yaw_in   = (crsf->channels[3] - 1500) / 500.0f;

                float throttle = 1000 + (thr_in * 1000);

                float roll_sp  = 0;
                float pitch_sp = 0;
                float yaw_sp   = 0;

                // =====================================
                // MANUAL MODE
                // =====================================
                if (!tracking)
                {
                    control_mode = MODE_MANUAL;

                    roll_sp  = roll_in * 35.0f;
                    pitch_sp = pitch_in * 35.0f;
                    yaw_sp   = yaw_in * 180.0f;

                    last_tracking = false;
                }

                // =====================================
                // TRACKING MODE
                // =====================================
                else
                {
                    control_mode = MODE_TRACKING;

                    // first time entering tracking mode
                    if (!last_tracking)
                    {
                        hold_throttle = throttle;
                        last_tracking = true;

                        ESP_LOGI(TAG, "TRACK MODE ON throttle=%.1f", hold_throttle);
                    }

                    throttle = hold_throttle;

                    pitch_sp = 0.0f;

                    // allow yaw stick still
                    yaw_sp = yaw_in * 120.0f;

                    pi_command_t pi_cmd = {0};

                if (communication_get_latest_cmd(&pi_cmd)) {
                    roll_sp  = pi_cmd.roll;
                     pitch_sp = pi_cmd.pitch;
                    yaw_sp   = pi_cmd.yaw;

                    // safety clamp
                    if (roll_sp > 20.0f) roll_sp = 20.0f;
                    if (roll_sp < -20.0f) roll_sp = -20.0f;

                    if (pitch_sp > 20.0f) pitch_sp = 20.0f;
                    if (pitch_sp < -20.0f) pitch_sp = -20.0f;

                    if (yaw_sp > 120.0f) yaw_sp = 120.0f;
                    if (yaw_sp < -120.0f) yaw_sp = -120.0f;
                }
                else {
                    roll_sp = 0.0f;
                    pitch_sp = 0.0f;
                    yaw_sp = 0.0f;
                }
                }

                // =====================================
                // PID OUTPUTS
                // =====================================
                float roll_out =
                    pid_step(&pid_roll, roll_sp, imu.roll, LOOP_DT);

                float pitch_out =
                    pid_step(&pid_pitch, pitch_sp, imu.pitch, LOOP_DT);

                float yaw_out =
                    pid_step(&pid_yaw, yaw_sp, imu.gyro_yaw, LOOP_DT);

                // =====================================
                // MOTOR OUTPUT
                // =====================================
                uint16_t m0,m1,m2,m3;

                mix(throttle,
                    roll_out,
                    pitch_out,
                    yaw_out,
                    &m0,&m1,&m2,&m3);

                motor_control_set_speeds(m0,m1,m2,m3);

                // disarm switch
                if (crsf->channels[4] < 1500)
                {
                    flight_state = STATE_DISARMED;
                    control_mode = MODE_MANUAL;
                    ESP_LOGI(TAG, "DISARMED");
                }

                break;
            }

            // =====================================
            // EMERGENCY
            // =====================================
            case STATE_EMERGENCY:
            {
                motor_control_set_speeds(1000,1000,1000,1000);

                if (!crsf->signal_lost &&
                    crsf->channels[4] > 1500)
                {
                    flight_state = STATE_ARMED;
                    ESP_LOGW(TAG, "Recovered from failsafe");
                }

                break;
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}

// =============================
// SETUP
// =============================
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

// =============================
// API
// =============================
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