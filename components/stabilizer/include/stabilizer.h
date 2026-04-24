#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float roll;
    float pitch;
    float yaw;
} state_t;

void stabilizer_init(void);
const state_t* stabilizerGetState(void);

#ifdef __cplusplus
}
#endif