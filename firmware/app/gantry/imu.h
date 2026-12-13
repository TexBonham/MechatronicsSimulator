/* Gantry IMU driver (FW-060): an LSM6DSO on the design's I2C bus, read through the board interface's bus mailbox only
 * (FW-032, invariant 8). Rates and accelerations in micro SI units for the anti-sway policy (FW-033).
 */
#ifndef GANTRY_IMU_H
#define GANTRY_IMU_H

#include "mechsim_board.h"

#define GANTRY_IMU_AXES 3u
/* A tick yields at most one event per IMU transaction, and at most four are ever outstanding. */
#define GANTRY_IMU_MAX_EVENTS 4u

typedef struct gantry_imu {
    /* Body rates about the sensor's x, y, z axes, micro radians per second. */
    int32_t gyro_urad_s[GANTRY_IMU_AXES];
    /* Specific force along the sensor's x, y, z axes, micrometres per second squared. */
    int32_t accel_um_s2[GANTRY_IMU_AXES];
    /* 1 while the values above come from a burst read of the configured device (FW-060). */
    uint8_t valid;
    /* 1 from GANTRY_IMU_FAULT_REPLIES consecutive failed transactions until one succeeds. */
    uint8_t faulted;
    uint32_t failures;
    uint8_t configure;
    uint8_t config_outstanding;
    uint8_t read_outstanding;
    uint8_t sampled;
} gantry_imu;

typedef struct gantry_imu_events {
    uint8_t count;
    uint8_t code[GANTRY_IMU_MAX_EVENTS];
    uint16_t arg[GANTRY_IMU_MAX_EVENTS];
} gantry_imu_events;

void gantry_imu_init(gantry_imu *imu);
/* Takes this tick's replies and refusals of the IMU's transactions; returns the events to log. */
gantry_imu_events gantry_imu_receive(gantry_imu *imu, const mechsim_board_inputs *inputs);
/* Appends this tick's IMU transactions after the requests already in outputs. */
void gantry_imu_request(gantry_imu *imu, mechsim_board_outputs *outputs);

#endif
