#pragma once

#include "controller_and_estimator.h"
#include <stdint.h>
#include <sys/cdefs.h>

const uint8_t ENTRY_IMU = 0;
const uint8_t ENTRY_MAG = 1;
const uint8_t ENTRY_GPS = 2;
const uint8_t ENTRY_X_EST = 3;
const uint8_t ENTRY_CALIB = 4;
const uint8_t ENTRY_CONTROLLER_OUT = 5;
const uint8_t ENTRY_LOOP_STATE = 6;
const uint8_t ENTRY_FLIGHT_P = 7;
const uint8_t ENTRY_DNF_XY = 8;
// const uint8_t ENTRY_TRAJECTORY = 8;

struct __packed LoopState {
  float time;
  float loop_dT;
  uint8_t phase;
  float X_trg[15];
  float U_ff[4];
};

static_assert(sizeof(LoopState) == 85, "sizeof(LoopState) error");
static_assert(sizeof(IMU_State) == 24, "sizeof(IMU_MAG_State) error");
static_assert(sizeof(MAG_State) == 12, "sizeof(IMU_MAG_State) error");
static_assert(sizeof(GPS_State) == 24, "sizeof(GPS_State) error");

namespace TrajectoryLogger {

void flash_log_sensor(float time, float loop_dT, int phase, const Controller_Input ci, const Controller_Output co);

void log_calib_flash();

void log_x_est();

void log_dnf_XY();

void log_flight_p();

void log_complete();

void send_flash_over_serial(const char *);

void begin();
}; // namespace TrajectoryLogger
