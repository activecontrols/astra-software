#include "TrajectoryLogger.h"
#include "CommandRouter.h"
#include "CommsSerial.h"
#include "FlashLogging.h"
#include "GPS.h"

#include "flash.h"

namespace TrajectoryLogger {

void log_x_est() {
  Logging::write(ENTRY_X_EST);

  // log x_est
  Logging::write((uint8_t *)(ControllerAndEstimator::x_est.data()), sizeof(ControllerAndEstimator::x_est(0)) * (ControllerAndEstimator::x_est.size()));

  return;
}

void log_flight_p() {
  Logging::write(ENTRY_FLIGHT_P);

  Logging::write((uint8_t *)(ControllerAndEstimator::Flight_P.data()), sizeof(ControllerAndEstimator::Flight_P(0)) * (ControllerAndEstimator::Flight_P.size()));

  return;
}

void log_dnf_XY() {
  Logging::write(ENTRY_DNF_XY);

  Logging::write((uint8_t *)(ControllerAndEstimator::dnf_X.data()), sizeof(ControllerAndEstimator::dnf_X(0)) * (ControllerAndEstimator::dnf_X.size()));

  Logging::write((uint8_t *)(ControllerAndEstimator::dnf_Y.data()), sizeof(ControllerAndEstimator::dnf_Y(0)) * (ControllerAndEstimator::dnf_Y.size()));

  return;
}

void flash_log_sensor(float time, float loop_dT, int phase, Controller_Input ci, Controller_Output co) {

  Logging::write(ENTRY_LOOP_STATE);

  LoopState loopState{};
  loopState.time = time;
  loopState.phase = phase;
  loopState.loop_dT = loop_dT;
  for (int i = 0; i < Trajectory::TRAJ_NUM_STATES; i++) {
    loopState.X_trg[i] = ci.X_trg[i];
  }
  for (int i = 0; i < Trajectory::TRAJ_NUM_INPUTS; i++) {
    loopState.U_ff[i] = ci.U_ff[i];
  }

  Logging::write((uint8_t *)&loopState, sizeof(loopState));

  Logging::write(ENTRY_IMU);
  Logging::write((uint8_t *)&ci.imu, sizeof(ci.imu));

  if (ci.new_mag_packet) {
    Logging::write(ENTRY_MAG);
    Logging::write((uint8_t *)&ci.mag, sizeof(ci.mag));
  }

  if (ci.new_gps_packet) {
    Logging::write(ENTRY_GPS);
    Logging::write((uint8_t *)&ci.gps, sizeof(ci.gps));
  }

  static_assert(sizeof(co) == 16);

  Logging::write(ENTRY_CONTROLLER_OUT);
  // log controller output
  Logging::write((uint8_t *)&co, sizeof(co));

  return;
}

// write IMU calib, MAG calib to flash
void log_calib_flash() {
  Logging::write(ENTRY_CALIB);

  // some checks to make sure the compiler isn't adding weird padding
  static_assert(sizeof(IMU::Calib) == 8 * 9);
  static_assert(sizeof(Mag::calibration) == 12 * 4);
  static_assert(IMU_COUNT == 1);

  // write imu calibration to flash (we are only using IMU 0 for now)
  Logging::write((uint8_t *)&IMU::IMUs[0].calib, sizeof(IMU::IMUs[0].calib));

  // write mag calibration to flash
  Logging::write((uint8_t *)&Mag::calib, sizeof(Mag::calib));

  return;
}

void log_complete() {
  Logging::complete();
}

void send_flash_over_serial(const char *arg) {
  uint8_t last_page[PAGE_SIZE];
  uint32_t addr = 0;

  if (strlen(arg) > 0) {
    addr = atoi(arg);

    if (addr > FLASH_MAX_ADDR - PAGE_SIZE) {
      CommsSerial.printf("Error: invalid address %d\n");
      return;
    }
  } else {
    CommsSerial.println("Usage:\ndump_flash <start address in base 10>\n");
    return;
  }

  int idx = 0;

  while (USB_CommsSerial.available()) // empty receive buffer just in case
  {
    USB_CommsSerial.read();
  }

  while (1) {

    Flash::read(addr, PAGE_SIZE, last_page);

    USB_CommsSerial.write(last_page, sizeof(last_page));

    bool end = true;

    uint8_t cs_A = 0;
    uint8_t cs_B = 0;
    for (int i = 0; i < sizeof(last_page); ++i) {
      cs_A += last_page[i];
      cs_B += cs_A;
      if (last_page[i] != 0xFF) {
        end = false;
      }
    }

    USB_CommsSerial.write(cs_A);
    USB_CommsSerial.write(cs_B);

    if (end) {
      USB_CommsSerial.write('k');
      break;
    }

    USB_CommsSerial.write('c');

    idx %= PAGE_SIZE;

    addr += PAGE_SIZE;

    // wait for serial to send a c before sending the next page
    int c;

    uint32_t wait_start_time = millis();
    do {
      c = USB_CommsSerial.read();

      // if (0){
      if (millis() - wait_start_time > 5000) {
        CommsSerial.println("Error: flash dump timed out");
        return;
      }
    } while (!(c == 'k' || c == 'c'));

    if (c == 'k') {
      return;
    }
  }

  return;
}

void begin() {
  CommandRouter::add(send_flash_over_serial, "dump_flash", "use this with traj_following/dump.py");
}

} // namespace TrajectoryLogger