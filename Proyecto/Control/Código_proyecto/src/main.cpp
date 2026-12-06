#include "Serial_reader.h"
#include "headers.h"

namespace {
PID pidController;
PI_D pi_dController;
Hinf hinfController;
} // namespace

void setup() {
  serial_reader_begin(Serial, 115200);
  motor_begin();
  Sensors_Setup();
  trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
  serial_reader_print_menu();
}

void loop() {
  serial_reader_process_events();

  const SystemCommandState st = serial_reader_get_state();
  static int lastController = 0;
  static TrajectoryMode lastTrajMode = st.trajMode;

  if (st.trajMode != lastTrajMode) {
    if (st.trajMode == TRAJ_RAMP) {
      trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
    }
    lastTrajMode = st.trajMode;
  }

  if (st.controllerId != lastController) {
    if (st.controllerId == 0) {
      stopMotor();
      hinfController.Reset();
    } else if (st.controllerId == 1) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      pidController.Reset();
    } else if (st.controllerId == 2 || st.controllerId == 6) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      if (lastController != 2 && lastController != 6) {
        pi_dController.Reset();
      }
    } else if (st.controllerId == 3 || st.controllerId == 5) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      hinfController.Reset();
    }
    lastController = st.controllerId;
  }

  if (st.controllerId == 1) {
    pidController.Run();
  } else if (st.controllerId == 2) {
    pi_dController.Run(PI_DPreset::Equilibrado172);
  } else if (st.controllerId == 6) {
    pi_dController.Run(PI_DPreset::OpcionA);
  } else if (st.controllerId == 3) {
    hinfController.Run(true);
  } else if (st.controllerId == 5) {
    hinfController.Run(false);
  } else {
    stopMotor();
  }
}
