#include "Serial_reader.h"
#include "headers.h"

namespace {
constexpr double OVER_ANGLE_SHUTOFF_DEG = 180.0;
constexpr uint32_t SAFETY_CHECK_US = 2000UL;  // Verificacion de seguridad a 500 Hz

PID pidController;
PI_D pi_dController;
Hinf hinfController;
HinfBmi hinfBmiController; // Controlador 3b: H-infinito + BMI160
HinfInv hinfInvController; // Controlador 3d: H-infinito Dinamica Inversa
MRAC mracController;       // Controlador 4: LQR-MRAC existente
LQIMRAC lqiMracController; // Controlador 5: nuevo LQI-MRAC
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
      hinfBmiController.Reset();
      hinfInvController.Reset();
      mracController.Reset();
      // LQIMRAC se reinicia al seleccionarlo; se evita calcular CARE al detener.
    } else if (st.controllerId == 1) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      if (lastController != 1) {
        pidController.Reset();
      }
    } else if (st.controllerId == 2 || st.controllerId == 6) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      if (lastController != 2 && lastController != 6) {
        pi_dController.Reset();
      }
    } else if (st.controllerId == 3 || st.controllerId == 10) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      hinfController.Reset();
    } else if (st.controllerId == 12 || st.controllerId == 13) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      hinfBmiController.Reset();
    } else if (st.controllerId == 14 || st.controllerId == 15) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      hinfInvController.Reset();
    } else if (st.controllerId == 4 || st.controllerId == 9) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      mracController.Reset();
    } else if (st.controllerId == 5 ||
           st.controllerId == 11 ||
           st.controllerId == 16) {
      if (lastController == 0) {
        trajectory_sync_to_angle(readAngle() / ANG_TO_DEG);
      }
      lqiMracController.Reset();
    }
    lastController = st.controllerId;
  }

  // Proteccion de sobre-angulo (> 180 deg): excluye modos en seco.
  const bool motorControllerActive =
      (st.controllerId != 0 && st.controllerId != 9 &&
       st.controllerId != 10 && st.controllerId != 11 &&
       st.controllerId != 13 && st.controllerId != 15);

  if (motorControllerActive) {
    static uint32_t lastSafetyUs = 0;
    const uint32_t nowUs = micros();
    if (static_cast<uint32_t>(nowUs - lastSafetyUs) >= SAFETY_CHECK_US) {
      lastSafetyUs = nowUs;
      const double curAngleDeg = readAngle() / ANG_TO_DEG;
      if (curAngleDeg > OVER_ANGLE_SHUTOFF_DEG) {
        stopMotor();
        pidController.Reset();
        pi_dController.Reset();
        hinfController.Reset();
        hinfBmiController.Reset();
        hinfInvController.Reset();
        mracController.Reset();
        lastController = 0;
        serial_reader_force_stop(
            "[SEGURIDAD] Angulo > 180.0 deg: controlador y motor APAGADOS.");
        return;
      }
    }
  }

  if (st.controllerId == 1) {
    pidController.Run(PIDPreset::Original);

  } else if (st.controllerId == 2) {
    pi_dController.Run(PI_DPreset::Equilibrado172);
  } else if (st.controllerId == 6) {
    pi_dController.Run(PI_DPreset::OpcionA);
  } else if (st.controllerId == 3) {
    hinfController.Run(true);
  } else if (st.controllerId == 10) {
    hinfController.Run(false);
  } else if (st.controllerId == 12) {
    hinfBmiController.Run(true);
  } else if (st.controllerId == 13) {
    hinfBmiController.Run(false);
  } else if (st.controllerId == 14) {
    hinfInvController.Run(true);
  } else if (st.controllerId == 15) {
    hinfInvController.Run(false);
  } else if (st.controllerId == 4) {
    mracController.Run(true);
  } else if (st.controllerId == 9) {
    mracController.Run(false);
  } else if (st.controllerId == 5) {

      // LQI-MRAC original
      lqiMracController.Run(true, false, false);

  } else if (st.controllerId == 11) {

      // LQI-MRAC en seco
      lqiMracController.Run(false, false, false);

  } else if (st.controllerId == 16) {

      // LQI-MRAC con sigma y filtro
      lqiMracController.Run(true, true, true);

  } else {

      stopMotor();
  }
}
