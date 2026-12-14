#include "Serial_reader.h"
#include "Sensores.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr double MIN_REF_DEG = 0.0;
constexpr double MAX_REF_DEG = 178.0;
constexpr double MIN_RAMP_RATE_DEG_S = 0.5;
constexpr double MAX_RAMP_RATE_DEG_S = 180.0;

HardwareSerial* serialPort = nullptr;
bool taskStarted = false;
portMUX_TYPE valueMux = portMUX_INITIALIZER_UNLOCKED;

// Estado protegido por valueMux (solo POD para seguridad entre Core 0 y Core 1)
SystemCommandState cmdState = {
    0,          // controllerId: 0 = Detenido
    60.0,       // targetRefDeg
    TRAJ_RAMP,  // trajMode
    10.0,       // rampRateDegPerSec
    true,       // teleplotEnabled
    true,       // antiWindupEnabled
    false,      // pi_dUseBmi (false = derivada AS5600, true = derivada BMI160)
    true,       // mracAdaptationEnabled: ON por defecto
    1.0         // mracGammaScale: Gamma nominal por defecto
};
bool pendingPrintMenu = false;
bool pendingPrintStatus = false;
bool pendingPrintMsg = false;
char pendingMsg[128] = "";

// Estado de trayectoria usado solo desde el lazo de control (Core 1)
double currentRefDeg = 0.0;
double seqElapsedSec = 0.0;
bool seqLeadingIn = true;

struct SeqPoint {
  double timeSec;
  double angleDeg;
};

// Secuencia repetitiva continua y factible (24 s, rango 30..90 deg):
// cubre meseta baja, transicion rapida, meseta nominal (60 deg), rampa lenta
// hasta par gravitacional maximo (90 deg), bajada rapida al punto de
// linealizacion MRAC (50 deg), tramo triangular y retorno suave al inicio.
constexpr SeqPoint REPEATING_SEQ[] = {
    {0.0, 30.0},
    {2.5, 30.0},
    {3.5, 60.0},
    {6.5, 60.0},
    {10.5, 90.0},
    {13.5, 90.0},
    {14.5, 50.0},
    {17.0, 50.0},
    {19.0, 75.0},
    {21.0, 45.0},
    {24.0, 30.0},
};
constexpr size_t REPEATING_SEQ_COUNT =
    sizeof(REPEATING_SEQ) / sizeof(REPEATING_SEQ[0]);
constexpr double REPEATING_SEQ_PERIOD_S =
    REPEATING_SEQ[REPEATING_SEQ_COUNT - 1].timeSec;

double evaluateRepeatingSequence(double tSec) {
  double tWrapped = fmod(tSec, REPEATING_SEQ_PERIOD_S);
  if (tWrapped < 0.0) {
    tWrapped += REPEATING_SEQ_PERIOD_S;
  }

  for (size_t i = 0; i + 1 < REPEATING_SEQ_COUNT; ++i) {
    const SeqPoint& p0 = REPEATING_SEQ[i];
    const SeqPoint& p1 = REPEATING_SEQ[i + 1];
    if (tWrapped <= p1.timeSec) {
      const double dt = p1.timeSec - p0.timeSec;
      if (dt <= 0.0) {
        return p1.angleDeg;
      }
      const double alpha = (tWrapped - p0.timeSec) / dt;
      return p0.angleDeg + alpha * (p1.angleDeg - p0.angleDeg);
    }
  }
  return REPEATING_SEQ[0].angleDeg;
}

bool parseStrictDouble(const char* str, double& outVal) {
  if (str == nullptr) {
    return false;
  }
  while (*str != '\0' && isspace(static_cast<unsigned char>(*str))) {
    ++str;
  }
  if (*str == '\0') {
    return false;
  }
  char* endPtr = nullptr;
  const double val = strtod(str, &endPtr);
  if (endPtr == str || !isfinite(val)) {
    return false;
  }
  while (*endPtr != '\0' && isspace(static_cast<unsigned char>(*endPtr))) {
    ++endPtr;
  }
  if (*endPtr != '\0') {
    return false;
  }
  outVal = val;
  return true;
}

void publishMessage(const char* msg, bool printStatusAfter) {
  char localBuf[128];
  snprintf(localBuf, sizeof(localBuf), "%s", msg);

  portENTER_CRITICAL(&valueMux);
  memcpy(pendingMsg, localBuf, sizeof(pendingMsg));
  pendingPrintMsg = true;
  if (printStatusAfter) {
    pendingPrintStatus = true;
  }
  portEXIT_CRITICAL(&valueMux);
}

void setReferenceAndPublish(double rawVal) {
  double clamped = rawVal;
  bool wasClamped = false;
  if (clamped < MIN_REF_DEG) {
    clamped = MIN_REF_DEG;
    wasClamped = true;
  } else if (clamped > MAX_REF_DEG) {
    clamped = MAX_REF_DEG;
    wasClamped = true;
  }

  char localBuf[128];
  if (wasClamped) {
    snprintf(localBuf, sizeof(localBuf),
             "[!] Referencia recortada al rango seguro [0..178]: %.1f deg", clamped);
  } else {
    snprintf(localBuf, sizeof(localBuf), "Referencia objetivo: %.1f deg", clamped);
  }

  portENTER_CRITICAL(&valueMux);
  cmdState.targetRefDeg = clamped;
  memcpy(pendingMsg, localBuf, sizeof(pendingMsg));
  pendingPrintMsg = true;
  pendingPrintStatus = true;
  portEXIT_CRITICAL(&valueMux);
}

void setRampRateAndPublish(double rawRate) {
  double clamped = rawRate;
  if (clamped < MIN_RAMP_RATE_DEG_S) clamped = MIN_RAMP_RATE_DEG_S;
  if (clamped > MAX_RAMP_RATE_DEG_S) clamped = MAX_RAMP_RATE_DEG_S;

  char localBuf[128];
  snprintf(localBuf, sizeof(localBuf),
           "Modo RAMPA activo (velocidad = %.1f deg/s)", clamped);

  portENTER_CRITICAL(&valueMux);
  cmdState.trajMode = TRAJ_RAMP;
  cmdState.rampRateDegPerSec = clamped;
  memcpy(pendingMsg, localBuf, sizeof(pendingMsg));
  pendingPrintMsg = true;
  pendingPrintStatus = true;
  portEXIT_CRITICAL(&valueMux);
}

void processCommandLine(char* line) {
  // Recortar espacios al inicio y al final
  while (*line != '\0' && isspace(static_cast<unsigned char>(*line))) {
    ++line;
  }
  size_t len = strlen(line);
  while (len > 0 && isspace(static_cast<unsigned char>(line[len - 1]))) {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  char lower[64];
  const size_t copyLen = (len < sizeof(lower) - 1) ? len : (sizeof(lower) - 1);
  for (size_t i = 0; i < copyLen; ++i) {
    lower[i] = static_cast<char>(tolower(static_cast<unsigned char>(line[i])));
  }
  lower[copyLen] = '\0';

  if (strcmp(lower, "0") == 0 || strcmp(lower, "s") == 0 ||
      strcmp(lower, "stop") == 0 || strcmp(lower, "parar") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 0;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Motor DETENIDO (Standby).", true);
    return;
  }

  if (strcmp(lower, "1") == 0 || strcmp(lower, "pid") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 1;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Controlador activo: [1] PID (Kp=98, Ki=150, Kd=14.5, N=150)", true);
    return;
  }

  if (strcmp(lower, "2") == 0 || strcmp(lower, "pi+d") == 0 ||
      strcmp(lower, "pi_d") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 2;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Controlador activo: [2] PI+D (Equilibrado-172)", true);
    return;
  }

  if (strcmp(lower, "2a") == 0 || strcmp(lower, "2 a") == 0 ||
      strcmp(lower, "pi+da") == 0 || strcmp(lower, "pi_da") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 6;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Controlador activo: [2a] PI+D Opcion A (Kp=18, Ki=180, Kd=8, N=80)", true);
    return;
  }

  if (strcmp(lower, "3") == 0 || strcmp(lower, "hinf") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 3;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Controlador activo: [3] H-infinito", true);
    return;
  }

  if (strcmp(lower, "3s") == 0 || strcmp(lower, "seco") == 0 ||
      strcmp(lower, "hinf_seco") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 10;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Modo activo: [3s] H-infinito EN SECO (motor apagado)", true);
    return;
  }

  if (strcmp(lower, "mrac adapt on") == 0 || strcmp(lower, "ma on") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.mracAdaptationEnabled = true;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("MRAC: adaptacion ON", true);
    return;
  }

  if (strcmp(lower, "mrac adapt off") == 0 || strcmp(lower, "ma off") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.mracAdaptationEnabled = false;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("MRAC: adaptacion OFF (ganancias congeladas)", true);
    return;
  }

  if (strncmp(lower, "mrac scale ", 11) == 0 || strncmp(lower, "mg ", 3) == 0) {
    const char* arg = (strncmp(lower, "mg ", 3) == 0) ? (lower + 3) : (lower + 11);
    double scale = 0.0;
    if (!parseStrictDouble(arg, scale) || scale < 0.0 || scale > 1.0) {
      publishMessage("Uso: mrac scale <0.0..1.0> (ej: mrac scale 0.05)", false);
      return;
    }
    portENTER_CRITICAL(&valueMux);
    cmdState.mracGammaScale = scale;
    portEXIT_CRITICAL(&valueMux);
    char msg[128];
    snprintf(msg, sizeof(msg), "MRAC: escala Gamma = %.4f", scale);
    publishMessage(msg, true);
    return;
  }

  if (strcmp(lower, "4") == 0 || strcmp(lower, "mrac") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 4;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Controlador activo: [4] MRAC directo (AS5600 + BMI160)", true);
    return;
  }

  if (strcmp(lower, "4s") == 0 || strcmp(lower, "mrac_seco") == 0 ||
      strcmp(lower, "mrac seco") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 9;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Modo activo: [4s] MRAC EN SECO (motor apagado, validar modelo/sensores)", true);
    return;
  }

  if (strcmp(lower, "5") == 0 || strcmp(lower, "lqimrac") == 0 ||
      strcmp(lower, "lqi_mrac") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 5;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Controlador activo: [5] LQI-MRAC (AS5600 + BMI160)", true);
    return;
  }

  if (strcmp(lower, "5s") == 0 || strcmp(lower, "lqimrac_seco") == 0 ||
      strcmp(lower, "lqimrac seco") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.controllerId = 11;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Modo activo: [5s] LQI-MRAC EN SECO (motor apagado)", true);
    return;
  }

  if (strcmp(lower, "e") == 0 || strcmp(lower, "escalon") == 0 ||
      strcmp(lower, "step") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.trajMode = TRAJ_STEP;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Modo de trayectoria: ESCALON", true);
    return;
  }

  if (strcmp(lower, "t") == 0 || strcmp(lower, "rampa") == 0 ||
      strcmp(lower, "ramp") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.trajMode = TRAJ_RAMP;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Modo de trayectoria: RAMPA", true);
    return;
  }

  if (strcmp(lower, "q") == 0 || strcmp(lower, "seq") == 0 ||
      strcmp(lower, "secuencia") == 0 || strcmp(lower, "rep") == 0 ||
      strcmp(lower, "repeating") == 0) {
    portENTER_CRITICAL(&valueMux);
    cmdState.trajMode = TRAJ_REPEATING;
    portEXIT_CRITICAL(&valueMux);
    publishMessage("Modo de trayectoria: SECUENCIA REPETITIVA (24s, 30..90 deg)", true);
    return;
  }

  if (strncmp(lower, "t ", 2) == 0 || strncmp(lower, "rampa ", 6) == 0 ||
      strncmp(lower, "ramp ", 5) == 0 ||
      (lower[0] == 't' && (isdigit(static_cast<unsigned char>(lower[1])) || lower[1] == '.'))) {
    const char* arg = lower + 1;
    if (strncmp(lower, "rampa ", 6) == 0) arg = lower + 6;
    else if (strncmp(lower, "ramp ", 5) == 0) arg = lower + 5;
    double rate = 0.0;
    if (parseStrictDouble(arg, rate)) {
      setRampRateAndPublish(rate);
      return;
    }
  }

  if (strncmp(lower, "v ", 2) == 0 ||
      (lower[0] == 'v' && (isdigit(static_cast<unsigned char>(lower[1])) || lower[1] == '.'))) {
    double rate = 0.0;
    if (parseStrictDouble(lower + 1, rate)) {
      setRampRateAndPublish(rate);
      return;
    }
  }

  if (strncmp(lower, "r ", 2) == 0 || strncmp(lower, "ref ", 4) == 0 ||
      (lower[0] == 'r' &&
       (isdigit(static_cast<unsigned char>(lower[1])) || lower[1] == '-' || lower[1] == '+'))) {
    const char* arg = (strncmp(lower, "ref ", 4) == 0) ? (lower + 4) : (lower + 1);
    double refVal = 0.0;
    if (parseStrictDouble(arg, refVal)) {
      setReferenceAndPublish(refVal);
      return;
    }
  }

  if (strcmp(lower, "g") == 0 || strcmp(lower, "graficas") == 0 ||
      strcmp(lower, "teleplot") == 0) {
    bool enabled = false;
    portENTER_CRITICAL(&valueMux);
    cmdState.teleplotEnabled = !cmdState.teleplotEnabled;
    enabled = cmdState.teleplotEnabled;
    portEXIT_CRITICAL(&valueMux);
    publishMessage(enabled ? "Graficas Teleplot: ON" : "Graficas Teleplot: OFF", true);
    return;
  }

  if (strcmp(lower, "a") == 0 || strcmp(lower, "aw") == 0 ||
      strcmp(lower, "antiwindup") == 0) {
    bool enabled = false;
    portENTER_CRITICAL(&valueMux);
    cmdState.antiWindupEnabled = !cmdState.antiWindupEnabled;
    enabled = cmdState.antiWindupEnabled;
    portEXIT_CRITICAL(&valueMux);
    publishMessage(enabled ? "Anti-windup: ON" : "Anti-windup: OFF", true);
    return;
  }

  if (strcmp(lower, "b") == 0 || strcmp(lower, "bmi") == 0 ||
      strcmp(lower, "bmi on") == 0 || strcmp(lower, "bmi off") == 0) {
    bool enabled = false;
    portENTER_CRITICAL(&valueMux);
    if (strcmp(lower, "bmi on") == 0) {
      cmdState.pi_dUseBmi = true;
    } else if (strcmp(lower, "bmi off") == 0) {
      cmdState.pi_dUseBmi = false;
    } else {
      cmdState.pi_dUseBmi = !cmdState.pi_dUseBmi;
    }
    enabled = cmdState.pi_dUseBmi;
    portEXIT_CRITICAL(&valueMux);
    publishMessage(
        enabled ? "PI+D derivada: BMI160 (ON)" : "PI+D derivada: AS5600 (OFF)",
        true);
    return;
  }

  if (strcmp(lower, "m") == 0 || strcmp(lower, "menu") == 0 ||
      strcmp(lower, "?") == 0 || strcmp(lower, "h") == 0 ||
      strcmp(lower, "help") == 0) {
    portENTER_CRITICAL(&valueMux);
    pendingPrintMenu = true;
    pendingPrintStatus = true;
    portEXIT_CRITICAL(&valueMux);
    return;
  }

  // Numero directo -> interpretar como referencia en grados (0..4 se capturan arriba como controlador)
  double directAngle = 0.0;
  if (parseStrictDouble(lower, directAngle)) {
    setReferenceAndPublish(directAngle);
    return;
  }

  publishMessage("[?] Comando no reconocido. Escribe 'm' para ver el menu.", false);
}

void serialReaderTask(void*) {
  char lineBuf[64];
  size_t len = 0;

  for (;;) {
    while (serialPort != nullptr && serialPort->available() > 0) {
      const char c = static_cast<char>(serialPort->read());

      if (c == '\n' || c == '\r') {
        if (len > 0) {
          lineBuf[len] = '\0';
          processCommandLine(lineBuf);
          len = 0;
        }
      } else if (c == '\b' || c == 0x7F) {
        if (len > 0) {
          --len;
        }
      } else if (len < sizeof(lineBuf) - 1) {
        lineBuf[len++] = c;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

const char* controllerName(int id) {
  switch (id) {
    case 1:
      return "1: PID (98/150/14.5)";
    case 2:
      return "2: PI+D (Equilibrado-172)";
    case 6:
      return "2a: PI+D (Opcion A)";
    case 3:
      return "3: H-infinito";


    case 4:
      return "4: MRAC";
    case 5:
      return "5: LQI-MRAC";
    case 9:
      return "4s: LQR-MRAC EN SECO";
    case 10:
      return "3s: H-inf EN SECO";
    case 11:
      return "5s: LQI-MRAC EN SECO";
    default:
      return "0: Detenido";
  }
}

const char* trajectoryModeName(TrajectoryMode mode) {
  switch (mode) {
    case TRAJ_STEP:
      return "ESCALON";
    case TRAJ_RAMP:
      return "RAMPA";
    case TRAJ_REPEATING:
      return "SECUENCIA";
    default:
      return "DESCONOCIDO";
  }
}
}  // namespace

void serial_reader_begin(HardwareSerial& serial, uint32_t baud) {
  if (taskStarted) {
    return;
  }

  serialPort = &serial;
  serialPort->setTxBufferSize(1024);
  serialPort->begin(baud);

  taskStarted = xTaskCreatePinnedToCore(
                    serialReaderTask,
                    "serial_reader",
                    3072,
                    nullptr,
                    1,
                    nullptr,
                    0) == pdPASS;
}

SystemCommandState serial_reader_get_state() {
  portENTER_CRITICAL(&valueMux);
  const SystemCommandState copy = cmdState;
  portEXIT_CRITICAL(&valueMux);
  return copy;
}

void serial_reader_print_menu() {
  if (serialPort == nullptr) return;
  serialPort->println(F("\n================ MENU AEROPENDULO ================"));
  serialPort->println(F("  [Controladores]"));
  serialPort->println(F("    0 / s       -> Detener motor (Standby)"));
  serialPort->println(F("    1           -> Activar PID (Kp=98, Ki=150, Kd=14.5, N=150)"));
  serialPort->println(F("    2           -> Activar PI+D (Equilibrado-172)"));
  serialPort->println(F("    2a          -> Activar PI+D Opcion A (Kp=18, Ki=180, Kd=8, N=80)"));
  serialPort->println(F("    3 / hinf    -> Activar H-infinito (AS5600 + BMI160)"));
  serialPort->println(F("    3s / seco   -> H-infinito EN SECO (motor apagado)"));
  serialPort->println(F("    4 / mrac    -> Activar MRAC directo (AS5600 + BMI160)"));
  serialPort->println(F("    4s          -> MRAC EN SECO (motor apagado, validar modelo/sensores)"));
  serialPort->println(F("    5 / lqimrac  -> Activar LQI-MRAC"));
  serialPort->println(F("    5s           -> LQI-MRAC EN SECO (motor apagado)"));
  serialPort->println(F("    ma on/off    -> Activar/congelar adaptacion (MRAC 4 y LQI-MRAC 5)"));
  serialPort->println(F("    mrac scale X -> Escala Gamma compartida [0..1] (ej: mrac scale 0.01)"));
  serialPort->println(F("  [Referencia y Trayectoria]"));
  serialPort->println(F("    r <grados>  -> Cambiar referencia [0..178] (ej: r 90)"));
  serialPort->println(F("    <grados>    -> Atajo rapido para ref >= 5 (ej: 60, 120)"));
  serialPort->println(F("    e           -> Modo Escalon"));
  serialPort->println(F("    t [vel]     -> Modo Rampa [opcional deg/s] (ej: t 10)"));
  serialPort->println(F("    q / seq     -> Modo Secuencia Repetitiva (24s, 30..90 deg)"));
  serialPort->println(F("    v <vel>     -> Cambiar velocidad de rampa [deg/s]"));
  serialPort->println(F("  [Visualizacion y Opciones]"));
  serialPort->println(F("    a / aw      -> Alternar anti-windup (ON/OFF)"));
  serialPort->println(F("    b / bmi     -> Alternar derivada BMI160 en PI+D (ON/OFF)"));
  serialPort->println(F("    g           -> Alternar graficas Teleplot (ON/OFF)"));
  serialPort->println(F("    m / ?       -> Mostrar este menu y estado actual"));
  serialPort->println(F("=================================================="));
  serial_reader_print_status();
}


void serial_reader_print_status() {
  if (serialPort == nullptr) return;

  const SystemCommandState st = serial_reader_get_state();

  serialPort->printf(
      "[Estado] Ctrl: %s | Ref: %.1f deg | Trayectoria: %s (%.1f deg/s) | AW: %s | PI+D BMI: %s | Teleplot: %s | MRAC adapt: %s | Gamma: %.3f\r\n",

      controllerName(st.controllerId),
      st.targetRefDeg,

      trajectoryModeName(st.trajMode),
      st.rampRateDegPerSec,

      st.antiWindupEnabled ? "ON" : "OFF",
      st.pi_dUseBmi ? "ON" : "OFF",
      st.teleplotEnabled ? "ON" : "OFF",

      // Argumentos que faltaban:
      st.mracAdaptationEnabled ? "ON" : "OFF",
      st.mracGammaScale
  );
}


void serial_reader_process_events() {
  bool showMenu = false;
  bool showStatus = false;
  bool showMsg = false;
  char msgCopy[128] = "";

  portENTER_CRITICAL(&valueMux);
  if (pendingPrintMsg) {
    memcpy(msgCopy, pendingMsg, sizeof(msgCopy));
    pendingPrintMsg = false;
    showMsg = true;
  }
  if (pendingPrintMenu) {
    pendingPrintMenu = false;
    showMenu = true;
  }
  if (pendingPrintStatus) {
    pendingPrintStatus = false;
    showStatus = true;
  }
  portEXIT_CRITICAL(&valueMux);

  if (showMsg && serialPort != nullptr) {
    serialPort->println(msgCopy);
  }
  if (showMenu) {
    serial_reader_print_menu();
  } else if (showStatus) {
    serial_reader_print_status();
  }
}

void serial_reader_force_stop(const char* reason) {
  portENTER_CRITICAL(&valueMux);
  cmdState.controllerId = 0;
  portEXIT_CRITICAL(&valueMux);
  publishMessage(reason, true);
}

void trajectory_sync_to_angle(double currentAngleDeg) {
  currentRefDeg = constrain(currentAngleDeg, MIN_REF_DEG, MAX_REF_DEG);
  seqElapsedSec = 0.0;
  seqLeadingIn = true;
}

double trajectory_update(double dtSec, double currentAngleDeg) {
  (void)currentAngleDeg;
  const SystemCommandState st = serial_reader_get_state();
  const double safeDt = (dtSec > 0.0) ? dtSec : 0.0;

  if (st.trajMode == TRAJ_STEP) {
    currentRefDeg = st.targetRefDeg;
  } else if (st.trajMode == TRAJ_REPEATING) {
    if (seqLeadingIn) {
      const double startDeg = REPEATING_SEQ[0].angleDeg;
      const double step = st.rampRateDegPerSec * safeDt;
      if (fabs(startDeg - currentRefDeg) <= step) {
        currentRefDeg = startDeg;
        seqLeadingIn = false;
        seqElapsedSec = 0.0;
      } else if (currentRefDeg < startDeg) {
        currentRefDeg += step;
      } else {
        currentRefDeg -= step;
      }
    } else {
      seqElapsedSec += safeDt;
      if (seqElapsedSec >= REPEATING_SEQ_PERIOD_S) {
        seqElapsedSec = fmod(seqElapsedSec, REPEATING_SEQ_PERIOD_S);
      }
      currentRefDeg = evaluateRepeatingSequence(seqElapsedSec);
    }
  } else {
    const double step = st.rampRateDegPerSec * safeDt;
    if (currentRefDeg < st.targetRefDeg) {
      currentRefDeg += step;
      if (currentRefDeg > st.targetRefDeg) {
        currentRefDeg = st.targetRefDeg;
      }
    } else if (currentRefDeg > st.targetRefDeg) {
      currentRefDeg -= step;
      if (currentRefDeg < st.targetRefDeg) {
        currentRefDeg = st.targetRefDeg;
      }
    }
  }

  return currentRefDeg * ANG_TO_DEG;
}
