/*
  ============================================================
  ESP32 + 2x IR2110 - SPWM DIAGONAL / CLAMPED PARA PUENTE H

  Pines respetados:
    GPIO26 -> HIN_L
    GPIO27 -> LIN_L
    GPIO22 -> HIN_R
    GPIO23 -> LIN_R
    GPIO14 -> SD compartido

  Salida:
    Vout = OUT_L - OUT_R

  Modo A, recomendado para depurar:
    Semiciclo positivo:
      OUT_L = PWM senoidal
      OUT_R = low-side fijo, nodo cerca de GND

    Semiciclo negativo:
      OUT_L = low-side fijo, nodo cerca de GND
      OUT_R = PWM senoidal

  Comandos:
    E       habilitar
    D       apagar
    A       SPWM AC diagonal
    P       media onda positiva
    N       media onda negativa
    X       prueba DC positiva: OUT_L PWM, OUT_R bajo
    Y       prueba DC negativa: OUT_L bajo, OUT_R PWM
    H60     frecuencia senoidal 60 Hz
    M20     modulacion 20 %
    C5000   carrier PWM 5 kHz para depurar mas facil
    C20000  carrier PWM 20 kHz
    T220    deadtime ticks
    Z1.5    zona muerta cruce cero %
    S       estado
    ?       ayuda

  Primera prueba recomendada:
    D
    C5000
    A
    H60
    M20
    T220
    Z1.5
    E

  Osciloscopio:
    CH1 -> FILT_A despues del inductor izquierdo
    CH2 -> FILT_B despues del inductor derecho
    GND ambos -> negativo del bus DC
    MATH = CH1 - CH2
  ============================================================
*/

#include <Arduino.h>
#include "driver/mcpwm.h"
#include <math.h>

// ============================================================
// PINES
// ============================================================

#define PIN_HIN_L 26
#define PIN_LIN_L 27

#define PIN_HIN_R 22
#define PIN_LIN_R 23

#define PIN_SD    14

// ============================================================
// CONFIG
// ============================================================

uint32_t pwmFreqHz = 5000;       // inicia en 5 kHz para depurar mas facil
uint32_t updateUs  = 200;        // 1 / 5 kHz = 200 us

float waveFreqHz = 60.0f;
float modulation = 0.20f;

uint32_t deadtimeTicks = 220;    // aprox 2.75 us si tick=12.5 ns

// Duty minimo activo para que el bootstrap tenga margen.
// En modo diagonal, 0% significa high-side apagado y low-side fijo encendido.
const float DUTY_MIN_ACTIVE = 3.0f;
const float DUTY_MAX_ACTIVE = 85.0f;

float zeroDeadband = 0.015f;     // 1.5%

const float MOD_MIN = 0.05f;
const float MOD_MAX = 0.75f;

const float FREQ_MIN_HZ = 1.0f;
const float FREQ_MAX_HZ = 120.0f;

const uint32_t CARRIER_MIN = 1000;
const uint32_t CARRIER_MAX = 20000;

const uint32_t DT_MIN = 40;
const uint32_t DT_MAX = 500;

// ============================================================
// ESTADOS
// ============================================================

enum Mode {
  MODE_AC_DIAGONAL = 0,
  MODE_POS_HALF    = 1,
  MODE_NEG_HALF    = 2,
  MODE_TEST_POS_DC = 3,
  MODE_TEST_NEG_DC = 4
};

Mode mode = MODE_AC_DIAGONAL;

bool enabled = false;

float phaseRad = 0.0f;
uint32_t nextUpdateUs = 0;
unsigned long lastPrintMs = 0;

// ============================================================
// UTILIDADES
// ============================================================

float clampf_local(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

const char* modeName(Mode m) {
  switch (m) {
    case MODE_AC_DIAGONAL: return "SPWM_AC_DIAGONAL";
    case MODE_POS_HALF:    return "MEDIA_ONDA_POS";
    case MODE_NEG_HALF:    return "MEDIA_ONDA_NEG";
    case MODE_TEST_POS_DC: return "TEST_POS_DC";
    case MODE_TEST_NEG_DC: return "TEST_NEG_DC";
    default:               return "UNKNOWN";
  }
}

float deadtimeUsApprox() {
  return deadtimeTicks * 0.0125f;
}

void updateDerivedTiming() {
  updateUs = 1000000UL / pwmFreqHz;
}

void advancePhase() {
  phaseRad += 2.0f * PI * waveFreqHz / (float)pwmFreqHz;
  if (phaseRad >= 2.0f * PI) {
    phaseRad -= 2.0f * PI;
  }
}

// ============================================================
// MCPWM
// Timer 0 -> pierna izquierda
//   MCPWM0A GPIO26 HIN_L
//   MCPWM0B GPIO27 LIN_L
// Timer 1 -> pierna derecha
//   MCPWM1A GPIO22 HIN_R
//   MCPWM1B GPIO23 LIN_R
//
// En modo complementario:
//   duty A = 0%  => high-side OFF, low-side ON.
//   duty A > 0%  => high-side PWM, low-side complementario.
// ============================================================

void setDutyLeft(float duty) {
  duty = clampf_local(duty, 0.0f, DUTY_MAX_ACTIVE);

  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, duty);
  mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
}

void setDutyRight(float duty) {
  duty = clampf_local(duty, 0.0f, DUTY_MAX_ACTIVE);

  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, duty);
  mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
}

void setBothDuties(float dutyL, float dutyR) {
  setDutyLeft(dutyL);
  setDutyRight(dutyR);
}

void safeZero() {
  // Ambos nodos cerca de GND por low-side.
  setBothDuties(0.0f, 0.0f);
}

void applyDeadtimeBoth() {
  mcpwm_deadtime_enable(
    MCPWM_UNIT_0,
    MCPWM_TIMER_0,
    MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
    deadtimeTicks,
    deadtimeTicks
  );

  mcpwm_deadtime_enable(
    MCPWM_UNIT_0,
    MCPWM_TIMER_1,
    MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
    deadtimeTicks,
    deadtimeTicks
  );
}

void setupMCPWM() {
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, PIN_HIN_L);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, PIN_LIN_L);

  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, PIN_HIN_R);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1B, PIN_LIN_R);

  mcpwm_config_t cfg;
  cfg.frequency = pwmFreqHz;
  cfg.cmpr_a = 0.0f;
  cfg.cmpr_b = 0.0f;
  cfg.counter_mode = MCPWM_UP_COUNTER;
  cfg.duty_mode = MCPWM_DUTY_MODE_0;

  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &cfg);
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_1, &cfg);

  applyDeadtimeBoth();
  safeZero();
}

void updateCarrier(uint32_t freq) {
  freq = constrain(freq, CARRIER_MIN, CARRIER_MAX);

  bool wasEnabled = enabled;

  enabled = false;
  safeZero();
  digitalWrite(PIN_SD, HIGH);
  delay(20);

  pwmFreqHz = freq;
  updateDerivedTiming();

  mcpwm_set_frequency(MCPWM_UNIT_0, MCPWM_TIMER_0, pwmFreqHz);
  mcpwm_set_frequency(MCPWM_UNIT_0, MCPWM_TIMER_1, pwmFreqHz);
  applyDeadtimeBoth();
  safeZero();

  phaseRad = 0.0f;
  nextUpdateUs = micros();

  if (wasEnabled) {
    digitalWrite(PIN_SD, LOW);
    delay(10);
    enabled = true;
  }

  Serial.print("Carrier PWM = ");
  Serial.print(pwmFreqHz);
  Serial.println(" Hz");
}

// ============================================================
// CONTROL
// ============================================================

float activeDutyFromMagnitude(float mag) {
  mag = clampf_local(mag, 0.0f, 1.0f);

  float duty = DUTY_MIN_ACTIVE +
               (DUTY_MAX_ACTIVE - DUTY_MIN_ACTIVE) *
               modulation *
               mag;

  return clampf_local(duty, DUTY_MIN_ACTIVE, DUTY_MAX_ACTIVE);
}

void enableBridge() {
  phaseRad = 0.0f;
  nextUpdateUs = micros();

  safeZero();
  delay(20);

  digitalWrite(PIN_SD, LOW);       // LOW = habilitado en tu circuito
  delay(20);

  enabled = true;

  Serial.println();
  Serial.println("Puente habilitado.");
  Serial.print("Modo: ");
  Serial.println(modeName(mode));
}

void disableBridge() {
  enabled = false;
  safeZero();
  digitalWrite(PIN_SD, HIGH);      // HIGH = apagado

  Serial.println();
  Serial.println("Puente apagado.");
}

void updateWave() {
  if (!enabled) return;

  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextUpdateUs) < 0) return;
  nextUpdateUs += updateUs;

  float s = sinf(phaseRad);
  float duty = activeDutyFromMagnitude(fabsf(s));

  float dutyL = 0.0f;
  float dutyR = 0.0f;

  if (mode == MODE_AC_DIAGONAL) {
    if (s > zeroDeadband) {
      // Positivo: OUT_L PWM, OUT_R bajo.
      dutyL = duty;
      dutyR = 0.0f;
    } else if (s < -zeroDeadband) {
      // Negativo: OUT_L bajo, OUT_R PWM.
      dutyL = 0.0f;
      dutyR = duty;
    } else {
      // Cruce por cero: ambos abajo.
      dutyL = 0.0f;
      dutyR = 0.0f;
    }
  }

  else if (mode == MODE_POS_HALF) {
    if (s > zeroDeadband) {
      dutyL = duty;
      dutyR = 0.0f;
    } else {
      dutyL = 0.0f;
      dutyR = 0.0f;
    }
  }

  else if (mode == MODE_NEG_HALF) {
    if (s > zeroDeadband) {
      dutyL = 0.0f;
      dutyR = duty;
    } else {
      dutyL = 0.0f;
      dutyR = 0.0f;
    }
  }

  else if (mode == MODE_TEST_POS_DC) {
    // Prueba fija: MATH debe ser positivo.
    dutyL = 30.0f;
    dutyR = 0.0f;
  }

  else if (mode == MODE_TEST_NEG_DC) {
    // Prueba fija: MATH debe ser negativo.
    dutyL = 0.0f;
    dutyR = 30.0f;
  }

  setBothDuties(dutyL, dutyR);
  advancePhase();
}

// ============================================================
// SETTERS
// ============================================================

void setMode(Mode m) {
  mode = m;
  phaseRad = 0.0f;
  nextUpdateUs = micros();

  safeZero();

  Serial.print("Modo = ");
  Serial.println(modeName(mode));
}

void setSineFreq(float f) {
  if (f < FREQ_MIN_HZ || f > FREQ_MAX_HZ) {
    Serial.println("Frecuencia fuera de rango. Usa H1 a H120.");
    return;
  }

  waveFreqHz = f;
  phaseRad = 0.0f;
  nextUpdateUs = micros();

  Serial.print("Frecuencia senoidal = ");
  Serial.print(waveFreqHz, 3);
  Serial.println(" Hz");
}

void setModPercent(float percent) {
  float m = percent / 100.0f;

  if (m < MOD_MIN || m > MOD_MAX) {
    Serial.println("Modulacion fuera de rango. Usa M5 a M75.");
    return;
  }

  modulation = m;

  Serial.print("Modulacion = ");
  Serial.print(modulation * 100.0f, 1);
  Serial.println(" %");
}

void setDeadtime(uint32_t ticks) {
  if (ticks < DT_MIN || ticks > DT_MAX) {
    Serial.println("Deadtime fuera de rango. Usa T40 a T500.");
    return;
  }

  bool wasEnabled = enabled;

  enabled = false;
  safeZero();
  digitalWrite(PIN_SD, HIGH);
  delay(20);

  deadtimeTicks = ticks;
  applyDeadtimeBoth();
  safeZero();

  if (wasEnabled) {
    digitalWrite(PIN_SD, LOW);
    delay(10);
    enabled = true;
  }

  Serial.print("Deadtime = ");
  Serial.print(deadtimeTicks);
  Serial.print(" ticks aprox ");
  Serial.print(deadtimeUsApprox(), 3);
  Serial.println(" us");
}

void setZeroDeadband(float percent) {
  float z = percent / 100.0f;

  if (z < 0.001f || z > 0.10f) {
    Serial.println("Deadband fuera de rango. Usa Z0.1 a Z10.");
    return;
  }

  zeroDeadband = z;

  Serial.print("Zero deadband = ");
  Serial.print(zeroDeadband * 100.0f, 2);
  Serial.println(" %");
}

// ============================================================
// SERIAL
// ============================================================

void printHelp() {
  Serial.println();
  Serial.println("=== SPWM DIAGONAL / CLAMPED 2x IR2110 ===");
  Serial.println("E       -> habilitar");
  Serial.println("D       -> apagar");
  Serial.println("A       -> SPWM AC diagonal");
  Serial.println("P       -> media onda positiva");
  Serial.println("N       -> media onda negativa");
  Serial.println("X       -> prueba DC positiva, OUT_L PWM y OUT_R bajo");
  Serial.println("Y       -> prueba DC negativa, OUT_L bajo y OUT_R PWM");
  Serial.println("H60     -> frecuencia senoidal 60 Hz");
  Serial.println("M20     -> modulacion 20%");
  Serial.println("C5000   -> carrier 5 kHz");
  Serial.println("C20000  -> carrier 20 kHz");
  Serial.println("T220    -> deadtime ticks");
  Serial.println("Z1.5    -> deadband cruce cero");
  Serial.println("S       -> estado");
  Serial.println("?       -> ayuda");
  Serial.println();
  Serial.println("Primera prueba:");
  Serial.println("D, C5000, A, H60, M20, T220, Z1.5, E");
  Serial.println();
}

void printStatus() {
  Serial.println();
  Serial.println("========== ESTADO ==========");
  Serial.print("Estado: ");
  Serial.println(enabled ? "ON" : "OFF");

  Serial.print("Modo: ");
  Serial.println(modeName(mode));

  Serial.print("Carrier: ");
  Serial.print(pwmFreqHz);
  Serial.println(" Hz");

  Serial.print("Update: ");
  Serial.print(updateUs);
  Serial.println(" us");

  Serial.print("Frecuencia senoidal: ");
  Serial.print(waveFreqHz, 3);
  Serial.println(" Hz");

  Serial.print("Modulacion: ");
  Serial.print(modulation * 100.0f, 1);
  Serial.println(" %");

  Serial.print("Deadtime: ");
  Serial.print(deadtimeTicks);
  Serial.print(" ticks aprox ");
  Serial.print(deadtimeUsApprox(), 3);
  Serial.println(" us");

  Serial.print("Zero deadband: ");
  Serial.print(zeroDeadband * 100.0f, 2);
  Serial.println(" %");

  Serial.println("============================");
  Serial.println();
}

void handleSerial() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  char c = toupper(cmd.charAt(0));
  String arg = "";
  if (cmd.length() > 1) {
    arg = cmd.substring(1);
    arg.trim();
  }

  if (c == 'E') {
    enableBridge();
    return;
  }

  if (c == 'D') {
    disableBridge();
    return;
  }

  if (c == 'A') {
    setMode(MODE_AC_DIAGONAL);
    return;
  }

  if (c == 'P') {
    setMode(MODE_POS_HALF);
    return;
  }

  if (c == 'N') {
    setMode(MODE_NEG_HALF);
    return;
  }

  if (c == 'X') {
    setMode(MODE_TEST_POS_DC);
    return;
  }

  if (c == 'Y') {
    setMode(MODE_TEST_NEG_DC);
    return;
  }

  if (c == 'H') {
    setSineFreq(arg.toFloat());
    return;
  }

  if (c == 'M') {
    setModPercent(arg.toFloat());
    return;
  }

  if (c == 'C') {
    updateCarrier((uint32_t)arg.toInt());
    return;
  }

  if (c == 'T') {
    setDeadtime((uint32_t)arg.toInt());
    return;
  }

  if (c == 'Z') {
    setZeroDeadband(arg.toFloat());
    return;
  }

  if (c == 'S') {
    printStatus();
    return;
  }

  if (c == '?') {
    printHelp();
    return;
  }

  Serial.println("Comando no reconocido. Usa ? para ayuda.");
}

// ============================================================
// SETUP / LOOP
// ============================================================

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  delay(1000);

  pinMode(PIN_SD, OUTPUT);
  digitalWrite(PIN_SD, HIGH);

  updateDerivedTiming();
  setupMCPWM();
  safeZero();

  Serial.println();
  Serial.println("ESP32 + 2x IR2110 - SPWM diagonal/clamped");
  Serial.println("Inicia APAGADO.");
  printHelp();
  printStatus();
}

void loop() {
  handleSerial();
  updateWave();

  if (millis() - lastPrintMs >= 1000) {
    lastPrintMs = millis();

    Serial.print("Estado: ");
    Serial.print(enabled ? "ON" : "OFF");

    Serial.print(" | Modo=");
    Serial.print(modeName(mode));

    Serial.print(" | Carrier=");
    Serial.print(pwmFreqHz);

    Serial.print("Hz | fsine=");
    Serial.print(waveFreqHz, 1);

    Serial.print("Hz | M=");
    Serial.print(modulation * 100.0f, 0);

    Serial.print("% | DT=");
    Serial.println(deadtimeTicks);
  }
}