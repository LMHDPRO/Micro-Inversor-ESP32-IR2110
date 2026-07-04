#include <Arduino.h>
#include <math.h>

// ============================================================
// BOOST 23.5 V PROTEGIDO
// ESP32 DevKit + IR2110 + IRLZ44N
//
// GPIO25 -> LIN del IR2110
// GPIO34 -> ADC Vin
// GPIO35 -> ADC Vout
//
// Entrada prevista: 12 a 19 V
// Carga prevista: 680 ohm
// Inductor: 22 uH
// Frecuencia: 100 kHz
//
// Sin PI.
// Regulación incremental con histéresis.
// ============================================================


// ============================================================
// HARDWARE
// ============================================================

constexpr uint8_t PIN_PWM  = 25;
constexpr uint8_t PIN_VIN  = 34;
constexpr uint8_t PIN_VOUT = 35;


// ============================================================
// PARÁMETROS FIJOS DEL CONVERTIDOR
// ============================================================

constexpr float INDUCTANCE_H = 22.0e-6f;
constexpr float LOAD_OHMS = 680.0f;

constexpr uint32_t PWM_FREQUENCY = 100000;
constexpr uint8_t PWM_RESOLUTION = 9;

constexpr uint32_t PWM_MAX_RAW =
    (1UL << PWM_RESOLUTION) - 1UL;


// Eficiencia usada para calcular límites conservadores.
constexpr float ESTIMATED_EFFICIENCY = 0.80f;


// ============================================================
// CALIBRACIÓN ADC
// ============================================================

// Divisor 100 k / 10 k:
//
// Vreal = Vadc * 11
constexpr float DIVIDER_RATIO = 11.0f;

// Ajusta estos dos valores comparando contra multímetro.
//
// Ejemplo:
// ESP32 indica 22.80 V
// Multímetro indica 23.50 V
//
// factor = 23.50 / 22.80 = 1.0307
constexpr float VIN_CALIBRATION  = 1.0000f;
constexpr float VOUT_CALIBRATION = 1.0000f;


// ============================================================
// OBJETIVO Y BANDAS
// ============================================================

constexpr float TARGET_VOLTAGE = 23.50f;

// Banda normal de regulación.
constexpr float REGULATION_LOW  = 23.35f;
constexpr float REGULATION_HIGH = 23.60f;

// Pulse-skipping antes de la sobretensión.
constexpr float PULSE_SKIP_ON  = 23.75f;
constexpr float PULSE_SKIP_OFF = 23.25f;


// ============================================================
// PROTECCIÓN DE SOBREVOLTAJE
// ============================================================

// No modificables desde Python.
// Protecciones menos agresivas que la version original:
// 25.20 V filtrado = falla real.
// 26.60 V instantaneo confirmado = pico real repetido.
// 28.00 V duro = emergencia inmediata.
constexpr float VOUT_FILTERED_TRIP = 25.20f;
constexpr float VOUT_INSTANT_TRIP  = 26.60f;
constexpr float VOUT_HARD_TRIP     = 28.00f;

// Tiempo de gracia al encender. Solo evita la falla filtrada por arranque.
// La proteccion dura sigue activa siempre.
constexpr uint32_t STARTUP_BLANK_MS = 500;

// Debe bajar de este valor antes de limpiar la falla.
constexpr float VOUT_CLEAR_LEVEL = 24.50f;

// Confirmaciones para evitar disparos por ruido del ADC.
// CONTROL_PERIOD_US = 1000 us, entonces 15 cuentas son aprox. 15 ms.
constexpr uint8_t OVP_CONFIRMATION_COUNT = 15;
constexpr uint8_t INSTANT_OVP_CONFIRMATION_COUNT = 5;


// ============================================================
// PROTECCIÓN DE ENTRADA Y SENSOR
// ============================================================

constexpr float VIN_MINIMUM = 10.50f;
constexpr float VIN_MAXIMUM = 20.50f;

// Con PWM apagado, Vout debe cargarse aproximadamente
// hasta Vin a través del inductor y el diodo.
//
// Este margen ayuda a detectar GPIO35 desconectado.
constexpr float VOUT_SENSOR_MINIMUM_RATIO = 0.45f;


// ============================================================
// LÍMITES DE DUTY Y CORRIENTE
// ============================================================

// Límite absoluto incluso en modo manual.
constexpr float ABSOLUTE_MAXIMUM_DUTY = 30.0f;

// Límite calculado de corriente pico.
//
// No es una medición real; solamente limita el duty
// suponiendo que el inductor conserva 22 uH.
constexpr float ESTIMATED_PEAK_CURRENT_LIMIT = 1.05f;


// ============================================================
// CONTROL
// ============================================================

constexpr uint32_t CONTROL_PERIOD_US = 1000;
constexpr uint32_t VIN_PERIOD_US = 10000;
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;

// Subida lenta.
constexpr float DUTY_FAST_UP_STEP = 0.0040f;
constexpr float DUTY_FINE_UP_STEP = 0.0010f;

// Bajada mucho más rápida.
constexpr float DUTY_DOWN_STEP = 0.0200f;
constexpr float DUTY_EMERGENCY_DOWN_STEP = 0.0800f;

constexpr float VOUT_FILTER_ALPHA = 0.25f;
constexpr float VIN_FILTER_ALPHA = 0.15f;

// Derivativo amortiguado opcional.
// Se deja apagado por defecto para conservar el comportamiento funcional original.
// Cuando el boost vuelva a subir estable, puedes probar ENABLE_DAMPED_D = true.
constexpr bool ENABLE_DAMPED_D = false;
constexpr float DERIVATIVE_ALPHA = 0.08f;
constexpr float KD_RISE = 0.0060f;
constexpr float MAX_D_DAMPING_STEP = 0.060f;
constexpr float DERIVATIVE_START_VOLTAGE = 22.80f;

constexpr uint8_t ADC_SAMPLES = 4;


// ============================================================
// MODOS
// ============================================================

enum ControlMode
{
  MODE_AUTO,
  MODE_MANUAL
};

ControlMode controlMode = MODE_AUTO;


// ============================================================
// VARIABLES
// ============================================================

bool pwmEnabled = false;
bool pulseSkipping = false;
bool faultLatched = false;

// Este bypass solamente permite arrancar fuera del
// intervalo normal de Vin.
//
// No desactiva:
// - protección Vout
// - límite de duty
// - límite dinámico
// - comprobación del sensor Vout
bool bypassVinCheck = false;

String faultReason = "NONE";

float measuredVin = 0.0f;
float measuredVout = 0.0f;

float instantaneousVin = 0.0f;
float instantaneousVout = 0.0f;

float appliedDuty = 0.0f;
float manualRequestedDuty = 5.0f;

float dynamicDutyLimit = 5.0f;
float estimatedPeakCurrent = 0.0f;

float previousMeasuredVout = 0.0f;
float voutSlopeFiltered = 0.0f;

uint8_t overvoltageCounter = 0;
uint8_t instantOvervoltageCounter = 0;
uint8_t sensorFaultCounter = 0;

uint32_t lastControlUs = 0;
uint32_t lastVinUs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t pwmStartMs = 0;


// ============================================================
// SERIAL
// ============================================================

char serialBuffer[128];
size_t serialIndex = 0;


// ============================================================
// UTILIDADES
// ============================================================

float clampFloat(
  float value,
  float minimum,
  float maximum
)
{
  if (value < minimum) {
    return minimum;
  }

  if (value > maximum) {
    return maximum;
  }

  return value;
}


uint32_t dutyToRaw(float dutyPercent)
{
  dutyPercent = clampFloat(
    dutyPercent,
    0.0f,
    100.0f
  );

  return static_cast<uint32_t>(
    lroundf(
      dutyPercent *
      static_cast<float>(PWM_MAX_RAW) /
      100.0f
    )
  );
}


// ============================================================
// ADC
// ============================================================

float readScaledVoltage(
  uint8_t pin,
  float calibration
)
{
  uint32_t millivoltSum = 0;

  for (
    uint8_t sample = 0;
    sample < ADC_SAMPLES;
    sample++
  ) {
    millivoltSum += analogReadMilliVolts(pin);
  }

  const float averageMillivolts =
      static_cast<float>(millivoltSum) /
      static_cast<float>(ADC_SAMPLES);

  return (
    averageMillivolts /
    1000.0f
  ) * DIVIDER_RATIO * calibration;
}


// ============================================================
// ESTIMACIÓN DE DUTY DCM
// ============================================================

float estimateRequiredDcmDuty()
{
  if (measuredVin < 1.0f) {
    return 0.0f;
  }

  const float outputPower =
      TARGET_VOLTAGE *
      TARGET_VOLTAGE /
      LOAD_OHMS;

  const float estimatedInputPower =
      outputPower /
      ESTIMATED_EFFICIENCY;

  const float requiredPeakCurrent =
      sqrtf(
        2.0f *
        estimatedInputPower /
        (
          INDUCTANCE_H *
          static_cast<float>(PWM_FREQUENCY)
        )
      );

  const float duty =
      requiredPeakCurrent *
      INDUCTANCE_H *
      static_cast<float>(PWM_FREQUENCY) /
      measuredVin;

  return duty * 100.0f;
}


// ============================================================
// LÍMITE DE DUTY POR CORRIENTE PICO
// ============================================================

float calculateCurrentLimitedDuty()
{
  if (measuredVin < 1.0f) {
    return 5.0f;
  }

  const float duty =
      ESTIMATED_PEAK_CURRENT_LIMIT *
      INDUCTANCE_H *
      static_cast<float>(PWM_FREQUENCY) /
      measuredVin;

  return duty * 100.0f;
}


// ============================================================
// ACTUALIZAR LÍMITE DINÁMICO
// ============================================================

void updateDynamicDutyLimit()
{
  const float estimatedRequired =
      estimateRequiredDcmDuty();

  const float currentLimited =
      calculateCurrentLimitedDuty();

  // Pequeño margen sobre el duty estimado.
  float newLimit =
      estimatedRequired + 2.5f;

  if (newLimit > currentLimited) {
    newLimit = currentLimited;
  }

  dynamicDutyLimit = clampFloat(
    newLimit,
    3.0f,
    ABSOLUTE_MAXIMUM_DUTY
  );

  if (appliedDuty > dynamicDutyLimit) {
    appliedDuty = dynamicDutyLimit;
  }
}


// ============================================================
// CORRIENTE PICO ESTIMADA
// ============================================================

void updateEstimatedPeakCurrent()
{
  if (measuredVin < 0.1f) {
    estimatedPeakCurrent = 0.0f;
    return;
  }

  estimatedPeakCurrent =
      measuredVin *
      (appliedDuty / 100.0f) /
      (
        INDUCTANCE_H *
        static_cast<float>(PWM_FREQUENCY)
      );
}


// ============================================================
// APLICAR PWM
// ============================================================

void applyPWM()
{
  if (
    !pwmEnabled ||
    faultLatched ||
    pulseSkipping
  ) {
    ledcWrite(PIN_PWM, 0);
    return;
  }

  appliedDuty = clampFloat(
    appliedDuty,
    0.0f,
    dynamicDutyLimit
  );

  ledcWrite(
    PIN_PWM,
    dutyToRaw(appliedDuty)
  );
}


// ============================================================
// DISPARAR FALLA
// ============================================================

void tripFault(const char* reason)
{
  if (faultLatched) {
    return;
  }

  faultLatched = true;
  faultReason = reason;

  pwmEnabled = false;
  pulseSkipping = false;
  appliedDuty = 0.0f;

  ledcWrite(PIN_PWM, 0);

  Serial.printf(
    "FAULT:%s:VIN=%.3f:VOUT=%.3f:VOUT_INST=%.3f\n",
    reason,
    measuredVin,
    measuredVout,
    instantaneousVout
  );
}


// ============================================================
// APAGADO
// ============================================================

void disablePWM(const char* reason)
{
  pwmEnabled = false;
  pulseSkipping = false;
  appliedDuty = 0.0f;

  ledcWrite(PIN_PWM, 0);

  Serial.print("ACK:OFF");

  if (reason != nullptr) {
    Serial.print(":");
    Serial.print(reason);
  }

  Serial.println();
}


// ============================================================
// VALIDAR SENSOR VOUT
// ============================================================

bool outputSensorIsPlausible()
{
  if (measuredVin < 2.0f) {
    return false;
  }

  const float minimumExpected =
      measuredVin *
      VOUT_SENSOR_MINIMUM_RATIO;

  return measuredVout >= minimumExpected;
}


// ============================================================
// ENCENDIDO
// ============================================================

void enablePWM()
{
  if (faultLatched) {
    Serial.printf(
      "ERROR:FAULT_LATCHED:%s\n",
      faultReason.c_str()
    );
    return;
  }

  if (!outputSensorIsPlausible()) {
    Serial.printf(
      "ERROR:VOUT_SENSOR_IMPLAUSIBLE:"
      "VIN=%.3f:VOUT=%.3f\n",
      measuredVin,
      measuredVout
    );
    return;
  }

  if (!bypassVinCheck) {
    if (
      measuredVin < VIN_MINIMUM ||
      measuredVin > VIN_MAXIMUM
    ) {
      Serial.printf(
        "ERROR:VIN_RANGE:%.3f\n",
        measuredVin
      );
      return;
    }
  }

  if (
    instantaneousVout >= VOUT_HARD_TRIP ||
    measuredVout >= VOUT_FILTERED_TRIP
  ) {
    Serial.printf(
      "ERROR:VOUT_ALREADY_HIGH:%.3f\n",
      measuredVout
    );
    return;
  }

  updateDynamicDutyLimit();

  appliedDuty = 0.0f;
  overvoltageCounter = 0;
  instantOvervoltageCounter = 0;
  sensorFaultCounter = 0;
  pulseSkipping = false;
  pwmStartMs = millis();

  pwmEnabled = true;
  applyPWM();

  Serial.printf(
    "ACK:ON:MODE=%s:LIMIT=%.2f\n",
    controlMode == MODE_AUTO
      ? "AUTO"
      : "MANUAL",
    dynamicDutyLimit
  );
}


// ============================================================
// LIMPIAR FALLA
// ============================================================

void clearFault()
{
  if (pwmEnabled) {
    Serial.println(
      "ERROR:TURN_PWM_OFF_FIRST"
    );
    return;
  }

  if (measuredVout >= VOUT_CLEAR_LEVEL) {
    Serial.printf(
      "ERROR:VOUT_STILL_HIGH:%.3f\n",
      measuredVout
    );
    return;
  }

  if (!outputSensorIsPlausible()) {
    Serial.println(
      "ERROR:VOUT_SENSOR_IMPLAUSIBLE"
    );
    return;
  }

  faultLatched = false;
  faultReason = "NONE";

  appliedDuty = 0.0f;
  overvoltageCounter = 0;
  instantOvervoltageCounter = 0;
  sensorFaultCounter = 0;
  pulseSkipping = false;

  Serial.println("ACK:CLEAR");
}


// ============================================================
// PROTECCIONES DE VOUT
// ============================================================

bool checkOutputProtection()
{
  if (!pwmEnabled) {
    overvoltageCounter = 0;
    instantOvervoltageCounter = 0;
    sensorFaultCounter = 0;
    return false;
  }

  // Si Vin cae demasiado durante la conmutacion, no lo reportamos
  // como VOUT_SENSOR. Es colapso de entrada, fuente limitada,
  // cable flojo o lectura Vin invalida.
  if (measuredVin < 2.0f) {
    tripFault("VIN_COLLAPSE");
    return true;
  }

  // Corte duro real: inmediato solo ante valor verdaderamente peligroso.
  if (instantaneousVout >= VOUT_HARD_TRIP) {
    tripFault("VOUT_HARD");
    return true;
  }

  // Corte instantaneo confirmado, no por una sola muestra ruidosa.
  if (instantaneousVout >= VOUT_INSTANT_TRIP) {
    if (
      instantOvervoltageCounter <
      INSTANT_OVP_CONFIRMATION_COUNT
    ) {
      instantOvervoltageCounter++;
    }
  }
  else {
    instantOvervoltageCounter = 0;
  }

  if (
    instantOvervoltageCounter >=
    INSTANT_OVP_CONFIRMATION_COUNT
  ) {
    tripFault("VOUT_INSTANT");
    return true;
  }

  const bool startupBlanking =
      static_cast<uint32_t>(
        millis() - pwmStartMs
      ) < STARTUP_BLANK_MS;

  // Corte filtrado a 25.2 V. Durante el arranque se ignora
  // para no cortar por transitorio inicial.
  if (!startupBlanking) {
    if (measuredVout >= VOUT_FILTERED_TRIP) {
      if (
        overvoltageCounter <
        OVP_CONFIRMATION_COUNT
      ) {
        overvoltageCounter++;
      }
    }
    else {
      overvoltageCounter = 0;
    }

    if (
      overvoltageCounter >=
      OVP_CONFIRMATION_COUNT
    ) {
      tripFault("VOUT_FILTERED");
      return true;
    }
  }
  else {
    overvoltageCounter = 0;
  }

  // Sensor Vout desconectado o lectura imposible.
  // Nota: Vin < 2 V ya se reporta arriba como VIN_COLLAPSE.
  if (!outputSensorIsPlausible()) {
    if (sensorFaultCounter < 100) {
      sensorFaultCounter++;
    }
  }
  else {
    sensorFaultCounter = 0;
  }

  // Aproximadamente 50 ms.
  if (sensorFaultCounter >= 50) {
    tripFault("VOUT_SENSOR");
    return true;
  }

  return false;
}


// ============================================================
// PULSE-SKIPPING
// ============================================================

bool updatePulseSkipping()
{
  if (pulseSkipping) {
    if (measuredVout <= PULSE_SKIP_OFF) {
      pulseSkipping = false;

      appliedDuty -= 0.30f;

      if (appliedDuty < 0.0f) {
        appliedDuty = 0.0f;
      }
    }

    applyPWM();
    return true;
  }

  if (measuredVout >= PULSE_SKIP_ON) {
    pulseSkipping = true;

    appliedDuty -= 0.40f;

    if (appliedDuty < 0.0f) {
      appliedDuty = 0.0f;
    }

    applyPWM();
    return true;
  }

  return false;
}


// ============================================================
// DERIVATIVO AMORTIGUADO OPCIONAL
// ============================================================

void updateVoutDerivative()
{
  constexpr float dt =
      static_cast<float>(CONTROL_PERIOD_US) /
      1000000.0f;

  const float rawSlope =
      (measuredVout - previousMeasuredVout) /
      dt;

  previousMeasuredVout = measuredVout;

  voutSlopeFiltered =
      DERIVATIVE_ALPHA *
      rawSlope +
      (1.0f - DERIVATIVE_ALPHA) *
      voutSlopeFiltered;
}


// ============================================================
// CONTROL AUTOMÁTICO SIN PI
// ============================================================

void updateAutomaticControl()
{
  const float error =
      TARGET_VOLTAGE -
      measuredVout;

  if (measuredVout > REGULATION_HIGH) {
    appliedDuty -= DUTY_DOWN_STEP;
  }
  else if (measuredVout < REGULATION_LOW) {
    if (error > 1.0f) {
      appliedDuty += DUTY_FAST_UP_STEP;
    }
    else {
      appliedDuty += DUTY_FINE_UP_STEP;
    }
  }

  if (
    ENABLE_DAMPED_D &&
    measuredVout > DERIVATIVE_START_VOLTAGE &&
    voutSlopeFiltered > 0.0f
  ) {
    float damping =
        KD_RISE *
        voutSlopeFiltered;

    damping = clampFloat(
      damping,
      0.0f,
      MAX_D_DAMPING_STEP
    );

    appliedDuty -= damping;
  }

  appliedDuty = clampFloat(
    appliedDuty,
    0.0f,
    dynamicDutyLimit
  );
}


// ============================================================
// CONTROL MANUAL CON SEGURIDAD
// ============================================================

void updateManualControl()
{
  const float safeRequested =
      clampFloat(
        manualRequestedDuty,
        0.0f,
        dynamicDutyLimit
      );

  if (appliedDuty < safeRequested) {
    appliedDuty += DUTY_FAST_UP_STEP;

    if (appliedDuty > safeRequested) {
      appliedDuty = safeRequested;
    }
  }
  else if (appliedDuty > safeRequested) {
    appliedDuty -= DUTY_EMERGENCY_DOWN_STEP;

    if (appliedDuty < safeRequested) {
      appliedDuty = safeRequested;
    }
  }
}


// ============================================================
// CICLO DE CONTROL
// ============================================================

void updateController()
{
  instantaneousVout = readScaledVoltage(
    PIN_VOUT,
    VOUT_CALIBRATION
  );

  measuredVout =
      VOUT_FILTER_ALPHA *
      instantaneousVout +
      (1.0f - VOUT_FILTER_ALPHA) *
      measuredVout;

  updateVoutDerivative();

  if (checkOutputProtection()) {
    return;
  }

  if (!pwmEnabled) {
    return;
  }

  updateDynamicDutyLimit();

  if (updatePulseSkipping()) {
    return;
  }

  if (controlMode == MODE_AUTO) {
    updateAutomaticControl();
  }
  else {
    updateManualControl();
  }

  updateEstimatedPeakCurrent();

  // Protección adicional basada en cálculo.
  if (
    estimatedPeakCurrent >
    ESTIMATED_PEAK_CURRENT_LIMIT
  ) {
    appliedDuty -=
        DUTY_EMERGENCY_DOWN_STEP;

    if (appliedDuty < 0.0f) {
      appliedDuty = 0.0f;
    }
  }

  applyPWM();
}


// ============================================================
// ACTUALIZAR VIN
// ============================================================

void updateInputVoltage()
{
  instantaneousVin = readScaledVoltage(
    PIN_VIN,
    VIN_CALIBRATION
  );

  measuredVin =
      VIN_FILTER_ALPHA *
      instantaneousVin +
      (1.0f - VIN_FILTER_ALPHA) *
      measuredVin;

  updateDynamicDutyLimit();
}


// ============================================================
// TELEMETRÍA
// ============================================================

void sendTelemetry()
{
  const float outputCurrent =
      measuredVout /
      LOAD_OHMS;

  const float outputPower =
      measuredVout *
      measuredVout /
      LOAD_OHMS;

  float estimatedInputCurrent = 0.0f;

  if (measuredVin > 0.5f) {
    estimatedInputCurrent =
        outputPower /
        (
          measuredVin *
          ESTIMATED_EFFICIENCY
        );
  }

  Serial.printf(
    "{"
      "\"type\":\"telemetry\","
      "\"vin\":%.3f,"
      "\"vout\":%.3f,"
      "\"target\":%.2f,"
      "\"duty\":%.3f,"
      "\"manual_duty\":%.3f,"
      "\"dynamic_limit\":%.3f,"
      "\"ipeak_est\":%.3f,"
      "\"iout\":%.4f,"
      "\"iin_est\":%.4f,"
      "\"pout\":%.3f,"
      "\"enabled\":%s,"
      "\"mode\":\"%s\","
      "\"pulse_skip\":%s,"
      "\"bypass_vin\":%s,"
      "\"fault\":\"%s\","
      "\"frequency\":%lu"
    "}\n",
    measuredVin,
    measuredVout,
    TARGET_VOLTAGE,
    appliedDuty,
    manualRequestedDuty,
    dynamicDutyLimit,
    estimatedPeakCurrent,
    outputCurrent,
    estimatedInputCurrent,
    outputPower,
    pwmEnabled ? "true" : "false",
    controlMode == MODE_AUTO
      ? "AUTO"
      : "MANUAL",
    pulseSkipping ? "true" : "false",
    bypassVinCheck ? "true" : "false",
    faultReason.c_str(),
    static_cast<unsigned long>(
      PWM_FREQUENCY
    )
  );
}


// ============================================================
// ESTADO
// ============================================================

void sendStatus()
{
  Serial.printf(
    "STATUS:"
    "PWM=%s,"
    "MODE=%s,"
    "VIN=%.3f,"
    "VOUT=%.3f,"
    "TARGET=%.2f,"
    "DUTY=%.3f,"
    "LIMIT=%.3f,"
    "IPEAK=%.3f,"
    "FAULT=%s\n",
    pwmEnabled ? "ON" : "OFF",
    controlMode == MODE_AUTO
      ? "AUTO"
      : "MANUAL",
    measuredVin,
    measuredVout,
    TARGET_VOLTAGE,
    appliedDuty,
    dynamicDutyLimit,
    estimatedPeakCurrent,
    faultReason.c_str()
  );
}


// ============================================================
// COMANDOS
// ============================================================

void processCommand(String command)
{
  command.trim();
  command.toUpperCase();

  if (command.length() == 0) {
    return;
  }

  if (command == "ON") {
    enablePWM();
    return;
  }

  if (
    command == "OFF" ||
    command == "X"
  ) {
    disablePWM("USER");
    return;
  }

  if (command == "CLEAR") {
    clearFault();
    return;
  }

  if (command == "MODE AUTO") {
    controlMode = MODE_AUTO;

    Serial.println("ACK:MODE:AUTO");
    return;
  }

  if (command == "MODE MANUAL") {
    controlMode = MODE_MANUAL;

    Serial.println("ACK:MODE:MANUAL");
    return;
  }

  if (
    command.startsWith("DUTY ") ||
    command.startsWith("D ")
  ) {
    const int separator =
        command.indexOf(' ');

    const float requested =
        command.substring(
          separator + 1
        ).toFloat();

    if (
      requested < 0.0f ||
      requested > ABSOLUTE_MAXIMUM_DUTY
    ) {
      Serial.printf(
        "ERROR:DUTY_RANGE:0-%.1f\n",
        ABSOLUTE_MAXIMUM_DUTY
      );
      return;
    }

    manualRequestedDuty = requested;

    Serial.printf(
      "ACK:MANUAL_DUTY:%.3f\n",
      manualRequestedDuty
    );
    return;
  }

  if (command == "BYPASS VIN ON") {
    bypassVinCheck = true;

    Serial.println(
      "ACK:BYPASS_VIN:ON"
    );
    return;
  }

  if (command == "BYPASS VIN OFF") {
    bypassVinCheck = false;

    Serial.println(
      "ACK:BYPASS_VIN:OFF"
    );
    return;
  }

  if (
    command == "STATUS" ||
    command == "S"
  ) {
    sendStatus();
    return;
  }

  Serial.print(
    "ERROR:UNKNOWN_COMMAND:"
  );

  Serial.println(command);
}


// ============================================================
// SERIAL NO BLOQUEANTE
// ============================================================

void pollSerial()
{
  while (Serial.available() > 0) {
    const char character =
        static_cast<char>(
          Serial.read()
        );

    if (
      character == '\n' ||
      character == '\r'
    ) {
      if (serialIndex > 0) {
        serialBuffer[serialIndex] = '\0';

        processCommand(
          String(serialBuffer)
        );

        serialIndex = 0;
      }
    }
    else if (
      serialIndex <
      sizeof(serialBuffer) - 1
    ) {
      serialBuffer[serialIndex++] =
          character;
    }
    else {
      serialIndex = 0;

      Serial.println(
        "ERROR:COMMAND_TOO_LONG"
      );
    }
  }
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  delay(700);

  analogReadResolution(12);

  analogSetPinAttenuation(
    PIN_VIN,
    ADC_11db
  );

  analogSetPinAttenuation(
    PIN_VOUT,
    ADC_11db
  );

  pinMode(PIN_VIN, INPUT);
  pinMode(PIN_VOUT, INPUT);

  const bool pwmConfigured =
      ledcAttach(
        PIN_PWM,
        PWM_FREQUENCY,
        PWM_RESOLUTION
      );

  if (!pwmConfigured) {
    Serial.println(
      "ERROR:LEDC_CONFIGURATION"
    );

    while (true) {
      delay(1000);
    }
  }

  ledcWrite(PIN_PWM, 0);

  instantaneousVin = readScaledVoltage(
    PIN_VIN,
    VIN_CALIBRATION
  );

  instantaneousVout = readScaledVoltage(
    PIN_VOUT,
    VOUT_CALIBRATION
  );

  measuredVin = instantaneousVin;
  measuredVout = instantaneousVout;
  previousMeasuredVout = measuredVout;
  voutSlopeFiltered = 0.0f;

  updateDynamicDutyLimit();

  Serial.println(
    "READY:BOOST_23V5_SAFE_ROLLBACK_OVP_D_OPTIONAL"
  );

  sendStatus();
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
  pollSerial();

  const uint32_t nowUs = micros();
  const uint32_t nowMs = millis();

  if (
    static_cast<uint32_t>(
      nowUs - lastControlUs
    ) >= CONTROL_PERIOD_US
  ) {
    lastControlUs = nowUs;

    updateController();
  }

  if (
    static_cast<uint32_t>(
      nowUs - lastVinUs
    ) >= VIN_PERIOD_US
  ) {
    lastVinUs = nowUs;

    updateInputVoltage();
  }

  if (
    static_cast<uint32_t>(
      nowMs - lastTelemetryMs
    ) >= TELEMETRY_PERIOD_MS
  ) {
    lastTelemetryMs = nowMs;

    sendTelemetry();
  }
}
