// Arduino Due - Motor PWM from knob encoder
// RPM measured using two methods:
//   F = Frequency method (pulses counted over 1 second, TC0 interrupt)
//   T = Period method    (time between encoder pulses, TC1 timestamp)
//
// LCD  : Row 1 = PWM and RPM (Period) | Row 2 = RPM Frequency and RPM Period
// Serial (115200 baud):
//   SERIAL_PLOTTER = 0 -> tabel data di Serial Monitor (1 baris/detik)
//   SERIAL_PLOTTER = 1 -> grafik PWM, RPM_F, RPM_T di Serial Plotter (10 Hz)
// Serial Monitor dan Serial Plotter memakai port yang sama,
// jadi buka salah satu saja lalu ubah SERIAL_PLOTTER sesuai kebutuhan.

#include <LiquidCrystal.h>
#include <Encoder.h>
#include <math.h>

// default = 2
// 0 = tabel Serial Monitor, 1 = Serial Plotter, 2 = dashboard (telemetri)
#define SERIAL_MODE 2

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
Encoder encModule(24, 25);

// ================= PIN CONFIGURATION =================
#define dirMotor   2
#define pwmMotor   3
#define stopButton 26
#define motorA     50
#define motorB     52
const int voltPin = A11;           // sensor tegangan (ubah jika berbeda)

// ================= VOLTAGE SENSOR =================
const float R1 = 30000.0;          // ohm
const float R2 = 3300.0;           // ohm
const float VREF = 3.3;            // referensi ADC Due
const int   ADC_MAX = 4095;        // resolusi 12 bit
const float DIV_RATIO = (R1 + R2) / R2;   // ~10.09 (maks ~25 V pada 3.3 V)

// ================= RPM PARAMETERS =================
const int dt  = 1;                 // detik (window metode frekuensi)
const int ppr = 700;               // pulsa per putaran

const uint32_t TICK_HZ       = VARIANT_MCK / 2;   // TIMER_CLOCK1 = MCK/2
const uint32_t TIMEOUT_TICKS = TICK_HZ;           // 1 detik tanpa pulsa -> 0 RPM

// ================= PWM PARAMETERS =================
const int PWM_STEP = 5;
const int KNOB_MAX = 255 / PWM_STEP;

// ================= ISR VARIABLES =================
volatile long pulseCount = 0;
volatile uint32_t lastPulseTicks = 0;
volatile uint32_t periodTicks    = 0;
volatile int8_t   pulseDir = 1;

volatile int  rpmF = 0;
volatile bool rpmFReady = false;

long lastCount = 0;

// ================= MAIN VARIABLES =================
int lastPwm = 9999;
int rpmT = 0;
int rpmFShown = 0;
float voltage = 0.0;
unsigned long lastTUpdate = 0;
unsigned long sampleNo = 0;

// ================= PID =================
const float RPM_MIN      = 0.0f;
const float RPM_MAX      = 1000.0f;  // Dinaikkan +800 RPM dari batas lama 200 RPM
const float PID_GAIN_MIN = 0.0f;
const float PID_GAIN_MAX = 100.0f;
const float KB_MIN       = 0.0f;
const float KB_MAX       = 25.0f;
const float TF_MIN       = 0.0f;
const float TF_MAX       = 2.0f;

volatile float Kp = 0.3f, Ki = 0.5f, Kd = 0.0f;
volatile float Kb = 1.0f;            // Back-Calculation anti-windup gain (1/s)
volatile float Tf = 0.05f;           // First-order derivative LPF time constant (s)
volatile float setpointRpm = 0;
volatile bool  pidMode  = false;     // false = knob->PWM, true = PID
volatile bool  pidSaturated = false; // true saat output PWM mencapai batas +/-255
volatile bool  ctrlTick = false;     // flag telemetri
volatile float rpmFilt  = 0;
volatile int   pidOut   = 0;
volatile bool  tuningActive = false;
volatile bool  tuneForceStop = false;
volatile bool  tuneRelayHigh = false;
volatile uint8_t tuneEvent = 0;
volatile uint16_t tuneElapsedTicks = 0;
volatile uint16_t tuneNoPulseTicks = 0;
volatile int tuneRelayPwm = 80;
volatile float tuneSetpointRpm = 0;
volatile bool tuneSavedPidMode = false;
volatile float tuneSavedSetpointRpm = 0;

const float TUNE_MAX_RPM = RPM_MAX;
const int TUNE_MIN_PWM = 10;
const int TUNE_MAX_PWM = 120;
const uint16_t TUNE_TIMEOUT_TICKS = 4500;  // 90 s at 50 Hz
const uint16_t TUNE_SENSOR_TIMEOUT_TICKS = 100;  // 2 s without encoder pulses

const float TS = 0.02f;              // 20 ms (50 Hz)
const int   SP_STEP = 10;            // 1 klik knob = 10 RPM (mode PID)

float integ = 0.0f, prevMeas = 0.0f, dFilt = 0.0f;
long  lastCtrlCount = 0;

void applyMotor(int pwm);

static inline float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// Reset state internal PID agar transisi mode / pasca auto-tuning mulus
static inline void resetPidState() {
  integ = 0.0f;
  dFilt = 0.0f;
  prevMeas = rpmFilt;
  pidSaturated = false;
}

static bool parseFloatStrict(const char *str, float *out) {
  if (!str || !*str) return false;
  char *endptr = NULL;
  float val = (float)strtod(str, &endptr);
  if (endptr == str) return false;
  while (*endptr == ' ' || *endptr == '\t') endptr++;
  if (*endptr != 0 || !isfinite(val)) return false;
  *out = val;
  return true;
}

void finishTune(uint8_t event) {
  if (!tuningActive) return;
  tuningActive = false;
  tuneEvent = event;
  resetPidState();
  if (event == 2 || event == 3 || event == 4) {
    setpointRpm = 0;
    pidMode = false;
    pidOut = 0;
    tuneForceStop = true;
    lastPwm = 9999;
    applyMotor(0);
  } else {
    setpointRpm = clampFloat(tuneSavedSetpointRpm, RPM_MIN, RPM_MAX);
    pidMode = tuneSavedPidMode;
    if (!pidMode) {
      pidOut = 0;
      lastPwm = 9999;
      applyMotor(0);
    }
  }
}

// 50 Hz: hitung RPM dari selisih pulsa + PID (TC0 channel 1)
void TC1_Handler() {
  TC_GetStatus(TC0, 1);

  long c = pulseCount;
  long d = c - lastCtrlCount;
  lastCtrlCount = c;

  float rpm = d * 60.0f / (ppr * TS);
  rpmFilt += 0.3f * (rpm - rpmFilt);          // low-pass

  if (tuningActive) {
    // Mode relay feedback murni: terisolasi dari anti-windup dan filter D
    pidSaturated = false;
    tuneElapsedTicks++;
    if (tuneElapsedTicks >= TUNE_TIMEOUT_TICKS) {
      finishTune(3);  // tuning timeout
    } else if (fabs(rpmFilt) > TUNE_MAX_RPM) {
      finishTune(4);  // overspeed
    } else if (tuneRelayHigh && d == 0) {
      if (++tuneNoPulseTicks >= TUNE_SENSOR_TIMEOUT_TICKS) {
        finishTune(2);  // no encoder pulses while relay output is energized
      }
    } else {
      tuneNoPulseTicks = 0;
      if (tuneRelayHigh && rpmFilt >= tuneSetpointRpm) {
        tuneRelayHigh = false;
      } else if (!tuneRelayHigh && rpmFilt <= tuneSetpointRpm) {
        tuneRelayHigh = true;
      }
      applyMotor(tuneRelayHigh ? tuneRelayPwm : 0);
      ctrlTick = true;
      return;
    }
  }

  if (!pidMode) {                              // open loop: reset state PID
    resetPidState();
    pidOut = 0;
    ctrlTick = true;
    return;
  }

  float e    = setpointRpm - rpmFilt;

  // Derivative on measurement (tanpa derivative kick saat setpoint berubah)
  float dRaw = -(rpmFilt - prevMeas) / TS;
  prevMeas = rpmFilt;

  // First-order low-pass filter pada D: Tf * d(dFilt)/dt + dFilt = dRaw
  float tfLocal = Tf;
  float alpha = (tfLocal <= 0.0f) ? 1.0f : (TS / (tfLocal + TS));
  dFilt += alpha * (dRaw - dFilt);

  float uRaw = Kp * e + integ + Kd * dFilt;
  float u    = clampFloat(uRaw, -255.0f, 255.0f);

  // Deteksi saturasi PWM (+/-255 = 100% duty cycle)
  pidSaturated = (u != uRaw) || (fabsf(uRaw) >= 255.0f);

  // Anti-windup Back Calculation (dengan fallback kondisional jika Kb == 0)
  float kbLocal = Kb;
  if (kbLocal > 0.0f) {
    integ += (Ki * e + kbLocal * (u - uRaw)) * TS;
  } else if (!pidSaturated || (uRaw > 255.0f && e < 0.0f) || (uRaw < -255.0f && e > 0.0f)) {
    integ += Ki * e * TS;
  }
  integ = clampFloat(integ, -255.0f, 255.0f);

  pidOut = (int)u;
  applyMotor(pidOut);
  ctrlTick = true;
}

// ================= PARSER SERIAL =================
void parseCmd(char *s) {
  float v = 0;
  if (!strcmp(s, "TUNE STOP")) {
    noInterrupts();
    finishTune(5);
    interrupts();
    return;
  }
  if (!strncmp(s, "TUNE START ", 11)) {
    char *args = s + 11;
    char *separator = strchr(args, ' ');
    if (!separator) {
      tuneEvent = 6;
      return;
    }
    *separator = 0;
    float requestedSetpoint = 0.0f;
    float requestedPwmFloat = 0.0f;
    if (!parseFloatStrict(args, &requestedSetpoint) ||
        !parseFloatStrict(separator + 1, &requestedPwmFloat)) {
      tuneEvent = 6;
      return;
    }
    int requestedPwm = (int)lroundf(requestedPwmFloat);
    if (tuningActive || !isfinite(requestedSetpoint) ||
        requestedSetpoint < 30.0f ||
        requestedSetpoint > TUNE_MAX_RPM ||
        requestedPwm < TUNE_MIN_PWM || requestedPwm > TUNE_MAX_PWM) {
      tuneEvent = 6;
      return;
    }
    noInterrupts();
    tuneSavedPidMode = pidMode;
    tuneSavedSetpointRpm = setpointRpm;
    tuneSetpointRpm = requestedSetpoint;
    tuneRelayPwm = requestedPwm;
    tuneRelayHigh = true;
    tuneElapsedTicks = 0;
    tuneNoPulseTicks = 0;
    resetPidState();
    setpointRpm = requestedSetpoint;
    pidMode = false;
    pidOut = 0;
    tuneEvent = 1;
    tuningActive = true;
    interrupts();
    return;
  }

  if (!strcmp(s, "CFG")) {
#if SERIAL_MODE == 2
    // Kirim konfigurasi aktif agar dashboard sinkron dengan firmware saat reconnect
    Serial.print("C,");  Serial.print(Kp, 4);
    Serial.print(',');   Serial.print(Ki, 4);
    Serial.print(',');   Serial.print(Kd, 4);
    Serial.print(',');   Serial.print(Kb, 4);
    Serial.print(',');   Serial.println(Tf, 4);
#endif
    return;
  }

  if (tuningActive && strcmp(s, "STOP")) return;

  if (!strcmp(s, "STOP")) {
    noInterrupts();
    finishTune(5);
    setpointRpm = 0;
    pidMode = false;
    pidOut = 0;
    resetPidState();
    encModule.write(0);
    lastPwm = 9999;                                          // paksa applyMotor(0)
    applyMotor(0);
    interrupts();
    return;
  }

  if (!strcmp(s, "RST")) {
    noInterrupts();
    resetPidState();
    interrupts();
    return;
  }

  char *sp = strchr(s, ' ');
  if (!sp) return;
  *sp = 0;
  if (!parseFloatStrict(sp + 1, &v)) return;

  if      (!strcmp(s, "KP")) Kp = clampFloat(v, PID_GAIN_MIN, PID_GAIN_MAX);
  else if (!strcmp(s, "KI")) Ki = clampFloat(v, PID_GAIN_MIN, PID_GAIN_MAX);
  else if (!strcmp(s, "KD")) Kd = clampFloat(v, PID_GAIN_MIN, PID_GAIN_MAX);
  else if (!strcmp(s, "KB")) Kb = clampFloat(v, KB_MIN, KB_MAX);
  else if (!strcmp(s, "TF")) {
    noInterrupts();
    Tf = clampFloat(v, TF_MIN, TF_MAX);
    // Saat PID aktif, pertahankan dFilt agar perubahan Tf tidak memicu lonjakan PWM
    if (!pidMode) {
      dFilt = 0.0f;
      prevMeas = rpmFilt;
    }
    interrupts();
  }
  else if (!strcmp(s, "SP")) {
    float clampedSp = clampFloat(v, RPM_MIN, RPM_MAX);
    noInterrupts();
    setpointRpm = clampedSp;
    if (!pidMode) {
      resetPidState();
      pidMode = true;
    }
    interrupts();
  }
  else if (!strcmp(s, "MODE")) {
    bool nextMode = (v != 0.0f);
    noInterrupts();
    resetPidState();
    pidMode = nextMode;
    if (!pidMode) {
      pidOut = 0;
      encModule.write(0);
      lastPwm = 9999;   // keluar PID -> motor berhenti
    }
    interrupts();
  }
}

void handleSerial() {
  static char buf[48];
  static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { buf[n] = 0; n = 0; parseCmd(buf); }
    else if (ch != '\r' && n < sizeof(buf) - 1) buf[n++] = ch;
  }
}

// =================================================
// FREE-RUNNING TIMESTAMP TIMER (TC1 CH0 = TC3)
// =================================================
void startTimestampTimer() {
  pmc_set_writeprotect(false);
  pmc_enable_periph_clk(ID_TC3);
  TC_Configure(TC1, 0, TC_CMR_TCCLKS_TIMER_CLOCK1);
  TC_Start(TC1, 0);
}

// =================================================
// TIMER INTERRUPT CONFIGURATION
// =================================================
void startTimer(Tc *tc, uint32_t channel, IRQn_Type irq, uint32_t frequencyHz) {
  pmc_set_writeprotect(false);
  pmc_enable_periph_clk((uint32_t)irq);

  TC_Configure(tc, channel,
               TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC | TC_CMR_TCCLKS_TIMER_CLOCK4);

  uint32_t rc = VARIANT_MCK / 128 / frequencyHz;
  TC_SetRC(tc, channel, rc);
  TC_Start(tc, channel);

  tc->TC_CHANNEL[channel].TC_IER = TC_IER_CPCS;
  tc->TC_CHANNEL[channel].TC_IDR = ~TC_IER_CPCS;

  NVIC_EnableIRQ(irq);
}

// =================================================
// FREQUENCY METHOD - 1 SECOND
// =================================================
void TC0_Handler() {
  TC_GetStatus(TC0, 0);

  long count = pulseCount;
  long delta = count - lastCount;
  lastCount = count;

  rpmF = (delta * 60) / (ppr * dt);
  rpmFReady = true;
}

// =================================================
// MOTOR ENCODER INTERRUPT
// =================================================
void onMotorPulse() {
  uint32_t now = TC_ReadCV(TC1, 0);
  uint32_t d = now - lastPulseTicks;
  lastPulseTicks = now;

  periodTicks = (d > TIMEOUT_TICKS) ? 0 : d;

  pulseDir = digitalRead(motorB) ? -1 : 1;
  pulseCount += pulseDir;
}

// =================================================
// MOTOR PWM CONTROL
// =================================================
void applyMotor(int pwm) {
  int duty = abs(pwm);

  if (pwm <= 0) {
    digitalWrite(dirMotor, LOW);
    analogWrite(pwmMotor, duty);
  } else {
    digitalWrite(dirMotor, HIGH);
    analogWrite(pwmMotor, 255 - duty);
  }
}

// =================================================
// VOLTAGE SENSOR (rata-rata 16 sampel)
// =================================================
float readVoltage() {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(voltPin);
  float adc = sum / 16.0;
  float vPin = adc * VREF / ADC_MAX;   // tegangan di pin ADC
  return vPin * DIV_RATIO;             // tegangan sebenarnya
}

// =================================================
// LCD DISPLAY
// =================================================
void updateLCD(int pwm, int frequencyRPM, int periodRPM) {
  lcd.setCursor(0, 0);
  lcd.print("P:");
  lcd.print(pwm);
  lcd.print(" R:");
  lcd.print(periodRPM);
  lcd.print("      ");

  lcd.setCursor(0, 1);
  lcd.print("F:");
  lcd.print(frequencyRPM);
  lcd.print(" T:");
  lcd.print(periodRPM);
  lcd.print("      ");
}

// =================================================
// SERIAL OUTPUT
// =================================================
void printTableHeader() {
  Serial.println(F("No\tPWM\tDuty(%)\tRPM_F\tRPM_T\tV(volt)"));
}

void printTableRow(int pwm, int rF, int rT, float v) {
  sampleNo++;
  Serial.print(sampleNo);
  Serial.print('\t');
  Serial.print(pwm);
  Serial.print('\t');
  Serial.print(abs(pwm) * 100.0 / 255.0, 1);
  Serial.print('\t');
  Serial.print(rF);
  Serial.print('\t');
  Serial.print(rT);
  Serial.print('\t');
  Serial.println(v, 2);
}

void printPlotter(int pwm, int rF, int rT) {
  Serial.print("PWM:");   Serial.print(pwm);
  Serial.print(",RPM_F:"); Serial.print(rF);
  Serial.print(",RPM_T:"); Serial.println(rT);
}

// =================================================
// SETUP
// =================================================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  

  lcd.begin(16, 2);
  pinMode(10, OUTPUT);
  analogWrite(10, 50);               // backlight LCD

  pinMode(dirMotor, OUTPUT);
  pinMode(pwmMotor, OUTPUT);
  pinMode(stopButton, INPUT_PULLUP);
  applyMotor(0);

  pinMode(motorA, INPUT_PULLUP);
  pinMode(motorB, INPUT_PULLUP);

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("P:0 R:0");
  lcd.setCursor(0, 1); lcd.print("F:0 T:0");

  startTimestampTimer();

  attachInterrupt(digitalPinToInterrupt(motorA), onMotorPulse, RISING);

  startTimer(TC0, 0, TC0_IRQn, 1);   // 1 Hz untuk metode frekuensi
  startTimer(TC0, 1, TC1_IRQn, 50);   // 50 Hz untuk PID

// #if !SERIAL_PLOTTER
//   printTableHeader();
// #endif

#if SERIAL_MODE == 0
  printTableHeader();
#endif
}

// =================================================
// LOOP
// =================================================
// void loop() {

//   // ---------- KNOB -> PWM ----------
//   long knob = encModule.read() / 4;

//   if (digitalRead(stopButton) == LOW) {
//     encModule.write(0);
//     knob = 0;
//   }

//   if (knob > KNOB_MAX) {
//     knob = KNOB_MAX;
//     encModule.write(knob * 4);
//   }
//   if (knob < -KNOB_MAX) {
//     knob = -KNOB_MAX;
//     encModule.write(knob * 4);
//   }

//   int pwm = knob * PWM_STEP;

//   if (pwm != lastPwm) {
//     lastPwm = pwm;
//     applyMotor(pwm);
//   }

//   // ---------- FREQUENCY RPM (1 s) ----------
//   bool newFreqData = false;
//   if (rpmFReady) {
//     noInterrupts();
//     rpmFShown = rpmF;
//     rpmFReady = false;
//     interrupts();
//     newFreqData = true;
//   }

//   // ---------- PERIOD RPM (tiap 100 ms) ----------
//   if (millis() - lastTUpdate >= 100) {
//     lastTUpdate = millis();

//     noInterrupts();
//     uint32_t p    = periodTicks;
//     uint32_t last = lastPulseTicks;
//     int8_t   dir  = pulseDir;
//     interrupts();

//     uint32_t since = TC_ReadCV(TC1, 0) - last;

//     if (p == 0 || since > TIMEOUT_TICKS) {
//       rpmT = 0;
//     } else {
//       if (since > p) p = since;      // motor melambat
//       rpmT = (int)((int64_t)dir * 60 * TICK_HZ / ((int64_t)p * ppr));
//     }

//     voltage = readVoltage();
//     updateLCD(pwm, rpmFShown, rpmT);

// #if SERIAL_PLOTTER
//     printPlotter(pwm, rpmFShown, rpmT);
// #endif
//   }

// #if !SERIAL_PLOTTER
//   // satu baris tabel setiap data frekuensi baru (1 detik)
//   if (newFreqData) {
//     printTableRow(pwm, rpmFShown, rpmT, voltage);
//   }
// #endif
// }

// ==================== NEW LOOP ========================
void loop() {
  static long lastKnob = 0;

  // ---------- KNOB ----------
  long knob = encModule.read() / 4;

  if (tuneForceStop) {
    encModule.write(0);
    knob = 0;
    tuneForceStop = false;
  }

  if (digitalRead(stopButton) == LOW) {
    noInterrupts();
    finishTune(5);
    setpointRpm = 0;
    pidMode = false;
    pidOut = 0;
    resetPidState();
    lastPwm = 9999;
    applyMotor(0);
    interrupts();
    encModule.write(0);
    knob = 0;
  }
  if (knob > KNOB_MAX)  { knob = KNOB_MAX;  encModule.write(knob * 4); }
  if (knob < -KNOB_MAX) { knob = -KNOB_MAX; encModule.write(knob * 4); }

  int pwmKnob = knob * PWM_STEP;

  if (tuningActive) {
    // Relay output is owned by the deterministic control-timer ISR.
  } else if (pidMode) {
    // mode PID: knob mengubah setpoint dengan batas aman RPM_MIN..RPM_MAX
    if (knob != lastKnob) {
      float clampedSp = clampFloat((float)(knob * SP_STEP), RPM_MIN, RPM_MAX);
      setpointRpm = clampedSp;
      knob = (long)lroundf(clampedSp / SP_STEP);
      encModule.write(knob * 4);
    }
  } else {
    // mode open loop: knob -> PWM langsung
    if (pwmKnob != lastPwm) {
      lastPwm = pwmKnob;
      applyMotor(pwmKnob);
    }
  }
  lastKnob = knob;   // selalu diperbarui, supaya SP dari dashboard tidak tertimpa knob

  handleSerial();

  // ---------- FREQUENCY RPM (1 s) ----------
  bool newFreqData = false;
  if (rpmFReady) {
    noInterrupts();
    rpmFShown = rpmF;
    rpmFReady = false;
    interrupts();
    newFreqData = true;
  }

  // ---------- PERIOD RPM (tiap 100 ms) ----------
  if (millis() - lastTUpdate >= 100) {
    lastTUpdate = millis();

    noInterrupts();
    uint32_t p    = periodTicks;
    uint32_t last = lastPulseTicks;
    int8_t   dir  = pulseDir;
    interrupts();

    uint32_t since = TC_ReadCV(TC1, 0) - last;

    if (p == 0 || since > TIMEOUT_TICKS) {
      rpmT = 0;
    } else {
      if (since > p) p = since;
      rpmT = (int)((int64_t)dir * 60 * TICK_HZ / ((int64_t)p * ppr));
    }

    voltage = readVoltage();
    int displayedPwm = tuningActive ? (tuneRelayHigh ? tuneRelayPwm : 0) :
                       (pidMode ? pidOut : pwmKnob);
    updateLCD(displayedPwm, rpmFShown, rpmT);

#if SERIAL_MODE == 1
    printPlotter(pidMode ? pidOut : pwmKnob, rpmFShown, rpmT);
#endif
  }

#if SERIAL_MODE == 0
  if (newFreqData) printTableRow(pwmKnob, rpmFShown, rpmT, voltage);
#endif

#if SERIAL_MODE == 2
  // telemetri 50 Hz untuk dashboard
  if (tuneEvent) {
    noInterrupts();
    uint8_t event = tuneEvent;
    tuneEvent = 0;
    interrupts();
    if (event == 1) Serial.println("A,TUNING");
    else if (event == 2) Serial.println("F,TUNE,SENSOR");
    else if (event == 3) Serial.println("F,TUNE,TIMEOUT");
    else if (event == 4) Serial.println("F,TUNE,OVERSPEED");
    else if (event == 6) Serial.println("F,TUNE,INVALID");
    else Serial.println("A,IDLE");
  }
  if (ctrlTick) {
    ctrlTick = false;
    static uint32_t telemetrySeq = 0;   // Nomor urut paket untuk deteksi packet loss di dashboard
    telemetrySeq++;
    int outPwm = tuningActive ? (tuneRelayHigh ? tuneRelayPwm : 0) :
                 (pidMode ? pidOut : pwmKnob);
    int satFlag = (pidMode && !tuningActive && pidSaturated) ? 1 : 0;
    Serial.print("T,");  Serial.print(millis());
    Serial.print(',');   Serial.print(setpointRpm);
    Serial.print(',');   Serial.print(rpmFilt);
    Serial.print(',');   Serial.print(outPwm);
    Serial.print(',');   Serial.print(satFlag);
    Serial.print(',');   Serial.println(telemetrySeq);
  }
#endif

#if SERIAL_MODE != 2
  if (tuneEvent) {
    noInterrupts();
    uint8_t event = tuneEvent;
    tuneEvent = 0;
    interrupts();
    if (event == 2) Serial.println("F,TUNE,SENSOR");
    else if (event == 3) Serial.println("F,TUNE,TIMEOUT");
    else if (event == 4) Serial.println("F,TUNE,OVERSPEED");
    else if (event == 6) Serial.println("F,TUNE,INVALID");
  }
#endif
}