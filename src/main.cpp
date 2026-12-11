#include <Arduino.h>
#include <HardwareTimer.h>

// ================= KONFIGURASI PIN =================
#define PIN_CKP        PA0   // Input pulser 12-1 (0-3.3V)
#define PIN_TPS        PA1   // ADC TPS
#define PIN_EOT        PA2   // ADC Engine Oil Temp
#define PIN_O2         PA3   // ADC O2 Sensor
#define PIN_COIL       PB12  // Output IGBT Koil (HIGH = Dwell, LOW = Spark)
#define PIN_INJ        PB13  // Output MOSFET Injektor (HIGH = Open)
#define PIN_PUMP       PB14  // Relay Fuel Pump
#define PIN_LED        PC13  // LED Status

HardwareSerial SerialEsp(PA10, PA9); // RX1=PA10, TX1=PA9 -> ESP-01

// ================= KONFIGURASI MESIN =================
#define TEETH_TOTAL         12
#define TEETH_PHYSICAL      11     // 12 - 1
#define TOOTH1_ANGLE_BTDC   200.0f // Gigi #1 setelah ompong di 200 deg BTDC

// ================= SUMBU MAP (22 x 61) =================
const uint8_t TPS_AXIS[22] = {
  0, 2, 5, 10, 15, 20, 25, 30, 35, 40, 45,
  50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100
};

const uint16_t RPM_AXIS[61] = {
  1000, 1250, 1500, 1750, 2000, 2250, 2500, 2750, 3000, 3250,
  3500, 3750, 4000, 4250, 4500, 4750, 5000, 5250, 5500, 5750,
  6000, 6250, 6500, 6750, 7000, 7250, 7500, 7750, 8000, 8250,
  8500, 8750, 9000, 9250, 9500, 9750, 10000, 10250, 10500, 10750,
  11000, 11250, 11500, 11750, 12000, 12250, 12500, 12750, 13000, 13250,
  13500, 13750, 14000, 14250, 14500, 14750, 15000, 15250, 15500, 15750,
  16000
};

// ================= STRUKTUR DATA ECU =================
struct EcuConfig {
  uint16_t revLimiterRpm;
  uint16_t crankingPulseUs;
  uint16_t dwellTimeUs;
  uint16_t injDeadTimeUs;
  uint16_t tpsAdcMin;
  uint16_t tpsAdcMax;
  int8_t   ignTrimDeg;
  int16_t  fuelTrimPct;
  uint8_t  o2ClosedLoopEnable;
  uint16_t fuelMap[22][61];
  int8_t   ignMap[22][61];
};

EcuConfig ecu;

// ================= VARIABEL REALTIME & DECODER =================
volatile uint32_t lastToothTimeUs = 0;
volatile uint32_t prevToothDtUs   = 0;
volatile uint32_t usPerDegree     = 0;
volatile uint8_t  toothCount      = 0;
volatile bool     syncOk          = false;
volatile uint16_t currentRpm      = 0;

uint8_t  currentTpsPct  = 0;
uint16_t rawEotAdc      = 0;
uint16_t rawO2Adc       = 0;
int8_t   targetIgnDeg   = 15;
uint16_t targetFuelUs   = 2000;

HardwareTimer *ignTimer = new HardwareTimer(TIM2);
HardwareTimer *injTimer = new HardwareTimer(TIM3);

void loadDefaultMaps() {
  ecu.revLimiterRpm      = 13500;
  ecu.crankingPulseUs    = 4500;
  ecu.dwellTimeUs        = 2800;
  ecu.injDeadTimeUs      = 800;
  ecu.tpsAdcMin          = 400;
  ecu.tpsAdcMax          = 3600;
  ecu.ignTrimDeg         = 0;
  ecu.fuelTrimPct        = 0;
  ecu.o2ClosedLoopEnable = 0;

  for (uint8_t t = 0; t < 22; t++) {
    for (uint8_t r = 0; r < 61; r++) {
      uint16_t baseF = 1800 + (TPS_AXIS[t] * 45) + (r * 20);
      ecu.fuelMap[t][r] = baseF;

      int8_t baseI = 12 + (r / 3);
      if (baseI > 34) baseI = 34;
      if (TPS_AXIS[t] > 80 && baseI > 30) baseI = 30;
      ecu.ignMap[t][r] = baseI;
    }
  }
}

void findAxisIndex(uint16_t val, const uint16_t *axis, uint8_t len, uint8_t &idx, float &frac) {
  if (val <= axis[0]) { idx = 0; frac = 0.0f; return; }
  if (val >= axis[len - 1]) { idx = len - 2; frac = 1.0f; return; }
  for (uint8_t i = 0; i < len - 1; i++) {
    if (val >= axis[i] && val <= axis[i + 1]) {
      idx = i;
      frac = (float)(val - axis[i]) / (float)(axis[i + 1] - axis[i]);
      return;
    }
  }
  idx = 0; frac = 0.0f;
}

void findTpsIndex(uint8_t val, uint8_t &idx, float &frac) {
  if (val <= TPS_AXIS[0]) { idx = 0; frac = 0.0f; return; }
  if (val >= TPS_AXIS[21]) { idx = 20; frac = 1.0f; return; }
  for (uint8_t i = 0; i < 21; i++) {
    if (val >= TPS_AXIS[i] && val <= TPS_AXIS[i + 1]) {
      idx = i;
      frac = (float)(val - TPS_AXIS[i]) / (float)(TPS_AXIS[i + 1] - TPS_AXIS[i]);
      return;
    }
  }
  idx = 0; frac = 0.0f;
}

void lookupTables(uint8_t tps, uint16_t rpm, uint16_t &outFuel, int8_t &outIgn) {
  uint8_t tIdx, rIdx;
  float tFrac, rFrac;
  findTpsIndex(tps, tIdx, tFrac);
  findAxisIndex(rpm, RPM_AXIS, 61, rIdx, rFrac);

  float f00 = ecu.fuelMap[tIdx][rIdx];
  float f10 = ecu.fuelMap[tIdx + 1][rIdx];
  float f01 = ecu.fuelMap[tIdx][rIdx + 1];
  float f11 = ecu.fuelMap[tIdx + 1][rIdx + 1];
  float f0  = f00 + (f10 - f00) * tFrac;
  float f1  = f01 + (f11 - f01) * tFrac;
  outFuel   = (uint16_t)(f0 + (f1 - f0) * rFrac);

  float i00 = ecu.ignMap[tIdx][rIdx];
  float i10 = ecu.ignMap[tIdx + 1][rIdx];
  float i01 = ecu.ignMap[tIdx][rIdx + 1];
  float i11 = ecu.ignMap[tIdx + 1][rIdx + 1];
  float i0  = i00 + (i10 - i00) * tFrac;
  float i1  = i01 + (i11 - i01) * tFrac;
  outIgn    = (int8_t)roundf(i0 + (i1 - i0) * rFrac);
}

volatile uint8_t ignState = 0;

void onIgnTimer() {
  ignTimer->pause();
  if (ignState == 1) {
    digitalWrite(PIN_COIL, HIGH);
    ignState = 2;
    ignTimer->setOverflow(ecu.dwellTimeUs, MICROSEC_FORMAT);
    ignTimer->refresh();
    ignTimer->resume();
  } else if (ignState == 2) {
    digitalWrite(PIN_COIL, LOW);
    ignState = 0;
  }
}

void onInjTimer() {
  injTimer->pause();
  digitalWrite(PIN_INJ, LOW);
}

void onCrankPulse() {
  uint32_t now = micros();
  uint32_t dt  = now - lastToothTimeUs;
  lastToothTimeUs = now;

  if (dt < 120) return;

  if (prevToothDtUs > 0 && dt > (prevToothDtUs + (prevToothDtUs >> 1))) {
    toothCount = 1;
    syncOk = true;
    uint32_t normalToothDt = dt >> 1;
    usPerDegree = normalToothDt / 30;
    prevToothDtUs = normalToothDt;
  } else {
    if (syncOk) {
      toothCount++;
      if (toothCount > TEETH_PHYSICAL) {
        syncOk = false;
      }
    }
    usPerDegree = dt / 30;
    prevToothDtUs = dt;
  }

  if (!syncOk || usPerDegree == 0) return;

  uint32_t rpmCalc = 166667UL / usPerDegree;
  currentRpm = (rpmCalc > 25000) ? 25000 : (uint16_t)rpmCalc;

  if (currentRpm >= ecu.revLimiterRpm) {
    digitalWrite(PIN_COIL, LOW);
    digitalWrite(PIN_INJ, LOW);
    ignState = 0;
    return;
  }

  if (toothCount == 1) {
    int16_t ignDeg = (int16_t)targetIgnDeg + ecu.ignTrimDeg;
    if (ignDeg > 55) ignDeg = 55;
    if (ignDeg < -15) ignDeg = -15;

    float degToSpark = TOOTH1_ANGLE_BTDC - (float)ignDeg;
    uint32_t usToSpark = (uint32_t)(degToSpark * (float)usPerDegree);

    if (usToSpark > ecu.dwellTimeUs + 100) {
      uint32_t usToDwellStart = usToSpark - ecu.dwellTimeUs;
      ignState = 1;
      ignTimer->pause();
      ignTimer->setOverflow(usToDwellStart, MICROSEC_FORMAT);
      ignTimer->refresh();
      ignTimer->resume();
    }

    uint32_t totalPulseUs = (currentRpm < 600) ? ecu.crankingPulseUs : targetFuelUs;
    if (totalPulseUs > 200) {
      digitalWrite(PIN_INJ, HIGH);
      injTimer->pause();
      injTimer->setOverflow(totalPulseUs, MICROSEC_FORMAT);
      injTimer->refresh();
      injTimer->resume();
    }
  }
}

String rxLine = "";

void handleEspCommand(const String &cmd) {
  if (cmd == "PING") {
    SerialEsp.print("STAT,");
    SerialEsp.print(currentRpm); SerialEsp.print(",");
    SerialEsp.print(currentTpsPct); SerialEsp.print(",");
    SerialEsp.print(targetFuelUs); SerialEsp.print(",");
    SerialEsp.print(targetIgnDeg); SerialEsp.print(",");
    SerialEsp.println(syncOk ? 1 : 0);
  } else if (cmd.startsWith("GET_CELL,")) {
    int c1 = cmd.indexOf(',');
    int c2 = cmd.indexOf(',', c1 + 1);
    uint8_t t = cmd.substring(c1 + 1, c2).toInt();
    uint8_t r = cmd.substring(c2 + 1).toInt();
    if (t < 22 && r < 61) {
      SerialEsp.print("CELL,");
      SerialEsp.print(t); SerialEsp.print(",");
      SerialEsp.print(r); SerialEsp.print(",");
      SerialEsp.print(ecu.fuelMap[t][r]); SerialEsp.print(",");
      SerialEsp.println(ecu.ignMap[t][r]);
    }
  } else if (cmd.startsWith("SET_FUEL,")) {
    int c1 = cmd.indexOf(',');
    int c2 = cmd.indexOf(',', c1 + 1);
    int c3 = cmd.indexOf(',', c2 + 1);
    uint8_t t = cmd.substring(c1 + 1, c2).toInt();
    uint8_t r = cmd.substring(c2 + 1, c3).toInt();
    uint16_t v = cmd.substring(c3 + 1).toInt();
    if (t < 22 && r < 61) {
      ecu.fuelMap[t][r] = v;
      SerialEsp.println("OK_FUEL");
    }
  } else if (cmd.startsWith("SET_IGN,")) {
    int c1 = cmd.indexOf(',');
    int c2 = cmd.indexOf(',', c1 + 1);
    int c3 = cmd.indexOf(',', c2 + 1);
    uint8_t t = cmd.substring(c1 + 1, c2).toInt();
    uint8_t r = cmd.substring(c2 + 1, c3).toInt();
    int8_t v = (int8_t)cmd.substring(c3 + 1).toInt();
    if (t < 22 && r < 61 && v >= -20 && v <= 60) {
      ecu.ignMap[t][r] = v;
      SerialEsp.println("OK_IGN");
    }
  }
}

void setup() {
  pinMode(PIN_COIL, OUTPUT);
  pinMode(PIN_INJ, OUTPUT);
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  digitalWrite(PIN_COIL, LOW);
  digitalWrite(PIN_INJ, LOW);
  digitalWrite(PIN_PUMP, HIGH);
  digitalWrite(PIN_LED, HIGH);

  analogReadResolution(12);
  loadDefaultMaps();

  SerialEsp.begin(115200);

  ignTimer->attachInterrupt(onIgnTimer);
  injTimer->attachInterrupt(onInjTimer);

  pinMode(PIN_CKP, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_CKP), onCrankPulse, RISING);
}

unsigned long lastSensorMs = 0;
unsigned long lastLedMs    = 0;

void loop() {
  unsigned long nowMs = millis();

  if (nowMs - lastSensorMs >= 10) {
    lastSensorMs = nowMs;

    uint16_t tpsAdc = analogRead(PIN_TPS);
    rawEotAdc = analogRead(PIN_EOT);
    rawO2Adc  = analogRead(PIN_O2);

    if (tpsAdc <= ecu.tpsAdcMin) currentTpsPct = 0;
    else if (tpsAdc >= ecu.tpsAdcMax) currentTpsPct = 100;
    else currentTpsPct = (uint8_t)(((uint32_t)(tpsAdc - ecu.tpsAdcMin) * 100UL) / (ecu.tpsAdcMax - ecu.tpsAdcMin));

    if (micros() - lastToothTimeUs > 300000UL) {
      syncOk = false;
      currentRpm = 0;
      digitalWrite(PIN_COIL, LOW);
      digitalWrite(PIN_INJ, LOW);
      if (nowMs > 3000) digitalWrite(PIN_PUMP, LOW);
    } else {
      digitalWrite(PIN_PUMP, HIGH);
    }

    uint16_t baseFuel;
    int8_t baseIgn;
    lookupTables(currentTpsPct, currentRpm, baseFuel, baseIgn);

    int32_t fuelCalc = (int32_t)baseFuel;
    if (rawEotAdc > 2500) {
      fuelCalc += (fuelCalc * 15) / 100;
    }

    fuelCalc += (fuelCalc * ecu.fuelTrimPct) / 100;
    fuelCalc += ecu.injDeadTimeUs;

    targetFuelUs = (fuelCalc < 0) ? 0 : (uint16_t)fuelCalc;
    targetIgnDeg = baseIgn;
  }

  while (SerialEsp.available()) {
    char c = (char)SerialEsp.read();
    if (c == '\n' || c == '\r') {
      if (rxLine.length() > 0) {
        handleEspCommand(rxLine);
        rxLine = "";
      }
    } else if (rxLine.length() < 64) {
      rxLine += c;
    }
  }

  uint16_t blinkInterval = syncOk ? 100 : 500;
  if (nowMs - lastLedMs >= blinkInterval) {
    lastLedMs = nowMs;
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  }
}
