#include <Arduino.h>
#include <HardwareTimer.h>
#include <math.h>
#include <string.h>

#define PIN_CKP        PA0
#define PIN_TPS        PA1
#define PIN_EOT        PA2
#define PIN_O2         PA3
#define PIN_COIL       PB12
#define PIN_INJ        PB13
#define PIN_PUMP       PB14
#define PIN_LED        PC13

#define TEETH_TOTAL         12
#define TEETH_PHYSICAL      11
#define TOOTH1_ANGLE_BTDC   200.0f
#define TPS_LEN             22
#define RPM_LEN             57

// Page terakhir flash STM32F103C8T6 (64KB -> page 63 di 0x0800FC00)
#define FLASH_SAVE_ADDR     0x0800FC00UL
#define FLASH_PAGE_SIZE     1024U
#define ECU_MAGIC           0x45464931UL

const uint8_t TPS_AXIS[TPS_LEN] = {
  0, 2, 5, 10, 15, 20, 25, 30, 35, 40, 45,
  50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100
};

const uint16_t RPM_AXIS[RPM_LEN] = {
  1000, 1250, 1500, 1750, 2000, 2250, 2500, 2750, 3000, 3250,
  3500, 3750, 4000, 4250, 4500, 4750, 5000, 5250, 5500, 5750,
  6000, 6250, 6500, 6750, 7000, 7250, 7500, 7750, 8000, 8250,
  8500, 8750, 9000, 9250, 9500, 9750, 10000, 10250, 10500, 10750,
  11000, 11250, 11500, 11750, 12000, 12250, 12500, 12750, 13000, 13250,
  13500, 13750, 14000, 14250, 14500, 14750, 15000
};

struct EcuConfig {
  uint32_t magic;
  uint16_t revLimiterRpm;
  uint16_t crankingPulseUs;
  uint16_t dwellTimeUs;
  uint16_t injDeadTimeUs;
  uint16_t tpsAdcMin;
  uint16_t tpsAdcMax;
  int8_t   ignTrimDeg;
  int16_t  fuelTrimPct;
  uint16_t fuelMap[TPS_LEN][RPM_LEN];
  int8_t   ignMap[TPS_LEN][RPM_LEN];
};

EcuConfig ecu;

volatile uint32_t lastToothTimeUs = 0;
volatile uint32_t prevToothDtUs   = 0;
volatile uint32_t usPerDegree     = 0;
volatile uint8_t  toothCount      = 0;
volatile bool     syncOk          = false;
volatile uint16_t currentRpm      = 0;
volatile uint8_t  ignState        = 0;

uint16_t rawTpsAdc      = 0;
uint8_t  currentTpsPct  = 0;
uint16_t rawEotAdc      = 0;
uint16_t rawO2Adc       = 0;
int8_t   targetIgnDeg   = 15;
uint16_t targetFuelUs   = 2000;

HardwareTimer *ignTimer = new HardwareTimer(TIM2);
HardwareTimer *injTimer = new HardwareTimer(TIM3);

void loadDefaultMaps() {
  ecu.magic           = ECU_MAGIC;
  ecu.revLimiterRpm   = 13500;
  ecu.crankingPulseUs = 4500;
  ecu.dwellTimeUs     = 2800;
  ecu.injDeadTimeUs   = 800;
  ecu.tpsAdcMin       = 400;
  ecu.tpsAdcMax       = 3600;
  ecu.ignTrimDeg      = 0;
  ecu.fuelTrimPct     = 0;

  for (uint8_t t = 0; t < TPS_LEN; t++) {
    for (uint8_t r = 0; r < RPM_LEN; r++) {
      ecu.fuelMap[t][r] = 1800 + (TPS_AXIS[t] * 45) + (r * 20);
      int8_t baseI = 12 + (r / 3);
      if (baseI > 34) baseI = 34;
      if (TPS_AXIS[t] > 80 && baseI > 30) baseI = 30;
      ecu.ignMap[t][r] = baseI;
    }
  }
}

bool loadFromFlash() {
  const EcuConfig *stored = (const EcuConfig *)FLASH_SAVE_ADDR;
  if (stored->magic != ECU_MAGIC) return false;
  if (sizeof(EcuConfig) > (FLASH_PAGE_SIZE * 5)) return false;
  memcpy(&ecu, stored, sizeof(EcuConfig));
  return true;
}

bool burnToFlash() {
  ecu.magic = ECU_MAGIC;
  const uint32_t *src = (const uint32_t *)&ecu;
  uint32_t words = (sizeof(EcuConfig) + 3U) / 4U;
  uint32_t pages = ((words * 4U) + FLASH_PAGE_SIZE - 1U) / FLASH_PAGE_SIZE;

  __disable_irq();
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR | FLASH_FLAG_PGERR);

  for (uint32_t p = 0; p < pages; p++) {
    FLASH_EraseInitTypeDef eraseInit;
    uint32_t pageError = 0;
    eraseInit.TypeErase   = FLASH_TYPEERASE_PAGES;
    eraseInit.PageAddress = FLASH_SAVE_ADDR + (p * FLASH_PAGE_SIZE);
    eraseInit.NbPages     = 1;
    if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK) {
      HAL_FLASH_Lock();
      __enable_irq();
      return false;
    }
  }

  for (uint32_t i = 0; i < words; i++) {
    uint32_t addr = FLASH_SAVE_ADDR + (i * 4U);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, src[i]) != HAL_OK) {
      HAL_FLASH_Lock();
      __enable_irq();
      return false;
    }
  }

  HAL_FLASH_Lock();
  __enable_irq();
  return true;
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
  if (val >= TPS_AXIS[TPS_LEN - 1]) { idx = TPS_LEN - 2; frac = 1.0f; return; }
  for (uint8_t i = 0; i < TPS_LEN - 1; i++) {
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
  findAxisIndex(rpm, RPM_AXIS, RPM_LEN, rIdx, rFrac);

  float f00 = ecu.fuelMap[tIdx][rIdx], f10 = ecu.fuelMap[tIdx + 1][rIdx];
  float f01 = ecu.fuelMap[tIdx][rIdx + 1], f11 = ecu.fuelMap[tIdx + 1][rIdx + 1];
  float f0 = f00 + (f10 - f00) * tFrac, f1 = f01 + (f11 - f01) * tFrac;
  outFuel = (uint16_t)(f0 + (f1 - f0) * rFrac);

  float i00 = ecu.ignMap[tIdx][rIdx], i10 = ecu.ignMap[tIdx + 1][rIdx];
  float i01 = ecu.ignMap[tIdx][rIdx + 1], i11 = ecu.ignMap[tIdx + 1][rIdx + 1];
  float i0 = i00 + (i10 - i00) * tFrac, i1 = i01 + (i11 - i01) * tFrac;
  outIgn = (int8_t)roundf(i0 + (i1 - i0) * rFrac);
}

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
  uint32_t dt = now - lastToothTimeUs;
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
      if (toothCount > TEETH_PHYSICAL) syncOk = false;
    }
    usPerDegree = dt / 30;
    prevToothDtUs = dt;
  }

  if (!syncOk || usPerDegree == 0) return;
  uint32_t rpmCalc = 166667UL / usPerDegree;
  uint16_t rawRpm = (rpmCalc > 25000) ? 25000 : (uint16_t)rpmCalc;
  currentRpm = (currentRpm == 0) ? rawRpm : (uint16_t)(((uint32_t)rawRpm * 3 + currentRpm) / 4);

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
      ignState = 1;
      ignTimer->pause();
      ignTimer->setOverflow(usToSpark - ecu.dwellTimeUs, MICROSEC_FORMAT);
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
    Serial1.print("STAT,");
    Serial1.print(currentRpm); Serial1.print(",");
    Serial1.print(currentTpsPct); Serial1.print(",");
    Serial1.print(targetFuelUs); Serial1.print(",");
    Serial1.print(targetIgnDeg); Serial1.print(",");
    Serial1.print(syncOk ? 1 : 0); Serial1.print(",");
    Serial1.println(rawTpsAdc);
  } else if (cmd == "GET_TPS_ADC") {
    Serial1.print("TPS_ADC,");
    Serial1.println(rawTpsAdc);
  } else if (cmd == "SAVE_TPS_MIN") {
    ecu.tpsAdcMin = rawTpsAdc;
    Serial1.print("OK_TPS_MIN,");
    Serial1.println(ecu.tpsAdcMin);
  } else if (cmd == "SAVE_TPS_MAX") {
    ecu.tpsAdcMax = rawTpsAdc;
    Serial1.print("OK_TPS_MAX,");
    Serial1.println(ecu.tpsAdcMax);
  } else if (cmd == "BURN") {
    if (burnToFlash()) Serial1.println("OK_BURN");
    else Serial1.println("ERR_BURN");
  } else if (cmd.startsWith("GET_CELL,")) {
    int c1 = cmd.indexOf(','), c2 = cmd.indexOf(',', c1 + 1);
    uint8_t t = cmd.substring(c1 + 1, c2).toInt();
    uint8_t r = cmd.substring(c2 + 1).toInt();
    if (t < TPS_LEN && r < RPM_LEN) {
      Serial1.print("CELL,");
      Serial1.print(t); Serial1.print(",");
      Serial1.print(r); Serial1.print(",");
      Serial1.print(ecu.fuelMap[t][r]); Serial1.print(",");
      Serial1.println(ecu.ignMap[t][r]);
    }
  } else if (cmd.startsWith("SET_FUEL,")) {
    int c1 = cmd.indexOf(','), c2 = cmd.indexOf(',', c1 + 1), c3 = cmd.indexOf(',', c2 + 1);
    uint8_t t = cmd.substring(c1 + 1, c2).toInt();
    uint8_t r = cmd.substring(c2 + 1, c3).toInt();
    uint16_t v = cmd.substring(c3 + 1).toInt();
    if (t < TPS_LEN && r < RPM_LEN) {
      ecu.fuelMap[t][r] = v;
      Serial1.println("OK_RAM_FUEL");
    }
  } else if (cmd.startsWith("SET_IGN,")) {
    int c1 = cmd.indexOf(','), c2 = cmd.indexOf(',', c1 + 1), c3 = cmd.indexOf(',', c2 + 1);
    uint8_t t = cmd.substring(c1 + 1, c2).toInt();
    uint8_t r = cmd.substring(c2 + 1, c3).toInt();
    int8_t v = (int8_t)cmd.substring(c3 + 1).toInt();
    if (t < TPS_LEN && r < RPM_LEN && v >= -20 && v <= 60) {
      ecu.ignMap[t][r] = v;
      Serial1.println("OK_RAM_IGN");
    }
  } else if (cmd.startsWith("SET_CFG,")) {
    int c1 = cmd.indexOf(','), c2 = cmd.indexOf(',', c1 + 1), c3 = cmd.indexOf(',', c2 + 1);
    int c4 = cmd.indexOf(',', c3 + 1), c5 = cmd.indexOf(',', c4 + 1);
    ecu.revLimiterRpm = cmd.substring(c1 + 1, c2).toInt();
    ecu.dwellTimeUs   = cmd.substring(c2 + 1, c3).toInt();
    ecu.injDeadTimeUs = cmd.substring(c3 + 1, c4).toInt();
    ecu.tpsAdcMin     = cmd.substring(c4 + 1, c5).toInt();
    ecu.tpsAdcMax     = cmd.substring(c5 + 1).toInt();
    Serial1.println("OK_RAM_CFG");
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

  if (!loadFromFlash()) {
    loadDefaultMaps();
  }

  Serial1.setRx(PA10);
  Serial1.setTx(PA9);
  Serial1.begin(115200);

  ignTimer->attachInterrupt(onIgnTimer);
  injTimer->attachInterrupt(onInjTimer);

  pinMode(PIN_CKP, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_CKP), onCrankPulse, RISING);
}

unsigned long lastSensorMs = 0, lastLedMs = 0;

void loop() {
  unsigned long nowMs = millis();

  if (nowMs - lastSensorMs >= 10) {
    lastSensorMs = nowMs;
    rawTpsAdc = analogRead(PIN_TPS);
    rawEotAdc = analogRead(PIN_EOT);
    rawO2Adc  = analogRead(PIN_O2);

    if (rawTpsAdc <= ecu.tpsAdcMin) {
      currentTpsPct = 0;
    } else if (rawTpsAdc >= ecu.tpsAdcMax) {
      currentTpsPct = 100;
    } else if (ecu.tpsAdcMax > ecu.tpsAdcMin) {
      currentTpsPct = (uint8_t)(((uint32_t)(rawTpsAdc - ecu.tpsAdcMin) * 100UL) / (ecu.tpsAdcMax - ecu.tpsAdcMin));
    }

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
    if (rawEotAdc > 2500) fuelCalc += (fuelCalc * 15) / 100;
    fuelCalc += (fuelCalc * ecu.fuelTrimPct) / 100;
    fuelCalc += ecu.injDeadTimeUs;

    targetFuelUs = (fuelCalc < 0) ? 0 : (uint16_t)fuelCalc;
    targetIgnDeg = baseIgn;
  }

  while (Serial1.available()) {
    char c = (char)Serial1.read();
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
