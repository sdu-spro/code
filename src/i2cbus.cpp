#include "i2cbus.h"

#include <Arduino.h>
#include <Wire.h>

#include <Adafruit_INA219.h>
#include <Adafruit_LIS2MDL.h>
#include <DFRobot_TCS34725.h>
#include <SparkFun_VL53L5CX_Library.h>

#include "pins.h"

// Bus of each sensor (from pins.h)
static const int8_t tofBus[6] = {BUS_TOF1, BUS_TOF2, BUS_TOF3, BUS_TOF4, BUS_TOF5, BUS_TOF6};
static const int8_t colorBus[5] = {BUS_COLOR1, BUS_COLOR2, BUS_COLOR3, BUS_COLOR4, BUS_COLOR5};

// Sensor objects, and whether each one started
static SparkFun_VL53L5CX tof[6];
static VL53L5CX_ResultsData tofData;  // shared read buffer
static DFRobot_TCS34725 color[5];
static Adafruit_INA219 ina(ADDR_INA);
static Adafruit_LIS2MDL mag;

static bool tofOk[6], colorOk[5], inaOk, magOk;

static int8_t currentBus = -1;  // -1 = none selected

// Latest sensor values (declared in i2cbus.h)
int16_t tofMm[6][64];
int16_t tofCentre[6];
uint16_t colR[5], colG[5], colB[5], colC[5];
float busV, busMa;
float magX, magY, magZ;
bool tofNew[6], colorNew[5], inaNew, magNew;

// Write a channel mask to one mux (bit n = channel n on, 0 = all off)
static bool muxWrite(uint8_t muxAddr, uint8_t mask) {
  Wire.beginTransmission(muxAddr);
  Wire.write(mask);
  return Wire.endTransmission() == 0;
}

void i2cBegin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);  // 400 kHz, all devices support it
  muxWrite(MUX_A_ADDR, 0);  // all channels off
  muxWrite(MUX_B_ADDR, 0);
  currentBus = -1;
}

bool i2cSelect(int8_t bus) {
  if (bus < 0 || bus > 15) return false;  // -1 = not set in pins.h
  if (bus == currentBus) return true;     // already selected

  uint8_t mask = 1 << (bus % 8);
  bool ok;
  if (bus < 8) {
    ok = muxWrite(MUX_B_ADDR, 0);      // other mux off first,
    ok &= muxWrite(MUX_A_ADDR, mask);  // or two 0x29 devices collide
  } else {
    ok = muxWrite(MUX_A_ADDR, 0);
    ok &= muxWrite(MUX_B_ADDR, mask);
  }

  currentBus = ok ? bus : -1;
  return ok;
}

void i2cOff() {
  muxWrite(MUX_A_ADDR, 0);
  muxWrite(MUX_B_ADDR, 0);
  currentBus = -1;
}

void sensorsBegin() {
  for (int i = 0; i < 6; i++) {
    if (!i2cSelect(tofBus[i])) continue;  // bus not set: skip
    tofOk[i] = tof[i].begin(ADDR_TOF) &&
               tof[i].setResolution(64) &&      // 8x8 zones
               tof[i].setRangingFrequency(15) &&  // 15 Hz (max for 8x8)
               tof[i].startRanging();
  }

  for (int i = 0; i < 5; i++) {
    if (!i2cSelect(colorBus[i])) continue;
    colorOk[i] = color[i].begin() == 0;
  }

  if (i2cSelect(BUS_INA)) {
    inaOk = ina.begin();
  }

  if (i2cSelect(BUS_MAG)) {
    magOk = mag.begin(ADDR_MAG);
  }
}

// Average of the 4 middle zones of an 8x8 frame (row 3/4, col 3/4)
static int16_t centreOf(const int16_t mm[64]) {
  return (mm[27] + mm[28] + mm[35] + mm[36]) / 4;
}

void tofRead(uint8_t n) {
  if (n < 1 || n > 6 || !tofOk[n - 1]) return;
  i2cSelect(tofBus[n - 1]);
  if (!tof[n - 1].isDataReady()) return;               // no new frame yet
  if (!tof[n - 1].getRangingData(&tofData)) return;
  memcpy(tofMm[n - 1], tofData.distance_mm, sizeof(tofMm[0]));
  tofCentre[n - 1] = centreOf(tofMm[n - 1]);
  tofNew[n - 1] = true;
}

void colorRead(uint8_t n) {
  if (n < 1 || n > 5 || !colorOk[n - 1]) return;
  i2cSelect(colorBus[n - 1]);
  color[n - 1].getRGBC(&colR[n - 1], &colG[n - 1], &colB[n - 1], &colC[n - 1]);
  colorNew[n - 1] = true;
}

void inaRead() {
  if (!inaOk) return;
  i2cSelect(BUS_INA);
  busV = ina.getBusVoltage_V();
  busMa = ina.getCurrent_mA();
  inaNew = true;
}

void magRead() {
  if (!magOk) return;
  i2cSelect(BUS_MAG);
  sensors_event_t e;
  mag.getEvent(&e);
  magX = e.magnetic.x;
  magY = e.magnetic.y;
  magZ = e.magnetic.z;
  magNew = true;
}

void sensorsReadAll() {
  uint32_t start = millis();
  for (uint8_t n = 1; n <= 6; n++) {
    while (!tofNew[n - 1] && millis() - start < 200) tofRead(n);  // wait for its first frame
  }
  for (uint8_t n = 1; n <= 5; n++) colorRead(n);  // ~3 ms each
  inaRead();
  magRead();
}
