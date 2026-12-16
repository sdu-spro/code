#include "i2cbus.h"

#include <Arduino.h>
#include <Wire.h>

#include <Adafruit_INA219.h>
#include <Adafruit_LIS2MDL.h>
#include <DFRobot_TCS34725.h>
#include <SparkFun_VL53L5CX_Library.h>

#include "mag_cal.h"  // compass calibration values
#include "pins.h"  // includes the bus of each sensor: TOF_BUS, COLOR_BUS, BUS_INA, BUS_MAG

// Colour sensor exposure: 24 ms (max count 10240) at 16x gain. Saturated (clear ~10240)? Lower the gain.
static constexpr eIntegrationTime_t COLOR_TIME = TCS34725_INTEGRATIONTIME_24MS;
static constexpr eGain_t COLOR_GAIN = TCS34725_GAIN_16X;

// Sensor objects, and whether each one started
static SparkFun_VL53L5CX tof[NUM_TOF];
static VL53L5CX_ResultsData tofData;  // shared read buffer
static DFRobot_TCS34725 color[NUM_COLOR];
static Adafruit_INA219 ina(ADDR_INA);
static Adafruit_LIS2MDL mag;

static bool tofOk[NUM_TOF], colorOk[NUM_COLOR], inaOk, magOk;

static int8_t currentBus = -1;  // -1 = none selected

// Latest sensor values (declared in i2cbus.h)
int16_t tofMm[NUM_TOF][64];
int16_t tofCentre[NUM_TOF];
uint16_t colR[NUM_COLOR], colG[NUM_COLOR], colB[NUM_COLOR], colC[NUM_COLOR];
float busV, busMa;
float magX, magY, magZ;
bool tofNew[NUM_TOF], colorNew[NUM_COLOR], inaNew, magNew;

// Write a channel mask to one mux (bit n = channel n on, 0 = all off)
static bool muxWrite(uint8_t muxAddr, uint8_t mask) {
  Wire.beginTransmission(muxAddr);
  Wire.write(mask);
  return Wire.endTransmission() == 0;
}

// Channels whose device holds SDA/SCL low: selecting them kills the whole bus, so never again
static bool busStuck[16];

// Start (or restart) the ESP's I2C controller on SDA/SCL
static void wireStart() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(20);  // ms per transfer: a stuck line fails fast instead of hanging
  gpio_pullup_en((gpio_num_t)PIN_I2C_SDA);  // ESP's internal ~45 kOhm pull-ups: the PCB has none
  gpio_pullup_en((gpio_num_t)PIN_I2C_SCL);
}

// Both muxes' ~RESET pins (LOW = held in reset)
static const uint8_t muxResetPins[] = {PIN_MUX_RESET1, PIN_MUX_RESET2};

static void muxResetWrite(uint8_t level) {
  for (uint8_t pin : muxResetPins) digitalWrite(pin, level);
}

// Pulse both muxes' ~RESET (all channels off, frees a bus held low by a downstream device),
// then restart the I2C controller too: after a run of timeouts it can stay stuck.
static void muxReset() {
  muxResetWrite(LOW);
  delayMicroseconds(10);
  muxResetWrite(HIGH);
  delayMicroseconds(10);
  Wire.end();
  wireStart();
  currentBus = -1;
}

// Both muxes: all channels off
void i2cOff() {
  muxWrite(MUX_A_ADDR, 0);
  muxWrite(MUX_B_ADDR, 0);
  currentBus = -1;
}

// Does a device ACK at this address on the bus as it is now?
static bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void i2cBegin() {
  // Release both muxes from reset (their ~RESET pins have no pull-up on the PCB)
  for (uint8_t pin : muxResetPins) pinMode(pin, OUTPUT);
  muxResetWrite(HIGH);
  delay(1);

  wireStart();  // Wire at I2C_FREQ, internal pull-ups
  i2cOff();     // all channels off
}

bool i2cSelect(int8_t bus) {
  if (bus == currentBus) return true;     // already selected
  if (bus == BUS_MAIN) {                  // device straight on SDA/SCL: no mux needed,
    i2cOff();                             // just close every channel so nothing collides
    currentBus = BUS_MAIN;
    return true;
  }
  if (bus < 0 || bus > 15) return false;  // -1 = not set in pins.h

  if (busStuck[bus]) return false;        // this channel locks the bus up (found below)

  uint8_t mask = 1 << (bus % 8);
  uint8_t mux = bus < 8 ? MUX_A_ADDR : MUX_B_ADDR;
  uint8_t other = bus < 8 ? MUX_B_ADDR : MUX_A_ADDR;
  // Other mux off first, or two 0x29 devices collide. Only the target mux must answer:
  // a missing other mux has no channel on anyway (so one mux alone still works).
  muxWrite(other, 0);
  bool ok = muxWrite(mux, mask);
  if (!ok) {                              // no answer: recover the bus once and try again
    muxReset();
    muxWrite(other, 0);
    ok = muxWrite(mux, mask);
  }
  if (ok && !probe(mux)) {                // channel on, now the bus is dead: something holds it low
    busStuck[bus] = true;                 // never select it again
    muxReset();
    return false;
  }

  currentBus = ok ? bus : -1;
  return ok;
}

// Start ToF i (0..NUM_TOF-1): firmware upload (~86 KB), 8x8, 15 Hz.
// The upload runs at TOF_START_FREQ: ~9 s at 100 kHz, ~2-3 s at 400 kHz. While its channel is
// open the ToF board's own 2.2k pull-ups reach the main bus through the mux, which makes the
// faster clock possible. Fails at the fast clock but the ToF is there: tried again at I2C_FREQ.
static constexpr uint32_t TOF_START_FREQ = 400000;
static bool tofFast[NUM_TOF];  // started at TOF_START_FREQ: its frames are read at that clock too

static bool tofInit(int i) {
  return tof[i].begin(ADDR_TOF) &&
         tof[i].setResolution(64) &&        // 8x8 zones
         tof[i].setRangingFrequency(15) &&  // 15 Hz (max for 8x8)
         tof[i].startRanging();
}

static bool tofStart(int i) {
  if (!i2cSelect(TOF_BUS[i]) || !probe(ADDR_TOF)) return false;  // no bus, or nothing there: skip at once
  Wire.setClock(TOF_START_FREQ);
  tofOk[i] = tofFast[i] = tofInit(i);
  Wire.setClock(I2C_FREQ);
  if (!tofOk[i]) {  // failed at the fast clock: again at the normal one
    muxReset();
    if (i2cSelect(TOF_BUS[i])) tofOk[i] = tofInit(i);
  }
  return tofOk[i];
}

void tofRetry() {
  for (int i = 0; i < NUM_TOF; i++)
    if (!tofOk[i]) tofStart(i);
}

// Every 20 ms: read the next running ToF (one per call, so the loop stays quick): each ToF
// about every 100 ms, so the page always has fresh values, in remote mode too.
void tofUpdate() {
  static uint32_t lastRead;
  static uint8_t next;
  uint32_t now = millis();
  if (now - lastRead < 20) return;
  lastRead = now;
  for (int k = 0; k < NUM_TOF; k++) {  // next one that is running
    next = (next + 1) % NUM_TOF;
    if (tofOk[next]) { tofRead(next + 1); break; }
  }
}

void sensorsBegin() {
  for (int i = 0; i < NUM_TOF; i++) tofStart(i);

  for (int i = 0; i < NUM_COLOR; i++) {
    if (!i2cSelect(COLOR_BUS[i])) continue;
    colorOk[i] = color[i].begin() == 0;
    if (colorOk[i]) {  // library default (2.4 ms, 1x) reads only ~15 over the floor: far too little
      color[i].setIntegrationtime(COLOR_TIME);
      color[i].setGain(COLOR_GAIN);
    }
  }

  if (i2cSelect(BUS_INA)) inaOk = ina.begin();

  magBegin();
}

// Average of the valid ones of the 4 middle zones of an 8x8 frame (row 3/4, col 3/4), 0 = none
static int16_t centreOf(const int16_t mm[64]) {
  int sum = 0, n = 0;
  for (int z : {27, 28, 35, 36})
    if (mm[z] > 0) { sum += mm[z]; n++; }
  return n ? sum / n : 0;
}

// Is zone z's distance real? The sensor gives a distance for every zone, also when it saw
// nothing there or the measurement failed: that number is noise. Status 5 = valid,
// 6 and 9 = valid but less sure (ST UM2884); anything else, or no target, = not usable.
static bool zoneValid(int z) {
  if (tofData.nb_target_detected[z] == 0) return false;
  uint8_t s = tofData.target_status[z];
  return s == 5 || s == 6 || s == 9;
}

void tofRead(uint8_t n) {
  if (n < 1 || n > NUM_TOF || !tofOk[n - 1]) return;
  int i = n - 1;
  if (!i2cSelect(TOF_BUS[i])) return;
  if (tofFast[i]) Wire.setClock(TOF_START_FREQ);  // frame read ~4x quicker
  bool got = tof[i].isDataReady() && tof[i].getRangingData(&tofData);  // no new frame yet = false
  if (tofFast[i]) Wire.setClock(I2C_FREQ);
  if (!got) return;
  for (int z = 0; z < 64; z++) tofMm[i][z] = zoneValid(z) ? tofData.distance_mm[z] : 0;  // 0 = no target
  tofCentre[i] = centreOf(tofMm[i]);
  tofNew[i] = true;
}

void colorRead(uint8_t n) {
  if (n < 1 || n > NUM_COLOR || !colorOk[n - 1]) return;
  if (!i2cSelect(COLOR_BUS[n - 1])) return;
  // Own read instead of the library's getRGBC(), which waits one whole integration time after
  // reading (24 ms each). The sensor measures continuously: this gets the last finished result.
  // Registers 0x14..0x1B = clear, red, green, blue, 16 bit each, low byte first.
  Wire.beginTransmission(ADDR_COLOR);
  Wire.write(0x80 | 0x20 | 0x14);  // command bit + auto-increment, from CDATAL
  if (Wire.endTransmission() != 0 || Wire.requestFrom(ADDR_COLOR, (uint8_t)8) != 8) return;
  uint8_t b[8];
  for (uint8_t &x : b) x = Wire.read();
  colC[n - 1] = b[0] | b[1] << 8;
  colR[n - 1] = b[2] | b[3] << 8;
  colG[n - 1] = b[4] | b[5] << 8;
  colB[n - 1] = b[6] | b[7] << 8;
  colorNew[n - 1] = true;
}

void inaRead() {
  if (!inaOk || !i2cSelect(BUS_INA)) return;
  busV = ina.getBusVoltage_V();
  busMa = ina.getCurrent_mA();
  inaNew = true;
}

// ---- compass (LIS2MDL) on J12 ----
float magHeading;

static float wrap360(float a) {
  a = fmodf(a, 360);
  return a < 0 ? a + 360 : a;
}

// Raw uT -> corrected uT (magX/Y/Z) and heading (deg, 0 north, 90 east), with mag_cal.h
static void magCalApply(const float raw[3]) {
  magX = (raw[0] - MAG_OFF_X) * MAG_SCALE_X;
  magY = (raw[1] - MAG_OFF_Y) * MAG_SCALE_Y;
  magZ = (raw[2] - MAG_OFF_Z) * MAG_SCALE_Z;
  // atan2 angle -> heading, then the leftover error per 45 deg, interpolated in between
  float a = wrap360(MAG_SIGN * atan2f(magY, magX) * 180 / PI - MAG_NORTH_DEG);
  int i0 = (int)(a / 45) % 8;
  float f = (a - i0 * 45) / 45;
  magHeading = wrap360(a + MAG_CORR[i0] * (1 - f) + MAG_CORR[(i0 + 1) % 8] * f);
}

bool magBegin() {
  magOk = i2cSelect(BUS_MAG) && probe(ADDR_MAG) && mag.begin(ADDR_MAG);
  return magOk;
}

void magRead() {
  if (!magOk || !i2cSelect(BUS_MAG)) return;
  sensors_event_t e;
  if (!mag.getEvent(&e)) return;
  const float raw[3] = {e.magnetic.x, e.magnetic.y, e.magnetic.z};
  magCalApply(raw);
  magNew = true;
}

void magUpdate() {
  static uint32_t last, lastTry;
  uint32_t now = millis();
  if (!magOk) {  // not found yet: try again every second, so plugging it in / fixing wires is seen
    if (now - lastTry < 1000) return;
    lastTry = now;
    magBegin();
    return;
  }
  if (now - last < 200) return;  // 5 Hz
  last = now;
  magRead();
}

void sensorsReadAll() {
  uint32_t start = millis();
  for (uint8_t n = 1; n <= NUM_TOF; n++) {
    while (!tofNew[n - 1] && millis() - start < 200) tofRead(n);  // wait for its first frame
  }
  for (uint8_t n = 1; n <= NUM_COLOR; n++) colorRead(n);  // ~3 ms each
  inaRead();
  magRead();
}
