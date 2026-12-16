// WiFi link to the base. Read net.h first: it explains hotspot, IP, port, UDP and FTM.

#include "net.h"

#include <WiFi.h>     // ESP32 WiFi: join a network, signal strength, FTM
#include <WiFiUdp.h>  // UDP: send and receive small messages

#include "encoder.h"  // encoder counts, rpm
#include "i2cbus.h"   // sensor values + their "new" flags
#include "motor.h"    // motor current values + their "new" flags
#include "linefollow.h"  // what the line follower sees and decides
#include "remote.h"   // lineFollowMode, forceStop

// A WiFiUDP object is one "mailbox" for UDP messages. We use two:
static WiFiUDP udp;     // outgoing: sends sensor data to the base
static WiFiUDP cmdUdp;  // incoming: listens on NET_CMD_PORT for commands from the base

// Where the base is. An ESP32 hotspot always gives itself 192.168.4.1.
static const IPAddress baseIp(192, 168, 4, 1);

// A ToF sees an 8x8 grid of zones (rows 0..7). We send only rows 3 and 4 (the middle),
// which is what is straight ahead. Zone number = row * 8 + column, so row 3 starts at zone 24.
static const int ZONE_ROW_FROM = 3;

// FTM bookkeeping.
// "volatile" because onFtmReport() below changes them from the WiFi task, not from loop().
static volatile bool ftmBusy = false;  // true while a measurement is running
static uint32_t ftmStartMs = 0;        // when it was started (millis), for the 2 s timeout
static volatile bool distNew = false;  // a new distance arrived, not sent yet

volatile int32_t netDistCm = -1;  // latest distance in cm, -1 = none yet (declared in net.h)

// Called by the ESP32 when an FTM measurement has finished (good or bad).
// We never call this ourselves: netBegin() registers it with WiFi.onEvent().
// It runs in the Arduino event task (a separate background job), not inside loop(),
// so it must be short and only set variables.
static void onFtmReport(arduino_event_t *event) {
  wifi_event_ftm_report_t *r = &event->event_info.wifi_ftm_report;  // the measurement result
  if (r->status == FTM_STATUS_SUCCESS) {
    netDistCm = (int32_t)r->dist_est - FTM_OFFSET_CM;  // estimated distance in cm, minus the fixed error
    distNew = true;                                    // netSendData() will send it
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
    // Older ESP32 system versions hand us a block of raw measurement memory that we
    // must give back (free), or it leaks a little memory every second. Newer ones do it themselves.
    free(r->ftm_report_data);
#endif
  }
  ftmBusy = false;  // finished either way: the next measurement may start
}

void netBegin() {
  // ESP Long Range (LR): Espressif's own WiFi mode, about 4x the range of normal WiFi
  // but slower (0.25-0.5 Mbit/s, plenty for our ~1 kB packets). The base hotspot is LR too;
  // both sides must have it on or they can't see each other. Must come before WiFi.mode().
  WiFi.enableLongRange(true);
  WiFi.mode(WIFI_STA);         // be a station = join someone else's network (the base hotspot)
  WiFi.setAutoReconnect(true);  // if the link drops, rejoin by itself
  WiFi.onEvent(onFtmReport, ARDUINO_EVENT_WIFI_FTM_REPORT);  // "when an FTM result comes, call onFtmReport"
  WiFi.begin(NET_SSID, NET_PASS);  // start joining; returns at once, joining finishes in the background
  cmdUdp.begin(NET_CMD_PORT);      // open our mailbox: from now on packets to port 4211 are kept for us
}

bool netConnected() {
  return WiFi.status() == WL_CONNECTED;  // WL_CONNECTED = joined and got an IP address
}

int netRssi() {
  return netConnected() ? WiFi.RSSI() : 0;  // signal strength of the base, 0 if not joined
}

// ADD(...) appends text to the message, used only inside netSendData().
// It works like printf, but writes into buf at position n instead of printing:
//   ADD(",v:%.2f", busV)  ->  adds ",v:12.10" to the end and moves n forward.
// snprintf never writes past the end of buf, and the "if" stops adding once buf is full,
// so a too-long message is cut short instead of overwriting other memory.
#define ADD(...) if (n < (int)sizeof(buf)) n += snprintf(buf + n, sizeof(buf) - n, __VA_ARGS__)

bool netSendData() {
  // Not joined = nobody to send to. Return before clearing any "new" flags,
  // so those values are still sent once we are connected again.
  if (!netConnected()) return false;

  // The whole message is built here as text first, then sent as one packet.
  // 1400 bytes: everything at once is about 900, and one WiFi packet can carry ~1470.
  char buf[1400];
  int n = 0;  // how many characters are in buf so far

  // Always sent. Format codes: %ld = whole number (long), %.1f = number with 1 decimal, %d = int.
  // Encoders are hardware counters, always up to date, so no "new" flag needed.
  ADD("encL:%ld,encR:%ld,rpmL:%.1f,rpmR:%.1f,rssi:%d",
      (long)encoderCount(MOTOR_LEFT), (long)encoderCount(MOTOR_RIGHT),
      encoderRpm(MOTOR_LEFT), encoderRpm(MOTOR_RIGHT), netRssi());

  // Line follow mode: what the follower sees and decides, every packet (",lfs:0,lfp:-1.00,...")
  if (lineFollowMode && n < (int)sizeof(buf)) n += lineStatus(buf + n, sizeof(buf) - n);

  // From here on: each sensor is added only if its "new" flag is set
  // (it was read since the last send). After adding it, the flag is cleared
  // so the same reading is not sent twice.

  // Motor current sense, in mV (%lu = unsigned long)
  if (motorCsNew[MOTOR_LEFT])  { ADD(",csL:%lu", (unsigned long)motorCsMv[MOTOR_LEFT]);  motorCsNew[MOTOR_LEFT] = false; }
  if (motorCsNew[MOTOR_RIGHT]) { ADD(",csR:%lu", (unsigned long)motorCsMv[MOTOR_RIGHT]); motorCsNew[MOTOR_RIGHT] = false; }

  // ToFs. For ToF 1 this adds e.g. ",tof1:850,z1:900/880/860/850/850/860/880/900/..."
  //   tof1 = the centre distance in mm
  //   z1   = the 16 zones of rows 3 and 4 in mm, separated by '/'
  for (int i = 0; i < NUM_TOF; i++) {  // i = 0 is ToF 1
    if (!tofNew[i]) continue;          // not read: skip to the next ToF
    ADD(",tof%d:%d,z%d:", i + 1, tofCentre[i], i + 1);
    for (int z = ZONE_ROW_FROM * 8; z < ZONE_ROW_FROM * 8 + 16; z++) {  // zones 24..39
      ADD("%s%d", z > ZONE_ROW_FROM * 8 ? "/" : "", tofMm[i][z]);      // '/' before every value except the first
    }
    tofNew[i] = false;
  }

  // Colour sensors: raw red, green, blue and clear (overall brightness), e.g. ",c1r:120,c1g:200,c1b:90,c1c:410"
  for (int i = 0; i < NUM_COLOR; i++) {  // i = 0 is colour sensor 1
    if (!colorNew[i]) continue;
    ADD(",c%dr:%u,c%dg:%u,c%db:%u,c%dc:%u", i + 1, colR[i], i + 1, colG[i], i + 1, colB[i], i + 1, colC[i]);
    colorNew[i] = false;
  }

  if (inaNew)  { ADD(",v:%.2f,mA:%.0f", busV, busMa); inaNew = false; }                      // battery volts and mA
  if (magNew)  { ADD(",magX:%.1f,magY:%.1f,magZ:%.1f,hdg:%.1f", magX, magY, magZ, magHeading); magNew = false; }  // compass, in uT
  if (distNew) { ADD(",dist:%ld", (long)netDistCm); distNew = false; }                       // FTM distance, cm

  // Send it: open a packet to the base's data port, put the text in, send.
  udp.beginPacket(baseIp, NET_PORT);
  udp.print(buf);
  // endPacket() returns 1 when the WiFi accepted the packet for sending.
  // With UDP there is no "it arrived" answer, so this is as much as we can know.
  return udp.endPacket() == 1;
}

bool netSendNew() {
  // Is any "new" flag set? (|= means "becomes true if either is true")
  bool any = motorCsNew[MOTOR_LEFT] || motorCsNew[MOTOR_RIGHT] || inaNew || magNew || distNew;
  for (int i = 0; i < NUM_TOF; i++) any |= tofNew[i];
  for (int i = 0; i < NUM_COLOR; i++) any |= colorNew[i];
  // Nothing new = no packet at all. "&&" only calls netSendData() if any is true.
  return any && netSendData();
}

int netReadCommand(char *buf, int size) {
  // parsePacket() looks in our mailbox. It returns the size of the oldest waiting
  // packet (and makes it ready to read), or 0 if the mailbox is empty.
  if (cmdUdp.parsePacket() <= 0) return 0;

  // Copy the packet into buf. Read at most size - 1 characters to leave one place for '\0'.
  int len = cmdUdp.read(buf, size - 1);
  if (len < 0) len = 0;  // read error: treat as empty

  // C strings end with a '\0' character; without it strcmp/printf would run past the text.
  buf[len] = '\0';
  return len;
}


void netFtmStart() {
  if (!netConnected()) return;  // FTM needs to be joined to the base

  // One already running: wait for it. If no result came within 2 s (it got lost),
  // give up on it and start a new one anyway, so FTM never gets stuck.
  if (ftmBusy && millis() - ftmStartMs < 2000) return;

  // initiateFTM(frames, burst period, channel, base address):
  //   16 frames = how many timing frames to exchange (more = steadier, slower)
  //   2         = burst period in 100 ms steps = 200 ms
  //   WiFi.channel(), WiFi.BSSID() = the radio channel and hardware address of the
  //   hotspot we are joined to, i.e. measure the distance to the base.
  // Returns true if the measurement started; the result arrives later in onFtmReport().
  ftmBusy = WiFi.initiateFTM(16, 2, WiFi.channel(), WiFi.BSSID());
  ftmStartMs = millis();
}
