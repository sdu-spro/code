// Base: ESP32-C3 SuperMini on the computer's USB.
// Makes the hotspot the car joins (with FTM responder for distance), prints the car's UDP
// packets as lines on Serial (115200), and sends keys / commands from Serial to the car.
// PC view: pc/car_view.html opened from the PC, "Connect base" (Web Serial).
// Keys: 1 remote mode, 2 line follow mode, w forward, a/d pivot on one wheel, q/e forward arc,
// space stop, x force stop, r release. Resent every 100 ms.
// (s, z, c are passed on too, but the car is forward only: they stop it.)
// Lines starting with "!" are commands, sent to the car once (see car remote.cpp):
// "!t3" force reads, "!p50" remote speed, "!mi" / "!ti" restarts.
// Status lines start with '#' ("# car connected"), so the page can tell them from car data.

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// Must match the car's net.h
#define NET_SSID "car-base"
#define NET_PASS "yourpassword"  // min 8 characters
static const uint16_t NET_PORT = 4210;      // car -> base data
static const uint16_t NET_CMD_PORT = 4211;  // base -> car keys

static WiFiUDP udp;
static char buf[1500];        // one packet (car sends up to 1400)

static IPAddress carIp;       // learned from the car's packets
static bool carKnown = false; // a car packet came in the last CAR_LOST_MS
static uint32_t lastCarMs = 0;
static const uint32_t CAR_LOST_MS = 1500;  // car sends at least every 200 ms
static char key = ' ';        // current key, resent every 100 ms
static uint32_t lastKeyMs = 0;
static char cmd[16];          // "!..." line being typed (car reads at most 15 characters)
static int cmdLen = -1;       // -1 = not in a "!..." line

// Send one packet of text to the car: a "!..." command or a key
static void sendText(const char *text) {
  udp.beginPacket(carIp, NET_CMD_PORT);
  udp.print(text);
  udp.endPacket();
}

// Send the current key to the car
static void sendKey() {
  const char text[2] = {key, '\0'};
  sendText(text);
  lastKeyMs = millis();
}

// One character from the PC: a key, or part of a "!..." line
static void input(char c) {
  if (cmdLen >= 0) {  // "!..." line: collect until newline, send once
    if (c == '\n' || c == '\r') {
      cmd[cmdLen] = '\0';
      if (carKnown) sendText(cmd);
      cmdLen = -1;
    } else if (cmdLen < (int)sizeof(cmd) - 1) {
      cmd[cmdLen++] = c;
    }
    return;
  }
  if (c == '!') { cmd[0] = '!'; cmdLen = 1; return; }

  c = tolower(c);
  if (c && strchr("wasdqezc xr12", c)) {
    key = c;
    if (carKnown) sendKey();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);  // time to open the Serial Monitor

  // ESP Long Range: ~4x the range, 0.25-0.5 Mbit/s. Only ESP32s with LR on can join
  // (the car does it in net.cpp). Must come before softAP(), which applies it.
  WiFi.enableLongRange(true);

  // Hotspot: channel 1, visible, 1 client (the car), FTM responder on
  if (!WiFi.softAP(NET_SSID, NET_PASS, 1, 0, 1, true)) Serial.println("# hotspot failed");
  // WiFi.setTxPower(WIFI_POWER_8_5dBm);  // SuperMini: uncomment if the car can't connect

  udp.begin(NET_PORT);
  Serial.printf("# base ready: %s at %s port %u\n", NET_SSID, WiFi.softAPIP().toString().c_str(), NET_PORT);
}

void loop() {
  uint32_t now = millis();

  // Car data: print each packet as one line, remember the car's IP
  int len = udp.parsePacket();
  if (len > 0) {
    carIp = udp.remoteIP();
    lastCarMs = now;
    if (!carKnown) {
      carKnown = true;
      Serial.println("# car connected");
    }
    len = udp.read(buf, sizeof(buf) - 1);
    buf[len > 0 ? len : 0] = '\0';
    Serial.println(buf);
  }
  if (carKnown && now - lastCarMs > CAR_LOST_MS) {
    carKnown = false;
    Serial.println("# car not connected");
  }

  // Keys from the PC
  while (Serial.available()) input(Serial.read());

  // Resend every 100 ms: the car stops if it hears nothing for 500 ms
  if (carKnown && now - lastKeyMs >= 100) sendKey();
}
