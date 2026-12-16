#pragma once
// net = the WiFi link between the car and the base.
//
// The big picture:
//   PC page  <--USB cable-->  base (ESP32-C3)  <--WiFi LR-->  car (ESP32-S3, this code)
//
// - The base makes its own small WiFi network (a "hotspot", like a phone hotspot).
//   No router and no internet are involved: it is just these two boards.
// - The car joins that network, just like a phone joins a home WiFi.
//   In WiFi words: the base is the "access point", the car is a "station".
// - Every device on a network has an IP address (like a house address).
//   The base is always 192.168.4.1. The car gets a free one from the base
//   automatically when it joins (that is called DHCP), usually 192.168.4.2.
// - A "port" is a number that picks which program at that address gets the message
//   (like a flat number inside a house). We use two:
//     4210: car -> base, sensor data
//     4211: base -> car, keys and commands
//
// Messages are sent with UDP. UDP = "fire and forget":
//   + very fast, no setup, nothing waits
//   - no check that it arrived; a lost packet is simply gone (never resent)
//   This is fine here: new data / the next key repeat comes a moment later anyway.
//
// FTM (Fine Timing Measurement) = WiFi distance measuring.
//   The car sends special WiFi frames to the base and times how long the answers take.
//   Radio travels at the speed of light (30 cm per nanosecond), so time -> distance.
//   The base must have "FTM responder" switched on (it does, in its code).
//
// The WiFi itself (radio, retries, reconnecting) is run by the ESP32 in the background,
// on the other CPU core (core 0). Our loop() on core 1 only hands messages over.

#include <Arduino.h>

// Hotspot name (SSID) and password. Must be exactly the same as in the base code,
// otherwise the car can never join. WiFi passwords need at least 8 characters.
// Both sides run ESP Long Range mode only (WiFi.enableLongRange), so a phone or PC can't see
// the hotspot.
#define NET_SSID "car-base"
#define NET_PASS "yourpassword"

constexpr uint16_t NET_PORT = 4210;      // base listens on this port (data from the car)
constexpr uint16_t NET_CMD_PORT = 4211;  // car listens on this port (commands from the base)
// The base address 192.168.4.1 is set in net.cpp (it is the ESP32 hotspot default).

// FTM always reads too far by a fixed amount (time spent inside the chips, not in the air).
// To calibrate: put the boards exactly 1 m apart, look at "dist" on the PC,
// and set this to (shown value - 100). Example: shows 380 cm -> set 280.
constexpr int32_t FTM_OFFSET_CM = 0;

// Latest measured distance to the base in cm. -1 = no measurement yet.
// "volatile" = it is changed by the WiFi task, not by loop(), so the compiler
// must read it fresh every time instead of keeping an old copy.
extern volatile int32_t netDistCm;

// Call once in setup(). Starts joining the base hotspot and returns at once:
// the joining happens in the background (takes about 1-3 s). If the link drops
// (base unplugged, too far away), it keeps retrying by itself forever.
void netBegin();

// True = joined to the base, messages can be sent. False = not (yet) connected.
bool netConnected();

// WiFi signal strength in dBm (always negative). Closer to 0 = stronger:
//   -30 excellent, -60 good, -75 weak, -90 about to drop. 0 = not connected.
int netRssi();

// Build one text message with the sensor values and send it to the base.
// The message looks like:  encL:1234,encR:1230,rpmL:40.5,rpmR:40.1,rssi:-52,tof1:850,z1:...,v:12.10
//   name:value pairs, separated by commas. The PC page splits it up again.
// Always included: both encoder counts, both rpm, rssi (cheap to read, always useful).
// Only included if read since the last send: motor current, ToFs, colours, battery, compass, FTM.
//   (Every sensor has a "new" flag: reading sets it, sending clears it.)
// Each ToF also sends its middle 2 rows of zones: "z1:mm/mm/.../mm" (rows 3 and 4, 16 values).
// Returns false if not connected: then nothing is cleared, so the values go out next time.
bool netSendData();

// Same as netSendData(), but only sends if at least one sensor was read since the last send.
// Call this every loop(): whatever was read during the loop goes out right after.
// Returns false if nothing was new or not connected.
bool netSendNew();

// Fetch the next command the base sent us into buf, e.g. "w", "x", "!t3", "!p50".
// Returns how many characters it has, 0 = nothing waiting.
// Arriving packets wait in a small queue (about 6), so call it in a loop to get them all.
int netReadCommand(char *buf, int size);

// Start one FTM distance measurement. It runs in the background (~0.5 s) and the result
// lands in netDistCm. Call about once a second; calls while one is still running are ignored.
void netFtmStart();
