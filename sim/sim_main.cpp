// sim_main.cpp - runs the REAL arm_controller.ino on a PC, no arm needed.
//
// The Arduino, Wire, EEPROM and PCA9685 libraries are replaced by small
// stand-ins in stubs/. Time is simulated, so a 3 s move takes no real time.
//
// Build (from the repo folder, in the MSYS2 UCRT64 terminal or any g++):
//   g++ -std=gnu++17 -DSIM -Isim/stubs sim/sim_main.cpp ik.c -lm -o sim/arm_sim
// Run a script and save the log:
//   sim/arm_sim < sim/e_safety.txt > sim/e_safety_log.txt
//   sim/arm_sim < sim/g_workspace.txt > sim/g_workspace_log.txt
// Or type commands by hand:  sim/arm_sim     (Ctrl+C to quit)
//
// -DSIM only changes the elbow's IK_ZERO (see arm_controller.ino); every
// other line of the firmware is the same code that runs on the Nano.
//
// Input: one firmware command per line, exactly as in the Serial Monitor.
// Lines starting with @ control the simulation:
//   @wait MS        let MS milliseconds pass (the arm keeps moving)
//   @idle           let time pass until the current move has finished
//   @port usb|bt    send the next commands on USB (default) or the HC-05
//   @heartbeat on|off   send STATUS on bt every 1 s, like the voice PC
//                       (its STATE replies are not printed)
//   @button on|off  press / release the e-stop button (needs ESTOP_FITTED)
//   @angles         print the commanded servo angles
//   # anything      comment, printed so the log explains itself
// After each normal command the simulation runs 50 ms, so OK/ERR appear.

#include "Arduino.h"
#include "Wire.h"
#include "EEPROM.h"
#include <iostream>
#include <sstream>

unsigned long simMs = 0;
int simPin2 = LOW;
int simTicks[16];
SimSerial Serial("USB"), Serial1("BT");
TwoWire Wire;
EEPROMClass EEPROM;

#include "../arm_controller.ino"

static bool heartbeat = false;
static unsigned long nextBeat = 0;
static bool hideState = false;
static std::string pending;

// Print the firmware's output line by line with the simulated time.
static void flushOut() {
  pending += Serial.out;
  Serial.out.clear();
  Serial1.out.clear();            // same text goes to both ports
  size_t nl;
  while ((nl = pending.find('\n')) != std::string::npos) {
    std::string line = pending.substr(0, nl);
    pending.erase(0, nl + 1);
    if (hideState && line.rfind("STATE ", 0) == 0) { hideState = false; continue; }
    printf("[%7lu ms] %s\n", simMs, line.c_str());
  }
}

static void send(SimSerial& p, const std::string& s) {
  for (char c : s) p.in.push_back(c);
  p.in.push_back('\n');
}

static void step() {
  if (heartbeat && simMs >= nextBeat) {
    send(Serial1, "status");
    hideState = true;
    nextBeat = simMs + 1000;
  }
  loop();
  simMs++;
  flushOut();
}

static void runFor(unsigned long ms) { unsigned long end = simMs + ms; while (simMs < end) step(); }

int main() {
  setvbuf(stdout, NULL, _IONBF, 0);
  setup();
  flushOut();
  SimSerial* port = &Serial;
  std::string line;
  while (std::getline(std::cin, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    if (line[0] == '#') { printf("%s\n", line.c_str()); continue; }
    if (line[0] == '@') {
      std::istringstream ss(line.substr(1));
      std::string cmd, arg; ss >> cmd >> arg;
      if (cmd == "wait") runFor(strtoul(arg.c_str(), NULL, 10));
      else if (cmd == "idle") { unsigned long end = simMs + 60000; while (state == ST_MOVING && simMs < end) step(); runFor(5); }
      else if (cmd == "port") port = (arg == "bt") ? &Serial1 : &Serial;
      else if (cmd == "heartbeat") { heartbeat = (arg == "on"); nextBeat = simMs; }
      else if (cmd == "button") { simPin2 = (arg == "on") ? HIGH : LOW; if (simPin2) estopFlag = true; }
      else if (cmd == "angles") {
        printf("[%7lu ms] (sim) angles:", simMs);
        for (int j = 0; j < N; j++) printf(" %s=%.2f", NAMES[j], cur[j]);
        printf("\n");
      } else printf("(sim) unknown directive: %s\n", line.c_str());
      continue;
    }
    printf("[%7lu ms] >> %s%s\n", simMs, line.c_str(), port == &Serial1 ? "   (bt)" : "");
    send(*port, line);
    runFor(50);
  }
  return 0;
}
