#include <Arduino.h>
#include "Recon.h"

// Commands from Raspberry Pi over USB serial
static const char CMD_FORWARD = 'f';
static const char CMD_LEFT = 'l';
static const char CMD_RIGHT = 'r';
static const char CMD_STOP = 's';

Recon robot;

static char current_cmd = CMD_STOP;
static unsigned long last_cmd_ms = 0;

// Lower is faster for these gaits. Tune on hardware.
static const float GAIT_PERIOD_MS = 520.0f;
static const unsigned long COMMAND_TIMEOUT_MS = 1200;

static void executeMotion(char cmd) {
  switch (cmd) {
    case CMD_FORWARD:
      // Keep each cycle short so heading corrections from Pi stay responsive.
      robot.walk(1, 1, GAIT_PERIOD_MS);
      break;
    case CMD_LEFT:
      robot.turnL(1, GAIT_PERIOD_MS);
      break;
    case CMD_RIGHT:
      robot.turnR(1, GAIT_PERIOD_MS);
      break;
    case CMD_STOP:
    default:
      robot.home();
      delay(30);
      break;
  }
}

static void readSerialCommands() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r' || c == ' ') {
      continue;
    }

    if (c == CMD_FORWARD || c == CMD_LEFT || c == CMD_RIGHT || c == CMD_STOP) {
      current_cmd = c;
      last_cmd_ms = millis();
      Serial.print("CMD:");
      Serial.println(c);
    }
  }
}

void setup() {
  Serial.begin(115200);
  robot.init();
  delay(400);
  robot.home();
  last_cmd_ms = millis();
}

void loop() {
  readSerialCommands();

  // Safety: stop if USB serial command stream is lost.
  if (millis() - last_cmd_ms > COMMAND_TIMEOUT_MS) {
    current_cmd = CMD_STOP;
  }

  executeMotion(current_cmd);
}
