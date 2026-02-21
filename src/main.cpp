#include "Vanguard.h"
#include "Compat.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <sys/select.h>
#include <unistd.h>

// Dictionary copied from Arduino Mark-2 logic.
#define FORWARD 'f'
#define BACKWARD 'b'
#define LEFT 'l'
#define RIGHT 'r'
#define STOP 's'
#define SIT 'i'

#define HEIGHTUP 'u'
#define HEIGHTDOWN 'v'

#define MOVEFORWARD 'w'
#define MOVEBACKWARD 'x'
#define MOVELEFT 'a'
#define MOVERIGHT 'd'

#define HANDWAVE 'e'
#define HANDSHAKE 'g'
#define DRIVEMODE 'h'

namespace {
Vanguard vanguard;

bool state = true;
char cmd = STOP;
bool check_service = false;
bool quit_requested = false;

float gait_period_ms = 520.0f;
int height_percent = 62;
std::string serial_buffer;

std::string trimLower(const std::string& raw) {
  std::string out = raw;
  std::transform(out.begin(), out.end(), out.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };
  while (!out.empty() && is_space(static_cast<unsigned char>(out.front()))) {
    out.erase(out.begin());
  }
  while (!out.empty() && is_space(static_cast<unsigned char>(out.back()))) {
    out.pop_back();
  }
  return out;
}

bool startsWith(const std::string& value, const std::string& prefix) {
  return value.rfind(prefix, 0) == 0;
}

bool parsePrefixedInt(const std::string& value, const std::string& prefix, int& out) {
  if (!startsWith(value, prefix)) {
    return false;
  }

  const std::string num = value.substr(prefix.size());
  if (num.empty()) {
    return false;
  }

  char* end = nullptr;
  const long parsed = std::strtol(num.c_str(), &end, 10);
  if (end == num.c_str() || *end != '\0') {
    return false;
  }

  out = static_cast<int>(parsed);
  return true;
}

void adjustHeightStep(bool up) {
  if (up) {
    height_percent += 5;
  } else {
    height_percent -= 5;
  }
  height_percent = constrain(height_percent, 0, 100);
  vanguard.adjustHeight(height_percent);
}

bool gaits(char current_cmd) {
  bool taken = true;
  switch (current_cmd) {
    case FORWARD:
      vanguard.walk(1, 1, gait_period_ms);
      break;
    case BACKWARD:
      vanguard.walk(0, 1, gait_period_ms);
      break;
    case RIGHT:
      vanguard.turnR(1, gait_period_ms);
      break;
    case LEFT:
      vanguard.turnL(1, gait_period_ms);
      break;
    case STOP:
      vanguard.home();
      break;
    case SIT:
      vanguard.sit();
      break;
    case MOVEFORWARD:
      // Pi build has no wheel pins, so wheel commands map to body gait commands.
      vanguard.walk(1, 1, gait_period_ms);
      break;
    case MOVEBACKWARD:
      vanguard.walk(0, 1, gait_period_ms);
      break;
    case MOVELEFT:
      vanguard.turnL(1, gait_period_ms);
      break;
    case MOVERIGHT:
      vanguard.turnR(1, gait_period_ms);
      break;
    case HANDWAVE:
      vanguard.hello(700);
      break;
    case HANDSHAKE:
      vanguard.hello(1100);
      break;
    case HEIGHTUP:
      adjustHeightStep(true);
      taken = false;
      break;
    case HEIGHTDOWN:
      adjustHeightStep(false);
      taken = false;
      break;
    case DRIVEMODE:
      vanguard.wheelmode();
      taken = false;
      break;
    default:
      taken = false;
  }
  return taken;
}

void handleCommandLine(const std::string& raw_line) {
  const std::string command = trimLower(raw_line);
  if (command.empty()) {
    return;
  }

  if (command == "f") cmd = FORWARD;
  else if (command == "b") cmd = BACKWARD;
  else if (command == "l") cmd = LEFT;
  else if (command == "r") cmd = RIGHT;
  else if (command == "s") cmd = STOP;
  else if (command == "w") cmd = MOVEFORWARD;
  else if (command == "x") cmd = MOVEBACKWARD;
  else if (command == "a") cmd = MOVELEFT;
  else if (command == "d") cmd = MOVERIGHT;
  else if (command == "h") cmd = DRIVEMODE;
  else if (command == "u") adjustHeightStep(true);
  else if (command == "v") adjustHeightStep(false);
  else {
    int value = 0;
    if (parsePrefixedInt(command, "xd,", value)) {
      (void)value;
    } else if (parsePrefixedInt(command, "yd,", value)) {
      (void)value;
    } else if (parsePrefixedInt(command, "zd,", value)) {
      const int mapped_percent = static_cast<int>(map(value, -85, -45, 0, 100));
      height_percent = constrain(mapped_percent, 0, 100);
      vanguard.adjustHeight(height_percent);
    } else if (parsePrefixedInt(command, "ls,", value)) {
      if (value > 0) {
        gait_period_ms = constrain(520.0f * (8.0f / static_cast<float>(value)), 180.0f, 2000.0f);
      }
    } else if (parsePrefixedInt(command, "ss,", value)) {
      (void)value;
    }
  }
}

void serialEvent() {
  while (true) {
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(STDIN_FILENO, &readfds);
    timeval tv = {0, 0};
    const int ready = select(STDIN_FILENO + 1, &readfds, nullptr, nullptr, &tv);
    if (ready <= 0 || !FD_ISSET(STDIN_FILENO, &readfds)) {
      break;
    }

    char c = '\0';
    const ssize_t n = read(STDIN_FILENO, &c, 1);
    if (n <= 0) {
      break;
    }

    state = !state;
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      handleCommandLine(serial_buffer);
      serial_buffer.clear();
      continue;
    }

    serial_buffer.push_back(c);
    if (serial_buffer.size() > 128) {
      serial_buffer.clear();
    }
  }
}
}  // namespace

int main() {
  vanguard.init();
  delay(300);
  vanguard.home();

  while (!quit_requested) {
    serialEvent();
    gaits(cmd);
  }

  vanguard.home();
  (void)check_service;
  (void)state;
  return 0;
}
