#pragma once

#include <Arduino.h>

namespace robot_pins {

namespace motor {
constexpr uint8_t ENA = 21;
constexpr uint8_t ENB = 19;
constexpr uint8_t IN1 = 32;
constexpr uint8_t IN2 = 33;
constexpr uint8_t IN3 = 25;
constexpr uint8_t IN4 = 26;
}

namespace ir {
constexpr uint8_t LEFT_MOST = 23;
constexpr uint8_t LEFT_MIDDLE = 22;
constexpr uint8_t MIDDLE = 17;
constexpr uint8_t RIGHT_MIDDLE = 16;
constexpr uint8_t RIGHT_MOST = 13;

constexpr uint8_t ALL[5] = {
  LEFT_MOST,
  LEFT_MIDDLE,
  MIDDLE,
  RIGHT_MIDDLE,
  RIGHT_MOST
};
}

namespace encoder {
constexpr uint8_t L_C1 = 14;
constexpr uint8_t L_C2 = 27;
constexpr uint8_t R_C1 = 18;
constexpr uint8_t R_C2 = 5;
}

} // namespace robot_pins
