// Board-level configuration. Values marked TBD are placeholders that must be
// set from the real hardware before anything moves.
#pragma once

#include <stdint.h>

namespace config {

constexpr uint32_t kSerialBaud = 115200;

// Motors are disabled if the laptop sends nothing for this long.
constexpr uint32_t kWatchdogTimeoutMs = 200;

// TBD: pin assignments, encoder resolution, driver limits and load cell
// calibration are set once the parts are chosen.

}  // namespace config
