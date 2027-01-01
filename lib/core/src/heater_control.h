// Decides when the gas valve, blower, and exhaust fan run. No hardware access, so
// it can be tested on a PC: see test/test_heater.
//
// Call step() on every pass of the main loop, whether or not a reading changed.
#pragma once
#include <stdint.h>

// "Vent" is the exhaust gas temperature. An inline duct fan pulls the exhaust down and out
// a window, and gas that is too hot ruins that fan (DiversiTech 625-AF6: its one-use
// thermal fuse opens at 257°F, and no air temperature limit is published). Cycling the gas
// on this limit is how the heater is meant to run. The value comes from experience.
constexpr float VENT_MAX_F = 150;
// After an over-temperature trip, the vent must cool below this before the gas can return.
constexpr float VENT_RESUME_F = 128;
// The DS18B20 room sensors are only valid to 150°F, so stop a little sooner.
constexpr float ROOM_SENSOR_MAX_F = 145;
// Heat to this far above the setpoint before stopping.
constexpr float SEPARATION_F = 1;

// The blower starts this long after the gas, so it does not begin with cold air. Keep it
// short: without the blower, the vent has reached 125°F in about 40 seconds.
constexpr uint32_t BLOWER_DELAY_MS = 5000;
// Normal stop and Full Off: both fans clear the remaining heat and fumes for this long.
constexpr uint32_t COOLDOWN_MS = 30000;
// Stop caused by a fault: the vent reading may be wrong or missing, so run them longer.
constexpr uint32_t FAULT_COOLDOWN_MS = 300000;
// Readings normally arrive about every 1.5 s. Older than this means they can't be used.
constexpr uint32_t READING_MAX_AGE_MS = 10000;

// Limits for the cycle times that the web page can change.
constexpr uint32_t GAS_ON_MIN_MS = 60000;
constexpr uint32_t GAS_ON_MAX_MS = 900000;
constexpr uint32_t GAS_REST_MIN_MS = 30000;
constexpr uint32_t GAS_REST_MAX_MS = 600000;

// Same numbers as USER.SELECTED_MODE.
enum class Mode : uint8_t {
  Unoccupied = 1,
  Heat = 2,
  Off = 3,
  ExhaustOnly = 4,
  ForceFan = 5
};

enum class Fault : uint8_t {
  None,
  Starting,      // no complete set of readings since boot
  Stale,         // readings stopped arriving
  SensorStuck,   // readings stopped changing
  BoardSensor,   // on-board sensor missing or out of range
  RoomSensor,    // in-room sensor missing or out of range
  VentSensor,    // lower vent thermocouple missing or out of range
  VentNotWarming,  // gas on, but no hot exhaust reached the sensor
  VentHot,
  BoardHot,
  RoomHot
};

struct HeaterInputs {
  Mode mode = Mode::Off;
  float highSetF = 0;
  float lowSetF = 0;
  uint32_t gasOnMs = 300000;
  uint32_t gasRestMs = 90000;

  float roomF = 0;
  float boardF = 0;
  float ventF = 0;
  bool haveReadings = false;  // a complete set has arrived since boot
  uint32_t readingAgeMs = 0;  // since the last complete set
  bool boardOk = false;
  bool roomOk = false;
  bool ventOk = false;
  bool stuck = false;
  bool ventNotWarming = false;
};

class HeaterControl {
 public:
  void step(uint32_t now, const HeaterInputs& in);
  // Closes the gas right away, for example before a firmware update blocks the loop.
  void cutGas(uint32_t now);
  // After a restart that interrupted heating or cooling: runs the fans for the normal cooldown,
  // and rests the gas as after any other stop.
  void resumeCooling(uint32_t now);
  // Hot exhaust may still be near its fan. Not true when the fans only run because of the mode.
  bool heatToClear() const { return gas_ || wasActive_ || cooling_; }

  bool gas() const { return gas_; }
  bool blower() const { return blower_; }
  bool exhaust() const { return exhaust_; }
  Fault fault() const { return fault_; }
  const char* status() const { return status_; }

 private:
  static Fault findFault(const HeaterInputs& in);
  void fans(bool on) { blower_ = exhaust_ = on; }
  void describe(uint32_t now, const HeaterInputs& in, float target, uint32_t restMs,
                uint32_t onMs);

  bool gas_ = false;
  bool blower_ = false;
  bool exhaust_ = false;
  bool demand_ = false;       // the room wants heat
  bool ventHold_ = false;     // tripped on vent temperature; waiting for it to cool
  bool mustRest_ = false;     // the gas rest time applies before the next start
  bool cooling_ = false;      // fans clearing heat after a stop
  bool wasActive_ = false;    // heating, resting, or cooling after a trip, last step
  uint32_t gasStart_ = 0;
  uint32_t gasEnd_ = 0;
  uint32_t coolStart_ = 0;
  uint32_t coolMs_ = 0;
  Fault fault_ = Fault::Starting;
  char status_[128] = "Initializing...";
};
