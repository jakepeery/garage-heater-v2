#include "heater_control.h"

#include <math.h>
#include <stdio.h>

static uint32_t clampMs(uint32_t v, uint32_t lo, uint32_t hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

Fault HeaterControl::findFault(const HeaterInputs& in) {
  if (!in.haveReadings) {
    // Still starting until a sensor has had time to fail.
    if (in.readingAgeMs < READING_MAX_AGE_MS) return Fault::Starting;
    if (!in.boardOk) return Fault::BoardSensor;
    if (!in.roomOk) return Fault::RoomSensor;
    if (!in.ventOk) return Fault::VentSensor;
    return Fault::Stale;
  }
  if (!in.boardOk) return Fault::BoardSensor;
  if (!in.roomOk) return Fault::RoomSensor;
  if (!in.ventOk) return Fault::VentSensor;
  if (in.readingAgeMs > READING_MAX_AGE_MS || isnan(in.roomF) || isnan(in.boardF) ||
      isnan(in.ventF))
    return Fault::Stale;
  if (in.stuck) return Fault::SensorStuck;
  if (in.ventNotWarming) return Fault::VentNotWarming;
  if (in.ventF > VENT_MAX_F) return Fault::VentHot;
  if (in.boardF > ROOM_SENSOR_MAX_F) return Fault::BoardHot;
  if (in.roomF > ROOM_SENSOR_MAX_F) return Fault::RoomHot;
  return Fault::None;
}

void HeaterControl::cutGas(uint32_t now) {
  if (!gas_) return;
  gas_ = false;
  gasEnd_ = now;
  mustRest_ = true;
  // The blower may not have reached its start delay yet. There is heat to clear now.
  fans(true);
}

void HeaterControl::resumeCooling(uint32_t now) {
  gasEnd_ = coolStart_ = now;
  mustRest_ = cooling_ = true;
  coolMs_ = COOLDOWN_MS;
  fans(true);
}

void HeaterControl::step(uint32_t now, const HeaterInputs& in) {
  // Times are compared by subtraction, which stays correct when millis() wraps.
  const uint32_t onMs = clampMs(in.gasOnMs, GAS_ON_MIN_MS, GAS_ON_MAX_MS);
  const uint32_t restMs = clampMs(in.gasRestMs, GAS_REST_MIN_MS, GAS_REST_MAX_MS);
  const bool heating = in.mode == Mode::Unoccupied || in.mode == Mode::Heat;
  const float target = in.mode == Mode::Heat ? in.highSetF : in.lowSetF;

  fault_ = findFault(in);

  if (!heating) {
    cutGas(now);
    demand_ = false;
    if (in.mode == Mode::ForceFan || in.mode == Mode::ExhaustOnly) {
      cooling_ = false;
      exhaust_ = true;
      blower_ = in.mode == Mode::ForceFan;
    } else {
      // Full Off: the gas is already closed, but hot exhaust is still sitting at its fan.
      if (wasActive_) {
        cooling_ = true;
        coolStart_ = now;
        coolMs_ = COOLDOWN_MS;
      }
      if (cooling_ && now - coolStart_ >= coolMs_) cooling_ = false;
      fans(cooling_);
    }
    wasActive_ = false;
    if (ventHold_ && fault_ == Fault::None && in.ventF < VENT_RESUME_F) ventHold_ = false;
    describe(now, in, target, restMs, onMs);
    return;
  }

  // Between the setpoint and the stop point, keep doing whatever was started. Every
  // rule below still applies there.
  if (fault_ == Fault::None) {
    if (in.roomF < target) demand_ = true;
    else if (!(in.roomF <= target + SEPARATION_F)) demand_ = false;  // also if NaN
  } else if (fault_ != Fault::VentHot) {
    demand_ = false;
  }

  if (fault_ == Fault::VentHot) ventHold_ = true;
  else if (ventHold_ && fault_ == Fault::None && in.ventF < VENT_RESUME_F) {
    ventHold_ = false;
    mustRest_ = false;  // it has cooled, so no need to wait for the timer too
  }

  if (gas_ && (fault_ != Fault::None || ventHold_ || !demand_)) cutGas(now);
  if (gas_ && now - gasStart_ >= onMs) cutGas(now);
  if (mustRest_ && now - gasEnd_ >= restMs) mustRest_ = false;

  if (!gas_ && demand_ && fault_ == Fault::None && !ventHold_ && !mustRest_) {
    gas_ = true;
    gasStart_ = now;
  }

  // Fans. A hold can only end on a good vent reading, so when the vent reading is lost the
  // longer fault cooldown ends the fans instead.
  const bool ventUnknown = fault_ != Fault::None && fault_ != Fault::VentHot;
  const bool active = gas_ || demand_ || (ventHold_ && !ventUnknown);
  if (gas_) {
    exhaust_ = true;
    // Whenever the gas is on, the blower is on, apart from this start delay.
    if (now - gasStart_ >= BLOWER_DELAY_MS) blower_ = true;
  } else if (active) {
    fans(true);  // resting between gas cycles, or cooling after a trip
  } else {
    if (wasActive_) {
      cooling_ = true;
      coolStart_ = now;
      coolMs_ = fault_ == Fault::None ? COOLDOWN_MS : FAULT_COOLDOWN_MS;
    }
    if (cooling_ && now - coolStart_ >= coolMs_) cooling_ = false;
    fans(cooling_);
  }
  if (active) cooling_ = false;
  wasActive_ = active;

  describe(now, in, target, restMs, onMs);
}

void HeaterControl::describe(uint32_t now, const HeaterInputs& in, float target,
                             uint32_t restMs, uint32_t onMs) {
  const unsigned size = sizeof(status_);
  if (in.mode == Mode::ExhaustOnly || in.mode == Mode::ForceFan) {
    snprintf(status_, size, "System OFF - %s",
             in.mode == Mode::ForceFan ? "both fans on" : "exhaust fan on");
    return;
  }
  if (in.mode != Mode::Unoccupied && in.mode != Mode::Heat) {
    snprintf(status_, size, cooling_ ? "System OFF - fans clearing heat" : "System OFF");
    return;
  }
  // Zabbix alerts on the word SAFETY. Use it for faults only. Reaching the
  // exhaust limit is part of normal cycling.
  switch (fault_) {
    case Fault::Starting:
      snprintf(status_, size, "Waiting for the first temperature readings");
      return;
    case Fault::Stale:
      snprintf(status_, size, "SAFETY STOP: temperature readings stopped arriving");
      return;
    case Fault::SensorStuck:
      snprintf(status_, size, "SAFETY STOP: temperature readings are stuck, restarting");
      return;
    case Fault::BoardSensor:
      snprintf(status_, size, "SAFETY STOP: on-board temperature sensor not working");
      return;
    case Fault::RoomSensor:
      snprintf(status_, size, "SAFETY STOP: in-room temperature sensor not working");
      return;
    case Fault::VentSensor:
      snprintf(status_, size, "SAFETY STOP: exhaust temperature sensor not working");
      return;
    case Fault::VentNotWarming:
      snprintf(status_, size,
               "SAFETY STOP: exhaust did not warm up with gas on. Check exhaust fan "
               "and gas, then restart");
      return;
    case Fault::BoardHot:
      snprintf(status_, size, "SAFETY STOP: on-board sensor too hot, %.1fF (limit %.0fF)",
               in.boardF, ROOM_SENSOR_MAX_F);
      return;
    case Fault::RoomHot:
      snprintf(status_, size, "SAFETY STOP: in-room sensor too hot, %.1fF (limit %.0fF)",
               in.roomF, ROOM_SENSOR_MAX_F);
      return;
    case Fault::VentHot:
    case Fault::None:
      break;
  }
  if (ventHold_) {
    snprintf(status_, size, "Exhaust reached %.0fF - gas resting until %.0fF (now %.1fF)",
             VENT_MAX_F, VENT_RESUME_F, in.ventF);
  } else if (gas_) {
    snprintf(status_, size, "Heating to %.0fF - gas cycle %lu/%lu sec", target + SEPARATION_F,
             (unsigned long)((now - gasStart_) / 1000), (unsigned long)(onMs / 1000));
  } else if (demand_) {
    const uint32_t rested = now - gasEnd_;
    snprintf(status_, size, "Normal rest - %lu sec remaining",
             (unsigned long)(rested < restMs ? (restMs - rested) / 1000 : 0));
  } else if (cooling_) {
    snprintf(status_, size, "Fans clearing heat after a stop (target %.0fF)", target);
  } else {
    snprintf(status_, size, "Warm enough: %.1fF (target %.0fF)", in.roomF, target);
  }
}
