// Counts clicks of the rotary encoder from its two contacts. No hardware access, so it can be
// tested on a PC: see test/test_encoder.
#pragma once
#include <stdint.h>

// The contacts change in a fixed order, so the order gives the direction. Contact bounce goes
// back and forth between two neighbouring positions and cancels out.
class EncoderCounter {
 public:
  // Call it with the knob still. Between clicks, some encoders rest with both contacts open and
  // some with both closed.
  void begin(bool up, bool down) {
    position_ = position(up, down);
    rest_ = position_ == 2 ? 2 : 0;
    moved_ = 0;
  }
  // Called from an interrupt each time a contact changes, so it must stay this short.
  __attribute__((always_inline)) inline void contacts(bool up, bool down) {
    const uint8_t next = position(up, down);
    const uint8_t change = (next - position_) & 3;
    position_ = next;
    if (change == 1) moved_ = moved_ + 1;
    if (change == 3) moved_ = moved_ - 1;
    // Back at rest. A full click is 4 changes, but allow for a missed pair.
    if (next != rest_) return;
    if (moved_ >= 2) clicks_ = clicks_ + 1;
    if (moved_ <= -2) clicks_ = clicks_ - 1;
    moved_ = 0;
  }
  // Clicks since the last call, positive for up. Call it with interrupts off.
  int take() {
    const int clicks = clicks_;
    clicks_ = 0;
    return clicks;
  }

 private:
  // Turning up closes the up contact first: 0, 1, 2, 3, and back to 0.
  __attribute__((always_inline)) static inline uint8_t position(bool up, bool down) {
    if (up) return down ? 2 : 1;
    return down ? 3 : 0;
  }

  uint8_t rest_ = 0;
  volatile uint8_t position_ = 0;
  volatile int8_t moved_ = 0;
  volatile int clicks_ = 0;
};
