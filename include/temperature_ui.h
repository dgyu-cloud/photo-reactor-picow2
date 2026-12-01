#pragma once

#include <stdint.h>

// Store settings in whole encoder steps (half-degrees or percentage points).
struct EditableSetting {
  constexpr EditableSetting(int initial, int minimum, int maximum)
      : applied(initial), draft(initial), minimum_(minimum), maximum_(maximum) {}

  int applied;
  int draft;
  bool editing = false;
  uint32_t blinkStartedMs = 0;

  constexpr void beginEdit(uint32_t now) {
    draft = applied;
    editing = true;
    blinkStartedMs = now;
  }

  constexpr void turn(int steps, uint32_t now) {
    if (steps == 0) return;
    if (!editing) beginEdit(now);
    draft += steps;
    if (draft < minimum_) draft = minimum_;
    if (draft > maximum_) draft = maximum_;
  }

  constexpr bool confirm() {
    if (!editing) return false;
    applied = draft;
    editing = false;
    return true;
  }

  constexpr int displayed() const { return editing ? draft : applied; }
  constexpr bool visible(uint32_t now) const {
    return !editing || ((now - blinkStartedMs) / 400) % 2 == 0;
  }

 private:
  const int minimum_;
  const int maximum_;
};

// Decode both contacts; contact bounce retraces and cancels partial steps.
// A full quadrature cycle (four transitions) is one knob increment.
struct RotaryDecoder {
  uint8_t previous = 0;
  int8_t partial = 0;

  constexpr int update(uint8_t state) {
    const int8_t transitions[16] = {
       0, -1,  1,  0,  1,  0,  0, -1,
      -1,  0,  0,  1,  0,  1, -1,  0
    };
    if ((previous ^ state) == 3) partial = 0;
    partial += transitions[(previous << 2) | state];
    previous = state;
    if (partial >= 4) { partial = 0; return 1; }
    if (partial <= -4) { partial = 0; return -1; }
    return 0;
  }
};
