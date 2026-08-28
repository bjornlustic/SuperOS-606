// SuperOS-606 -- the 0x2E RANDOMIZE generator, on its own so it can be tested.
//
// WHY THIS IS A HEADER AND NOT SIX LINES INSIDE handle_randomize(). The G12
// adapter carries a closed-form host model of this generator
// (tools/diag/suite_adapter.py, model_randomize). That model was written from
// ONE reading of the firmware, so "the model agrees with the firmware" rested
// on my having read the firmware correctly, which is the same instrument
// twice. Pulled out here, the model can be checked against the SHIPPING code
// compiled natively (tools/diag/randomize_ref.cpp), with no 606 on the bench
// and nothing to reflash. The generator has no Arduino, no Engine and no
// Pattern dependency for exactly that reason: it must compile on the host.
//
// Anything that changes the bit stream below changes it for both, or the
// cross-check goes red. That is the point.
#pragma once
#include <stdint.h>

// `lane` sentinel: randomize every instrument. Any other value is an explicit
// instrument index. See handle_randomize() in src/midi.cpp for the contract
// and for why the retired `scope` argument could not stay.
static constexpr uint8_t RANDOMIZE_LANE_ALL = 0x7F;

// Fill `steps` (a flat [n_inst][n_sec] array of 16-step bitmaps) from a seeded
// xorshift16. `density` 0..127 is the probability each step is on: 0 clears,
// 127 fills. `seed` must already be nonzero; the caller substitutes machine
// entropy for a zero wire seed, because that decision is about reproducibility
// on the wire and does not belong in the generator.
//
// The stream is advanced over EVERY instrument and only the write is
// conditional on `lane`. So a lane's content depends on (seed, density, lane)
// and not on whether the message asked for one lane or all of them, and the
// cost does not depend on `lane` either, which keeps the argument out of a G4
// capture's timing.
static inline void randomize_steps(uint16_t *steps, uint8_t n_inst, uint8_t n_sec,
                                   uint8_t lane, uint8_t density, uint16_t seed) {
  uint16_t s = seed;
  for (uint8_t inst = 0; inst < n_inst; ++inst) {
    const bool write = (lane == RANDOMIZE_LANE_ALL) || (lane == inst);
    for (uint8_t sec = 0; sec < n_sec; ++sec) {
      uint16_t v = 0;
      for (uint8_t i = 0; i < 16; ++i) {
        s ^= (uint16_t)(s << 7); s ^= (uint16_t)(s >> 9); s ^= (uint16_t)(s << 8);
        const uint8_t r = (uint8_t)(s & 0x7F);
        const bool on = (density >= 127) ? true : (density == 0 ? false : (r < density));
        if (on) v |= (uint16_t)1 << i;
      }
      if (write) steps[(uint16_t)inst * n_sec + sec] = v;
    }
  }
}
