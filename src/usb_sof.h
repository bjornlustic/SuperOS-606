#pragma once
// SUPEROS_USB_MIDI builds only: liveness gate for every usbMIDI send.
//
// The Teensy core's usb-midi TX wait (send_raw in cores/usb_midi/usb_api.cpp)
// uses the USB frame counter UDFNUML as its timeout clock. SOFs stop when the
// host parks the port (failed enumeration, reset storm, cable pulled at the
// wrong moment) but usb_configuration can still read as set, and then every
// send spins forever waiting for bank room. With the firmware mirroring the
// MIDI clock to USB ~70 times a second, that spin trips the 8 s loop watchdog:
// the 2026-08-01 bench boot-looped exactly like that (3 boot signatures per
// 30 s). Gate every usbMIDI send on the frame counter actually advancing
// (SOF = 1 ms cadence when the bus is alive; 5 ms of stillness = USB is down,
// drop the mirror byte instead of risking the spin).
#ifdef SUPEROS_USB_MIDI
#include <Arduino.h>
#include "vbus_trace.h"   // bench: SUPEROS_VBUS_TRACE, no-op otherwise

static inline bool usb_sof_alive() {
  static uint8_t  last_fn     = 0;
  static uint32_t last_adv_ms = 0;
  const uint8_t  fn  = UDFNUML;
  const uint32_t now = millis();
  if (fn != last_fn) { last_fn = fn; last_adv_ms = now; return true; }
  return (uint32_t)(now - last_adv_ms) < 5;
}

// VBUS gate: the whole USB-vs-panel resolution for this hardware.
// Bench-measured 2026-08-01 (SysEx 0x3B probe): with the engine clock
// running, a sustained injection holds socket PA0-2 phantom-HIGH through
// every read scheme tried (staggered, drained, frozen-recharge, clamped
// 1.5 us snapshot); with the engine clock FROZEN the panel is fully clean.
// Freezing around samples breaks enumeration before it helps the panel.
// So the engine runs exactly when a cable is present: VBUS high -> PLL up,
// unfreeze, attach (USB-C fully functional; the panel is degraded while
// plugged); VBUS low -> detach + freeze (the bench-proven clean state:
// panel perfect, no auto-run). Called once per loop pass by BOTH firmwares.
// The SOF gate above keeps every usbMIDI send parked while frozen.
//
// The unplugged branch is ENFORCED every pass, never edge-triggered, with
// the USB device interrupts masked. Field bug (2026-08-01, watcher
// timeline): with the cable out, the floating D+/D- lines fake wake-up
// events and the Teensy core's WAKEUPI handler restarts the PLL and clears
// FRZCLK behind the gate's back, so a single edge-triggered detach let the
// engine come back within moments of unplugging: the phantoms returned,
// RUN kept running and every button stayed dead until power-off. UDIEN=0
// silences that ISR entirely and the per-pass re-assert closes any window
// something still finds. The plugged branch only intervenes when WE parked
// the port (DETACH set); legitimate host suspend stays the core's business.
static inline void usb_vbus_gate() {
  // Boot settle: stay parked for the first 150 ms even with a cable in, so
  // both firmwares' scans seed their held panel state (see the PA-line hold
  // in the loops) from a clean, engine-off matrix before the injector can
  // ever run.
  //
  // False-VBUS latch: a broken/floating VBUS sense line (ribbon fault) reads
  // high with no host behind it, which used to engage the holds + clamp
  // FOREVER -- panel dead plugged or not (2026-08-02). A real host sends
  // SOFs continuously; if 3 s pass with the frame counter never advancing,
  // park and stay parked until VBUS actually drops once. On THIS unit the
  // VBUS sense floats HIGH after unplug (field-confirmed 2026-08-02
  // evening: unplug changed nothing until power cycle while a
  // usb_configuration!=0 guard was blocking this latch), so SOF silence is
  // the ONLY working unplug detector: it must fire even after a successful
  // enumeration. Tradeoff, accepted: a host SUSPEND (Mac asleep) also
  // parks; the panel comes back (an instrument must never stay dead), and
  // USB returns after a replug or power cycle. Do not re-add an
  // enumerated-guard here.
  // VBUS is DEBOUNCED on both edges because this unit's sense line is
  // flaky (floats high after unplug, sags briefly at random): the latch
  // clears only after 300 ms of solid LOW (a sag must not re-arm attach,
  // which was the 2026-08-02 "takes ~10 s to come back" flap: park, sag,
  // re-attach, 3 s to re-latch, repeat), and a parked port attaches only
  // after 200 ms of solid HIGH. A real unplug with a working sense still
  // parks the SAME pass VBUS reads low.
  static uint32_t s_attach_ms = 0;
  static uint8_t  s_vbus_latched_off = 0;
  static uint32_t s_v_edge_ms = 0;
  static uint8_t  s_v_prev = 0;
  vbus_trace_sample();          // read-only: records the gate's inputs, changes no decision
  const uint8_t vbus = (USBSTA & _BV(VBUS)) ? 1 : 0;
  if (vbus != s_v_prev) { s_v_prev = vbus; s_v_edge_ms = millis(); }
  const uint32_t v_stable = (uint32_t)(millis() - s_v_edge_ms);
  if (!vbus && v_stable > 300) s_vbus_latched_off = 0;
  if (s_vbus_latched_off) {
    UDIEN   = 0;
    UDCON  |= _BV(DETACH);
    USBCON |= _BV(FRZCLK);
    PLLCSR  = 0;
    DDRB  &= (uint8_t)~0xF7;
    PORTB &= (uint8_t)~0xF7;
    return;
  }
  if (!(UDCON & _BV(DETACH))) {                 // currently attached
    static uint8_t  last_fn = 0;
    static uint32_t last_adv = 0;
    const uint8_t fn = UDFNUML;
    if (fn != last_fn) { last_fn = fn; last_adv = millis(); }
    if (last_adv == 0) last_adv = s_attach_ms;
    if ((uint32_t)(millis() - s_attach_ms) > 3000 &&
        (uint32_t)(millis() - last_adv) > 3000) {
      vbus_trace_flag(0);
      s_vbus_latched_off = 1;                   // bus is dead: unplug (floating
      return;                                   // VBUS sense) or host asleep
    }
  } else {
    s_attach_ms = millis();
  }
  if (vbus && millis() >= 150) {
    if (UDCON & _BV(DETACH)) {                // parked by us: bring USB up
      if (v_stable < 200) return;             // young VBUS: debounce the attach
      if (!(PLLCSR & _BV(PLOCK))) {
        PLLCSR = 0x16;                        // core's PLL_CONFIG() for the
        // AT90USB1286 @ 16 MHz; locks in ~100 us. BOUNDED wait: a missed
        // lock (seen after fast reflash/replug cycles) otherwise spins here
        // forever with interrupts of no help -- dead panel, dead USB, the
        // 2026-08-02 "nothing works with the cable in" wedge. On timeout,
        // restart the PLL from cold and try again next pass.
        uint16_t guard = 4000;                // ~1 ms of 4-cycle polls
        while (!(PLLCSR & _BV(PLOCK)) && --guard) {}
        if (!guard) { vbus_trace_flag(3); PLLCSR = 0; return; }
      }
      USBCON &= (uint8_t)~_BV(FRZCLK);        // engine clock on
      UDIEN   = _BV(EORSTE) | _BV(SOFE);      // the core's normal ISR set
      UDCON  &= (uint8_t)~_BV(DETACH);        // attach: host enumerates
      vbus_trace_flag(1);
    }
    // Clamp the poisoned status nets (socket PA0-2 = AVR PB0-2) AND the
    // step-key row inputs (socket PB0-3 = AVR PB4-7) hard LOW for the whole
    // time the engine runs. Root cause (service manual + bench): every
    // floating diode-gated net on the switch board gets charge-pumped by
    // the engine's clock hash. The status nets float behind IC3/D8-D11;
    // the four switch COLUMN RAILS float behind Q407-410/D407-410 with
    // only 15 k to ground, so the pump holds all four rails high and a
    // HELD key then reads pressed in every column phase: one step press
    // wrote steps n, n+4, n+8, n+12 (sniffer-caught 2026-08-02 evening,
    // STEP_UPDATE bursts 4 apart in one pass; the 2026-08-01 "row lines
    // are clean" bisect never had a key held down). Clamping the row pins
    // drains a held key's rail continuously through the 25-ohm sink; the
    // tight-release read then separates a hard-driven engaged rail (row
    // recharges through R420-class 2.2 k in ~0.5 us) from a drained
    // pump-only parked rail (recharges in >1 us). PB3 (tempo clock) stays
    // a live input; unplugged everything reverts to plain inputs.
    // The holds own the PA inputs while plugged, so nothing misreads them;
    // IC3 drives through a series diode into the 25-ohm sink (~5 mA worst
    // case, within both parts). PB3 (tempo clock) stays a live input.
    DDRB  |= 0xF7;
    PORTB &= (uint8_t)~0xF7;
  } else {
    UDIEN   = 0;                              // no wake/suspend ISR ping-pong
    UDCON  |= _BV(DETACH);
    USBCON |= _BV(FRZCLK);                    // injector silent: panel clean
    PLLCSR  = 0;
    DDRB  &= (uint8_t)~0xF7;                  // release the matrix clamp:
    PORTB &= (uint8_t)~0xF7;                  // back to plain inputs, no pullup
  }
}
#endif
