// SuperOS-606 — low-level matrix driver
//

#pragma once
#include <Arduino.h>
#include <string.h>
#include <util/delay_basic.h>
#include "pins.h"

extern uint8_t g_tight_release_n;   // TightSnapshot release delay, 3-cycle
                                    // units (defined in midi.cpp, SysEx 0x3F)
extern uint8_t g_tight_freeze;      // bench gate (SysEx 0x3F byte 4): 1 = hold
                                    // FRZCLK across each TightSnapshot release
                                    // window, killing the USB engine's pump
                                    // source during the read (USB_C_STATUS.md
                                    // open item 3). RAM only; reboot clears.

namespace hw {

#if defined(SUPEROS_FRAM) || defined(SUPEROS_303CPU)
// 303-family CPU boards (SUPEROS_FRAM = v1.2FINAL FRAM board, SUPEROS_303CPU
// = the MSW USB-C board without the FRAM; the U5 path hardware is the same):
// U5 TS5A3159A path selector on socket pin 18.
// AVR PA4 picks the path: LOW = 303 mode (PC6 -> R13/C3/R14 low-pass ->
// pin 18, the QS-303-style VCF-cutoff CV), HIGH = 606 mode (raw PC6 ->
// pin 18). On the 606, socket pin 18 is the BD instrument-data bit (PF2_PIN
// drives AVR PC6), so this firmware MUST select 606 mode: R15 (100k to GND)
// holds 303 mode while PA4 is hi-Z, and the RC filter would smear the BD
// data edge so the bass drum never triggers cleanly. Set606 is called from
// Init(), which every boot path runs (superos_setup, the combined escape
// probe, and emu_setup), so both firmwares get the raw path before any
// trigger fires. SetBdLine drives the raw PC6 level for the SysEx 0x3A
// bench test (multimeter on socket pin 18).
namespace path {
  inline void Set606(bool on) {
    if (on) PORTA |=  _BV(4);
    else    PORTA &= ~_BV(4);
    DDRA |= _BV(4);
  }
  inline void SetBdLine(bool hi) {
    if (hi) PORTC |=  _BV(6);
    else    PORTC &= ~_BV(6);
    DDRC |= _BV(6);
  }
} // namespace path
#endif

inline void Init() {
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(SELECT_PINS[i], OUTPUT);
    pinMode(LED_PINS[i], OUTPUT);
    pinMode(SW_PINS[i], INPUT);
    pinMode(STATUS_PINS[i], INPUT);
  }
  for (uint8_t i = 0; i < sizeof(QUIESCENT_LOW_PINS); ++i) {
    pinMode(QUIESCENT_LOW_PINS[i], OUTPUT);
    digitalWrite(QUIESCENT_LOW_PINS[i], LOW);
  }
  PORTF = 0x0F; // all selects high (inactive), all LEDs off
#ifdef SUPEROS_USB_SCAN_FREEZE
  PORTB = 0x00; // USB builds: clamp the matrix lines low between snapshots
  DDRB  = 0xF7; // (PB3 = tempo clock stays a live input; see ClampedSnapshot)
#endif
#if defined(SUPEROS_FRAM) || defined(SUPEROS_303CPU)
  path::Set606(true);   // U5 raw path: pin 18 = BD data, not the 303 CV filter
#endif
}

// Light exactly one step-LED matrix cell. sel/led are 0..3. Pass led >= 4 for none.
inline void LightCell(uint8_t sel, uint8_t led) {
  uint8_t f = 0x0F;            // selects high, LEDs low
  if (led < 4) {
    f &= ~(1 << sel);          // pull this scan column LOW (active)
    f |= (1 << (4 + led));     // drive this LED row HIGH
  }
  PORTF = f;
}

inline void AllOff() { PORTF = 0x0F; }

// Matrix read schedule, CLOCK-INDEPENDENT. This replicates, explicitly, the
// exact timing of the build that works on hardware: at 4 MHz the per-pin
// digitalRead calls each took ~12 us, so after a select change the reads
// landed at +3/+15/+27/+39 us (PB) and +51/+63/+75/+87 us (PA) — and the
// matrix behaved. At 16 MHz the same code reads 4x earlier and the lines have
// not settled (they decay through the 15 K pulldowns): pressed keys ghost
// into every row (a step press landing on every 4th step), and the PA status
// lines read phantom RUN/CLEAR/mode levels (sequencer auto-running at
// power-on). Encoding the working schedule as explicit delays makes the scan
// identical at any F_CPU. Do not shrink these without testing on hardware.
static constexpr uint8_t SCAN_SETTLE_US   = 3;   // select change -> first read
static constexpr uint8_t SCAN_READ_GAP_US = 12;  // spacing between pin reads

#ifdef SUPEROS_USB_SCAN_FREEZE
// USB-alive builds only. 2026-08-01 bench bisect on the FRAM board in the
// 606: the 48 MHz-clocked USB engine block corrupts matrix reads
// electrically (PLL alone = clean; engine clocked = dirty even with every
// USB interrupt masked, in both host states; engine frozen = clean). All
// eight matrix inputs are one AVR port (Teensy pins 20-27 = PINB: low
// nibble = STATUS_PINS / socket PA0-3, high nibble = SW_PINS / socket
// PB0-3).
//
// CLAMP-AND-SNAPSHOT. Probe-measured on the bench (2026-08-01, SysEx 0x3B),
// the USB engine's disturbance on the lines nearest the USB pads (PB0-2 =
// socket PA0-2) is a SUSTAINED current source, not stored charge: a hard
// 0 V drain rebuilds to phantom-HIGH in under 4 us unfrozen, and even a
// 5 us fully-FROZEN recharge sampled high again (the harness reservoir
// behind the line refills it), while freezes long enough to matter (6 us
// x5 per pass) broke enumeration outright. Draining and freezing are both
// dead ends. What beats a current source is impedance: hold the seven
// floating matrix lines DRIVEN LOW (25-ohm pin sinks; injection becomes
// millivolts) at ALL times, and release them for only ~1.5 us around each
// sample. During that release a real drive (key through the driven select,
// status through the gate; both charged the line by +3 us in the legacy
// schedule, so tau is ~1 us) rebuilds its true level, while the injection
// at its measured slope (<1 V/us from 0 V) stays under threshold. No
// FRZCLK, no cli: USB never notices.
// PB3 (socket PA3, the tempo clock) is EXEMPT from the clamp: it is
// actively driven (clean in every probe), the PCINT tempo ISR needs its
// edges between scans, and clamping it would fight the clock gate.
// Clamp current while a real source drives against the sink (RUN flip-flop
// high, held TAP, held key on an engaged column during the LED dwell) is
// bounded by the 606's own series drive impedances to low single-digit mA.
// Call sites keep their legacy settle spans (they now settle the select/
// gate while the lines sit clamped), then take one released snapshot.
// SUPEROS_USB_RELEASE_CYC tunes the release: phantoms -> lower, marginal
// real presses -> raise.
#ifndef SUPEROS_USB_RELEASE_CYC
#define SUPEROS_USB_RELEASE_CYC 24
#endif
inline void MatrixClamp() { PORTB = 0x00; DDRB = 0xF7; }  // PB3 stays live
inline uint8_t ClampedSnapshot() {
  DDRB = 0x00;                                  // release the lines
  __builtin_avr_delay_cycles(SUPEROS_USB_RELEASE_CYC);  // real drives win
  const uint8_t b = PINB;
  DDRB = 0xF7;                                  // back to the clamp
  return b;
}
#endif

// Tight clamp-release snapshot for the charge-pumped status nets (socket
// PA0-2 = AVR PB0-2, held OUTPUT-LOW by usb_vbus_gate while a cable is in).
// Physics margin (2026-08-02): a REAL drive reaches the pin through the
// status buffer / a pressed key in <100 ns, but the rectifier pump needs
// ~1.5 us to rebound after the clamp releases. The 2026-08-01 snapshot
// scheme failed because it sampled AT 1.5 us; sampling at ~0.4 us reads a
// driven line high while the pump is still flat. One PINB read captures
// both nibbles (low = status nets, high = step keys). Only used while the
// clamp is engaged; re-clamping costs the matrix ~0.5 us of pump charge per
// read, far too little to relight the ghost LEDs.
// The release-to-sample delay is g_tight_release_n x 3 cycles (midi.cpp,
// SysEx 0x3F byte 2): the 0x40 rebound trace measures where each net's pump
// crosses threshold, this knob places the sample under it. The two units
// match by construction as of 2026-08-25 and did NOT before: the trace's
// samples were really 7 cycles apart, so a crossing index read off it and
// fed to this knob asked for 2.3x less delay than intended. 3 cycles is
// 187.5 ns at 16 MHz but 750 ns at the shipping 4 MHz, so the default 2 is
// ~1.5 us here, NOT the ~375 ns this comment claimed: at 4 MHz the sample
// lands past the 1.5 us rebound premise above, not under it. That the panel
// reads clean anyway is finding 19's result (at 4 MHz there is no pump to
// out-run), not evidence that the window works.
inline uint8_t TightSnapshot() {
  const uint8_t sreg = SREG;
  cli();
  uint8_t n = g_tight_release_n;
  // FRZCLK micro-freeze (bench-gated): halt the USB engine clock for just the
  // release window, so the rectifier pump has no source while the line is
  // read. The real drive (status buffer / pressed key) is DC and survives.
  // The freeze here is ~n*3+4 cycles (a few us); whether enumeration
  // tolerates it at scan rate is exactly what the gate exists to measure.
  const uint8_t usbcon_was = USBCON;
  if (g_tight_freeze) USBCON = (uint8_t)(usbcon_was | _BV(FRZCLK));
  DDRB &= (uint8_t)~0xF7;              // release status nets AND key rows
  if (n) _delay_loop_1(n);             // 3 cycles per count
  const uint8_t v = PINB;
  DDRB |= 0xF7;                        // (PB3 tempo clock never clamped)
  if (g_tight_freeze) USBCON = usbcon_was;
  SREG = sreg;
  return v;
}
inline bool StatusClamped() { return (DDRB & 0x01) != 0; }

// Read the whole switch matrix.
//   cell[s] (s = select 0..3): bit0-3 = PB0-3, bit4-7 = PA0-3 while select s is LOW
//   *status                  : bit0-3 = PA0-3 while ALL selects are HIGH
inline void ScanMatrix(uint8_t cell[4], uint8_t *status) {
  PORTF = 0x0F;                       // all selects high
#ifdef SUPEROS_USB_SCAN_FREEZE
  // Same settle span as the staggered schedule (last read landed at
  // SETTLE + 3 gaps); one frozen snapshot replaces the four reads. Reading
  // the earlier pins later than the legacy schedule is safe: unpressed lines
  // only decay further, pressed lines are held through the select drive.
  delayMicroseconds(SCAN_SETTLE_US + 3 * SCAN_READ_GAP_US);
  *status = ClampedSnapshot() & 0x0F;
  delayMicroseconds(SCAN_READ_GAP_US);
#else
  delayMicroseconds(SCAN_SETTLE_US);
  if (StatusClamped()) {
    // Cable in: the status nets are clamped low; read them through the tight
    // release window (a real drive shows in <100 ns, the pump needs ~1.5 us).
    delayMicroseconds(3 * SCAN_READ_GAP_US);
    *status = (uint8_t)(TightSnapshot() & 0x0F);
  } else {
    uint8_t st = 0;
    for (uint8_t j = 0; j < 4; ++j) {
      st |= (digitalRead(STATUS_PINS[j]) << j);
      delayMicroseconds(SCAN_READ_GAP_US);
    }
    *status = st;
  }
#endif

  for (uint8_t s = 0; s < 4; ++s) {
    PORTF = (uint8_t)(0x0F & ~(1 << s)); // pull select s LOW
#ifdef SUPEROS_USB_SCAN_FREEZE
    delayMicroseconds(SCAN_SETTLE_US + 7 * SCAN_READ_GAP_US);
    const uint8_t b = ClampedSnapshot();
    cell[s] = (uint8_t)(((b >> 4) & 0x0F) | ((b & 0x0F) << 4));
    delayMicroseconds(SCAN_READ_GAP_US);
#else
    delayMicroseconds(SCAN_SETTLE_US);
    if (StatusClamped()) {
      // Two snapshots ANDed: a key-bounce make dumps the freshly pumped
      // column rail into its row, and if that make lands inside one
      // release window the row reads phantom-pressed in a column the key
      // is not in (tap-transient ghosts: "select 1 chained 1-5",
      // 2026-08-02 late). A real press is driven through the engaged rail
      // continuously, so it reads high in BOTH windows; the transient
      // cannot hit two windows 3 gaps apart (the clamp drains the rail
      // within microseconds of every make).
      delayMicroseconds(7 * SCAN_READ_GAP_US);
      const uint8_t b1 = TightSnapshot();
      delayMicroseconds(3 * SCAN_READ_GAP_US);
      const uint8_t b = (uint8_t)(b1 & TightSnapshot());
      cell[s] = (uint8_t)(((b >> 4) & 0x0F) | ((b & 0x0F) << 4));
    } else {
      uint8_t v = 0;
      for (uint8_t j = 0; j < 4; ++j) {
        v |= (digitalRead(SW_PINS[j]) << j);
        delayMicroseconds(SCAN_READ_GAP_US);
      }
      for (uint8_t j = 0; j < 4; ++j) {
        v |= (digitalRead(STATUS_PINS[j]) << (4 + j));
        delayMicroseconds(SCAN_READ_GAP_US);
      }
      cell[s] = v;
    }
#endif
  }
  PORTF = 0x0F;
}

// One combined scan + display pass (~1 ms): reads the matrix and status like
// ScanMatrix, while also multiplexing a 16-bit step-LED frame (bit n = LED n)
// one column at a time. Each column gets `col_us` of LED dwell, so the frame is
// shown at ~25% duty. This is the main loop's heartbeat: calling it
// continuously keeps the LEDs lit and the switches sampled at ~1 kHz.
inline void ScanAndDisplay(uint16_t frame, uint8_t cell[4], uint8_t *status,
                           uint16_t col_us = 25) {  // was 150: short dwell = fast loop
                                                    // = the gated tempo-clock (PA3)
                                                    // is sampled ~5x more often, like
                                                    // the OS-303 / the original scan,
                                                    // so a COMMON-TRIG disturbance from
                                                    // multiple voices can't drop a tick.
                                                    // Cost: dimmer LEDs (timer-ISR port
                                                    // restores them — the proper fix).
  PORTF = 0x0F;                       // all selects high -> status group valid
#ifdef SUPEROS_USB_SCAN_FREEZE
  delayMicroseconds(SCAN_SETTLE_US + 3 * SCAN_READ_GAP_US);
  *status = ClampedSnapshot() & 0x0F;
  delayMicroseconds(SCAN_READ_GAP_US);
#else
  delayMicroseconds(SCAN_SETTLE_US);
  if (StatusClamped()) {
    delayMicroseconds(3 * SCAN_READ_GAP_US);
    *status = (uint8_t)(TightSnapshot() & 0x0F);
  } else {
    uint8_t st = 0;
    for (uint8_t j = 0; j < 4; ++j) {
      st |= (digitalRead(STATUS_PINS[j]) << j);
      delayMicroseconds(SCAN_READ_GAP_US);
    }
    *status = st;
  }
#endif

  for (uint8_t s = 0; s < 4; ++s) {
    const uint8_t leds = (uint8_t)((frame >> (4 * s)) & 0x0F);
    // Anti-ghost column entry, the D650C ROM's own drive discipline (traced
    // from the emulator core and verified on hardware with the src/diag
    // ghost_matrix bisection, 2026-07-10). Going straight from one active
    // column to the next in a single PORTF write makes every lit LED glow
    // faintly at the same row of the two adjacent columns (steps n+/-4, diag
    // modes 1 and 5). Passing through an all-selects-parked state and writing
    // the rows before engaging the select eliminates it at this cadence (diag
    // mode 3). The switch-read schedule below is untouched: reads still start
    // SCAN_SETTLE_US after the select engages. The 10 us parks are safe for
    // the PA3 pin-change ISR: during them the status group is legitimately
    // gated onto PA, and stale key levels only produce falling edges, which
    // the ISR's level check rejects.
    // The engaged-column span runs with interrupts held off: in USB builds
    // the SOF/endpoint ISRs otherwise land mid-column and stretch its dwell
    // (columns randomly glowing brighter/longer = ghost LEDs while a cable
    // is in, field-seen 2026-08-01). ~160 us per column is well inside every
    // ISR's latency budget (UART byte time is 320 us; Timer0 ticks at
    // 1.024 ms), and PCINT3 is already masked around the pass by loop().
    const uint8_t col_sreg = SREG;
    cli();
    PORTF = (uint8_t)((PORTF & 0xF0) | 0x0F);   // park selects, rows unchanged
    delayMicroseconds(10);
    PORTF = (uint8_t)((leds << 4) | 0x0F);      // new rows while parked
    delayMicroseconds(10);
    PORTF = (uint8_t)((0x0F & ~(1 << s)) | (leds << 4));  // engage select
#ifdef SUPEROS_USB_SCAN_FREEZE
    delayMicroseconds(SCAN_SETTLE_US + 7 * SCAN_READ_GAP_US);
    const uint8_t b = ClampedSnapshot();
    cell[s] = (uint8_t)(((b >> 4) & 0x0F) | ((b & 0x0F) << 4));
    delayMicroseconds(SCAN_READ_GAP_US);
#else
    delayMicroseconds(SCAN_SETTLE_US);
    if (StatusClamped()) {
      // Cable in: same tight clamp-release read as ScanMatrix. Without this
      // branch the clamped PA bits read driven-low here, which silently
      // killed stock FUNCTION/GROUP (cell3 PA1/PA2) while plugged even
      // though the selective hold in loop() takes them from the live scan.
      // Two snapshots ANDed, same reason as ScanMatrix: tap-transient
      // rail dumps must not read as presses in a foreign column.
      delayMicroseconds(7 * SCAN_READ_GAP_US);
      const uint8_t b1 = TightSnapshot();
      delayMicroseconds(3 * SCAN_READ_GAP_US);
      const uint8_t b = (uint8_t)(b1 & TightSnapshot());
      cell[s] = (uint8_t)(((b >> 4) & 0x0F) | ((b & 0x0F) << 4));
    } else {
      uint8_t v = 0;
      for (uint8_t j = 0; j < 4; ++j) {
        v |= (digitalRead(SW_PINS[j]) << j);
        delayMicroseconds(SCAN_READ_GAP_US);
      }
      for (uint8_t j = 0; j < 4; ++j) {
        v |= (digitalRead(STATUS_PINS[j]) << (4 + j));
        delayMicroseconds(SCAN_READ_GAP_US);
      }
      cell[s] = v;
    }
#endif
    delayMicroseconds(col_us);                            // LED dwell
    PORTF = 0x0F;                               // park selects AND clear rows in
    SREG = col_sreg;                            // one write before ISRs resume:
    // rows left driven across the ISR window bled the lit row dimly into the
    // other columns once USB's 1 ms SOF ISR started stretching that window
    // (the "ghost steps 5/9/13 while plugged", 2026-08-02; proven by the 0x3E
    // all-dark frame test reading clean). A late ISR now lands on a fully
    // dark, parked matrix.
  }
  PORTF = 0x0F;
}

} // namespace hw
