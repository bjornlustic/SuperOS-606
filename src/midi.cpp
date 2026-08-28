// SuperOS-606 — MIDI IN/OUT implementation (see midi_api.h for the protocol)
//
// Everything here is non-blocking: the RX parser eats whatever bytes have
// arrived this loop pass, and the TX pump writes only as many bytes as the
// UART buffer has room for. A full track dump (82 bytes) therefore spreads
// across a few loop passes instead of stalling the sequencer.
#include <Arduino.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include "pattern.h"
#include "randomize.h"   // 0x2E generator, shared with the host cross-check
#include "engine.h"
#include "midi_api.h"
#include "settings.h"
#include "usb_sof.h"
#include "hw.h"        // path:: bench helpers (SysEx 0x3A, 303-family boards)
#include "stack_hwm.h" // 0x62/0x64 runtime stack mark (bench env only)
#include "uclock.h"    // external-clock jitter smoothing (uClock model, 96 PPQN cap)

// ---------------------------------------------------------------------------
// Protocol constants
// ---------------------------------------------------------------------------
static constexpr uint8_t SYX_MFR           = 0x7D;
static constexpr uint8_t CMD_REQ_PATTERN   = 0x10;
static constexpr uint8_t CMD_PATTERN_DUMP  = 0x11;
static constexpr uint8_t CMD_PUSH_PATTERN  = 0x12;
static constexpr uint8_t CMD_ACK           = 0x14;
static constexpr uint8_t CMD_STEP_POS      = 0x15;   // OUTBOUND ONLY: per-step
                                                     // playhead notification. Do
                                                     // not add an inbound 0x15
                                                     // case: the 606 emits this
                                                     // while running, so on a
                                                     // shared host an echo would
                                                     // drive whatever it decoded
                                                     // as ~8 times a second at
                                                     // 120 BPM. That is why
                                                     // RANDOMIZE moved to 0x2E.
static constexpr uint8_t CMD_STEP_UPDATE   = 0x16;   // also incoming SET STEP
static constexpr uint8_t CMD_LENGTH_UPDATE = 0x18;   // also incoming SET LENGTH
static constexpr uint8_t CMD_REQ_ALL       = 0x13;   // G4: request every pattern
static constexpr uint8_t CMD_RANDOMIZE     = 0x2E;   // G4: [pat,lane,density,seed]
                                                     // lane sentinel lives in
                                                     // randomize.h as
                                                     // RANDOMIZE_LANE_ALL, so
                                                     // the generator and its
                                                     // host cross-check cannot
                                                     // disagree about it.
static constexpr uint8_t CMD_SCALE_UPDATE  = 0x19;
static constexpr uint8_t CMD_SELECT_CHAIN  = 0x1A;
static constexpr uint8_t CMD_SELECT_PAT    = 0x1D;
static constexpr uint8_t CMD_ACTIVE_PAT    = 0x1E;
static constexpr uint8_t CMD_REQ_TRACK     = 0x24;
static constexpr uint8_t CMD_TRACK_DUMP    = 0x25;
static constexpr uint8_t CMD_PUSH_TRACK    = 0x26;
static constexpr uint8_t CMD_REQ_SETTINGS  = 0x30;
static constexpr uint8_t CMD_SETTINGS_DUMP = 0x31;
static constexpr uint8_t CMD_SET_SETTINGS  = 0x32;
static constexpr uint8_t CMD_REQ_VERSION   = 0x34;
static constexpr uint8_t CMD_VERSION       = 0x35;   // reply: ASCII "0.3 159f80e"
static constexpr uint8_t CMD_REQ_ROM       = 0x36;   // editor -> 606: D650C ROM status?
static constexpr uint8_t CMD_ROM_STATUS    = 0x37;   // reply: 0 none, 1 EEPROM upload,
                                                     //        2 embedded build, 0x7F n/a
static constexpr uint8_t CMD_FRAM_PROBE    = 0x38;   // 303-CPU-board bench probe
static constexpr uint8_t CMD_FRAM_STATUS   = 0x39;   // reply: [id[9] sr result]
                                                     // (the 303 firmware uses 0x30/0x31
                                                     // for this; 0x30-0x32 are settings
                                                     // commands on the 606)
static constexpr uint8_t CMD_USB_PROBE     = 0x3B;   // USB bring-up probe ->
static constexpr uint8_t CMD_USB_STATUS    = 0x3C;   // reply: nibble-encoded regs
static constexpr uint8_t CMD_PATH_TEST     = 0x3A;   // 303-CPU-board U5 bench test:
                                                     // 7D 3A <mode> <level> (the 303
                                                     // firmware's 0x32; 303-family
                                                     // board builds only)
static constexpr uint8_t CMD_SET_FIRMWARE  = 0x4D;   // combined builds: 7D 4D <fw>
static constexpr uint8_t CMD_ENTER_BOOT    = 0x4A;   // reboot into the SysEx bootloader

// Injected by tools/version_flag.py (version + short git rev).
#ifndef SUPEROS_VERSION
#define SUPEROS_VERSION "dev"
#endif

// Set by CMD_SET_FIRMWARE; consumed by midi_take_fw_switch(). -1 = none.
static int8_t fw_switch_request = -1;
int8_t midi_take_fw_switch() {
  const int8_t r = fw_switch_request;
  fw_switch_request = -1;
  return r;
}

// Set by CMD_ENTER_BOOT; consumed by midi_take_boot_request(). Deferred to the
// main loop for the same reason the firmware switch is: the jump must happen
// with edits flushed and not from inside the MIDI RX path.
//
// Without this the 606 was the one machine on the bench that could not be
// updated without being touched -- every other one takes SysEx 0x4A -- so a
// firmware update meant a power cycle with WRITE/NEXT held, on a rig that is
// otherwise driven entirely over USB-C.
static bool boot_request = false;
bool midi_take_boot_request() {
  const bool r = boot_request;
  boot_request = false;
  return r;
}

static constexpr uint8_t ACK_OK           = 0;
static constexpr uint8_t ACK_BAD_CHECKSUM = 1;
static constexpr uint8_t ACK_BAD_INDEX    = 2;
static constexpr uint8_t ACK_BAD_LENGTH   = 3;

// pack7 grows the payload by one MSB byte per 7 raw bytes. A 64-step pattern
// with per-voice ratchet is 236 raw / 270 packed, which is > 255: PACKED_* and
// the pack/unpack indices below are 16-bit so the packed size never wraps.
static constexpr uint16_t PACKED_PATTERN = PATTERN_BYTES + (PATTERN_BYTES + 6) / 7;
static constexpr uint16_t PACKED_TRACK   = TRACK_BYTES   + (TRACK_BYTES + 6) / 7;
// The pattern is larger than a track, so size the shared send buffers to the
// larger of the two — otherwise a pattern dump overruns a track-sized buffer.
static constexpr uint8_t  MAX_RAW    = PATTERN_BYTES  > TRACK_BYTES  ? PATTERN_BYTES  : TRACK_BYTES;
static constexpr uint16_t MAX_PACKED = PACKED_PATTERN > PACKED_TRACK ? PACKED_PATTERN : PACKED_TRACK;

// ---------------------------------------------------------------------------
// 7-bit pack / unpack + checksum (bootloader scheme)
// ---------------------------------------------------------------------------
static uint16_t pack7(const uint8_t *src, uint8_t n, uint8_t *out) {
  uint16_t oi = 0;
  for (uint8_t i = 0; i < n; i += 7) {
    const uint8_t chunk = (uint8_t)((n - i < 7) ? (n - i) : 7);
    uint8_t msb = 0;
    for (uint8_t b = 0; b < chunk; ++b)
      if (src[i + b] & 0x80) msb |= (uint8_t)1 << b;
    out[oi++] = msb;
    for (uint8_t b = 0; b < chunk; ++b) out[oi++] = src[i + b] & 0x7F;
  }
  return oi;
}

static bool unpack7(const uint8_t *in, uint16_t in_len, uint8_t *out, uint8_t out_len) {
  uint8_t oi = 0; uint16_t ii = 0;
  while (oi < out_len) {
    if (ii >= in_len) return false;
    const uint8_t msb = in[ii++];
    for (uint8_t b = 0; b < 7 && oi < out_len; ++b) {
      if (ii >= in_len) return false;
      out[oi++] = in[ii++] | (((msb >> b) & 1) ? 0x80 : 0x00);
    }
  }
  return true;
}

static uint8_t xor_bytes(const uint8_t *buf, uint8_t n) {
  uint8_t x = 0;
  for (uint8_t i = 0; i < n; ++i) x ^= buf[i];
  return x;
}

// ---------------------------------------------------------------------------
// TX: one ring buffer of complete messages
// ---------------------------------------------------------------------------
// Sized for a full pattern dump (270 packed -> 277-byte message) plus a handful
// of note messages. Indices/count are 16-bit because the buffer exceeds 255.
static uint8_t   txq[352];
static uint16_t  txq_head = 0, txq_tail = 0;   // ring indices
static uint16_t  txq_count = 0;

// ---------------------------------------------------------------------------
// claim-086 TX accounting: did this machine ever hand the reply to USB?
// ---------------------------------------------------------------------------
// claim-086 is "the 606 goes deaf": a push acks 56 times out of 60 and the four
// misses are CONSECUTIVE, with no inbound message of any opcode for 3.0 s
// against a 239.9 ms median. The ack is lost, not late. What was NOT decided is
// where: my reader never discards and saw nothing, but that does not separate
// "the device never sent" from "CoreMIDI dropped it", and this host has 226+
// exclusive-access denials on record, so the host side is a real candidate.
//
// These four counters are the discriminator, and the reason they are worth
// their bytes is the third one. There are two ways a reply can die INSIDE this
// function without anyone hearing about it:
//
//   the TX queue is full          -> whole message dropped, returns false
//   usb_sof_alive() is false      -> the USB mirror is SKIPPED ENTIRELY and
//                                    the message goes only to the DIN queue
//
// The second is silent, device-side, and produces exactly the observable
// claim-086 describes. It is a hypothesis, NOT a finding: nothing has measured
// it yet, and it is being instrumented precisely because it has not been.
//
// Read them with 0x3B (appended at the end of the reply, so older decoders are
// unaffected). The snapshot is taken while raw[] is filled, before the probe's
// own reply is queued, so the numbers never include the message carrying them.
static uint16_t tx_sx_offered = 0;   // SysEx messages handed to midi_tx_msg
static uint16_t tx_sx_qfull   = 0;   // rejected whole: TX queue had no room
static uint16_t tx_sx_usb     = 0;   // handed to usbMIDI.sendSysEx
static uint16_t tx_sx_nosof   = 0;   // USB mirror SKIPPED: SOF looked dead

// --- and why the four counters above are NOT ENOUGH, measured 2026-08-26 -----
// The powered claim-086 repro (1073 pushes, N sized for 80% power at the
// observed hazard) reproduced the fault: 15 acks, then 1058 CONSECUTIVE misses
// that never ended, and the machine answered no opcode at all afterwards.
//
// Every one of those 1058 misses tried to read these counters over 0x3B and got
// NO REPLY, and so did the read after the run. **The instrument dies with the
// patient.** A device-side counter whose only readout path is the channel that
// fails can attribute a lost reply on a healthy machine and is blind to the
// exact event it exists for. That is not a caveat on the measurement, it is the
// measurement being impossible.
//
// So the FAULT counters are persisted to EEPROM, which survives both the wedge
// and the USB re-enumeration that ends it, and are read back over SysEx on
// next boot with 0x58 -> 0x59 (moved off 0x4E, the shared addressed envelope;
// see handle_txfault_probe). Only nosof and qfull mark the record dirty: they are the two
// silent device-side deaths, they are rare, and rate-limiting the flush keeps
// the wear proportional to faults rather than to traffic.
static bool     txf_dirty     = false;
static uint32_t txf_last_ms   = 0;
static uint16_t txf_boots     = 0;    // read at init, so a stale record is visible

bool midi_tx_msg(const uint8_t *msg, uint16_t len) {
  const bool is_sx = (len >= 2 && msg[0] == 0xF0);
  // SysEx master switch (Settings.sysex_enable, config menu step 2): with it
  // off, no SysEx leaves the machine. Return true, not false: a false from
  // here makes service_pending_dumps retry the same dump every pass forever.
  // Notes (0x90/0x80) and realtime pass through untouched.
  if (is_sx && !g_settings.sysex_enable) return true;
  if (is_sx && tx_sx_offered < 0xFFFF) ++tx_sx_offered;
  if ((uint16_t)(txq_count + len) > sizeof(txq)) {              // full: drop whole message
    if (is_sx && tx_sx_qfull < 0xFFFF) { ++tx_sx_qfull; txf_dirty = true; }
    return false;
  }
  for (uint16_t i = 0; i < len; ++i) {
    txq[txq_tail] = msg[i];
    txq_tail = (uint16_t)((txq_tail + 1) % sizeof(txq));
  }
  txq_count += len;
#ifdef SUPEROS_USB_MIDI
  // Mirror the complete message over USB-C (same scheme as SuperOS-303's
  // Phase-1 USB MIDI). All queued messages are complete units: SysEx dumps/
  // ACKs for the editor, and the 3-byte drum notes from main.cpp. The USB
  // core drops sends instantly when not enumerated, but spins when the bus
  // half-dies (usb_sof.h), so gate on SOF liveness.
  if (usb_sof_alive()) {
    if (len >= 2 && msg[0] == 0xF0) {
      if (tx_sx_usb < 0xFFFF) ++tx_sx_usb;
      usbMIDI.sendSysEx(len, msg, true);
    }
    else if (len == 3 && msg[0] == 0x90) usbMIDI.sendNoteOn(msg[1], msg[2], 1);
    else if (len == 3 && msg[0] == 0x80) usbMIDI.sendNoteOff(msg[1], msg[2], 1);
  } else if (is_sx && tx_sx_nosof < 0xFFFF) {
    ++tx_sx_nosof;   // the silent one: queued to DIN, never offered to USB
    txf_dirty = true;
  }
#endif
  return true;
}

// Leave this many bytes free in the UART TX FIFO when pumping the queue, so the
// realtime / soft-thru direct writes below always have room and never have to
// BLOCK. A blocked write stalls the main loop, and a stalled loop lets the RX
// FIFO overflow — dropping incoming MIDI-clock pulses, which slips the sequencer
// behind the DAW. This was the "goes out of time once the hats are playing" bug:
// the extra Note On/Off traffic kept the TX FIFO full, so each clock-forward
// blocked. Realtime bytes are 1 byte each and only a few land per poll, so this
// headroom is plenty.
static constexpr uint8_t TX_RT_RESERVE = 8;

// Write one MIDI-OUT byte only if the UART has room; never block the loop. Used
// for realtime + soft-thru, where a dropped byte is far cheaper than a stall.
static inline void tx_raw(uint8_t b) {
  if (Serial1.availableForWrite() > 0) Serial1.write(b);
#ifdef SUPEROS_USB_MIDI
  if (b >= 0xF8 && usb_sof_alive()) usbMIDI.sendRealTime(b);  // forwarded clock -> USB too
#endif
}

static void tx_pump() {
  int room = (int)Serial1.availableForWrite() - TX_RT_RESERVE;
  while (txq_count > 0 && room-- > 0) {
    Serial1.write(txq[txq_head]);
    txq_head = (uint16_t)((txq_head + 1) % sizeof(txq));
    txq_count--;
  }
}

// ---------------------------------------------------------------------------
// Outgoing message builders
// ---------------------------------------------------------------------------
static void send_ack(uint8_t status) {
  const uint8_t msg[5] = { 0xF0, SYX_MFR, CMD_ACK, status, 0xF7 };
  midi_tx_msg(msg, sizeof(msg));
}

void midi_send_step_position(uint8_t pat) {
  const uint8_t msg[5] = { 0xF0, SYX_MFR, CMD_STEP_POS, (uint8_t)(pat & 0x1F), 0xF7 };
  midi_tx_msg(msg, sizeof(msg));   // advisory: ok to drop when the queue is busy
}

static void send_active_pattern(uint8_t pat) {
  const uint8_t msg[5] = { 0xF0, SYX_MFR, CMD_ACTIVE_PAT, (uint8_t)(pat & 0x1F), 0xF7 };
  midi_tx_msg(msg, sizeof(msg));
}

// Settings dump (0x31): the three global config values, one 7-bit byte each.
static bool settings_save_pending = false;   // a 0x32 set awaiting a flash write

void midi_send_settings() {
  // sysex_enable is APPENDED so older decoders that read three bytes are
  // unaffected (the 0x49 clk_ambient discipline).
  const uint8_t msg[8] = { 0xF0, SYX_MFR, CMD_SETTINGS_DUMP,
                           (uint8_t)(g_settings.midi_channel & 0x7F),
                           (uint8_t)(g_settings.clock_source & 0x7F),
                           (uint8_t)(g_settings.out_mode     & 0x7F),
                           (uint8_t)(g_settings.sysex_enable & 0x7F), 0xF7 };
  midi_tx_msg(msg, sizeof(msg));
}

// Version reply (0x35): the build's version + git rev as 7-bit ASCII.
static void midi_send_version() {
  static const char v[] = SUPEROS_VERSION;
  uint8_t msg[4 + sizeof(v) - 1];
  uint8_t n = 0;
  msg[n++] = 0xF0; msg[n++] = SYX_MFR; msg[n++] = CMD_VERSION;
  for (uint8_t i = 0; v[i]; ++i) msg[n++] = (uint8_t)(v[i] & 0x7F);
  msg[n++] = 0xF7;
  midi_tx_msg(msg, n);
}

// D650C mask-ROM status (0x36 -> 0x37). In combined builds the ROM lives in
// the internal EEPROM or, on SUPEROS_FRAM builds, the SPI FRAM (rom_store.h
// layout: magic byte, sum16, 2 KB data; the d650_st_* shims in combined.h
// pick the backend); a streaming sum check avoids needing a 2 KB buffer.
// ROM-embedded builds report 2 when the store is empty. Plain builds have no
// emulator: 0x7F = not applicable.
#ifdef SUPEROS_COMBINED
#include "combined.h"
static uint8_t rom_status() {
  // Cached after the first computation: the stored ROM cannot change while
  // SuperOS runs (uploads only happen in D650C mode, and switching firmware
  // reboots), and on the FRAM backend the 2 KB checksum streams over
  // bit-banged SPI (~20 ms), too slow for the editor's periodic status poll.
  static uint8_t s_cached = 0xFE;
  if (s_cached != 0xFE) return s_cached;
  if (d650_st_read(EE_ROM_MAGIC) == EE_ROM_MAGIC_VAL) {
    uint16_t s = 0;
    uint8_t buf[64];
    for (uint16_t i = 0; i < 2048; i += 64) {
      d650_st_read_block(buf, EE_ROM_DATA + i, 64);
      for (uint8_t j = 0; j < 64; ++j) s = (uint16_t)(s + buf[j]);
    }
    const uint16_t want = (uint16_t)d650_st_read(EE_ROM_SUM)
                        | ((uint16_t)d650_st_read(EE_ROM_SUM + 1) << 8);
    if (s == want) return s_cached = 1;
  }
#ifdef D650_ROM_EMBEDDED
  return s_cached = 2;
#else
  return s_cached = 0;
#endif
}
#else
static uint8_t rom_status() { return 0x7F; }
#endif

// FRAM bench probe (0x38 -> 0x39): RDID + RDSR + write/readback on the 303
// CPU board's CY15B104Q. Harmless on boards without the FRAM (PORTA is not
// routed anywhere on the Teensy adapter): the reply just reads as a dead bus.
#include "fram.h"
static void midi_send_fram_status() {
  uint8_t raw[11];
  raw[10] = Fram::probe(raw, &raw[9]);
  uint8_t msg[4 + sizeof(raw) + (sizeof(raw) + 6) / 7];   // pack7 framing, like
  uint8_t n = 0;                                          // the 303's 0x31 reply
  msg[n++] = 0xF0; msg[n++] = SYX_MFR; msg[n++] = CMD_FRAM_STATUS;
  n = (uint8_t)(n + pack7(raw, sizeof(raw), msg + n));
  msg[n++] = 0xF7;
  midi_tx_msg(msg, n);
}

static void midi_send_rom_status() {
  const uint8_t msg[5] = { 0xF0, SYX_MFR, CMD_ROM_STATUS, rom_status(), 0xF7 };
  midi_tx_msg(msg, sizeof(msg));
}

// USB bring-up probe (0x3B -> 0x3C): live USB-engine registers, the frame
// counter sampled twice 2.5 ms apart (full-speed SOFs must advance it; if it
// is stuck, every usb_sof_alive() TX-mirror gate stays shut), the gate's
// verdict, and raw vs drained matrix samples for the phantom-RUN hunt.
// Reply payload is nibble-encoded: each raw byte as [hi, lo], 7-bit safe.
// Layout: USBCON UDCON UDIEN UDINT usb_configuration FNL_a FNH_a FNL_b FNH_b
//         gate rawPINB(parked) drainedStatus drainedCell3 rawPINB(parked)
#ifdef SUPEROS_USB_MIDI
extern "C" { extern volatile uint8_t usb_configuration; }
#endif
uint8_t g_probe_run = 0, g_probe_step = 0;  // set each loop pass in main.cpp
uint8_t g_probe_loop_avg = 0, g_probe_loop_max = 0;  // loop pass period, 16 us units
uint8_t g_probe_mode = 0, g_probe_keys = 0;          // mode/inst/tool + held keys
uint8_t g_probe_frame_lo = 0, g_probe_frame_hi = 0;  // the LED frame being shown
// G10 / claim-020: the tempo-blink phase and which clock is driving it, so the
// indicator can be verified over the wire instead of by watching an LED. The
// phase is the thing under test; the source byte is what stops a PASS being
// read off a machine that was never slaved in the first place.
uint8_t g_probe_half_tick = 0;              // blink phase, half-ticks mod 48
uint8_t g_probe_clk = 0;                    // 1 ext clock in charge, 2 clock_source=MIDI, 4 running
uint8_t g_pa_hold_bypass = 0;               // SysEx 0x3D: 1 = PA-holds off (bench)
uint16_t g_frame_override = 0;              // SysEx 0x3E LED test frame
uint8_t  g_frame_override_en = 0;
// LED column dwell. 25 us (the July value) made the solid-lit-row ghost
// visible: the residual row charge that bleeds into the other columns is
// fixed per column engage, so dimming the real LEDs 6x raised the ghost's
// relative brightness above threshold. 100 us puts the real LEDs 4x over
// it again (the 150 us era never showed ghosts) while keeping the scan
// pass ~1.4 ms for tempo-clock sampling. Live-tunable via SysEx 0x3F.
uint8_t  g_led_dwell_us = 100;
// TightSnapshot clamp-release delay, 3-cycle (187.5 ns) units (hw.h).
// Live-tunable via SysEx 0x3F byte 2 against the 0x40 rebound trace.
// 2 (~470 ns at the pad) is the bench-proven point (2026-08-02 night):
// at 4 (~660 ns) the pumped column rails crossed threshold inside the
// window and step taps chained across columns; at 2 the panel tested
// clean (taps, holds, chords) while TAP/FUNCTION/GROUP real drives
// still register. Raise only against 0x40 trace data.
uint8_t  g_tight_release_n = 2;
// FRZCLK micro-freeze bench gate (USB_C_STATUS.md open item 3): 1 = every
// TightSnapshot halts the USB engine clock across its release window, so the
// rectifier pump has no source while the PA0-2 nets are read. RAM only, off
// by default, live via SysEx 0x3F byte 4. Judge with 0x40/0x48 traces plus
// 0x3B sof_alive over sustained traffic before trusting enumeration survives.
uint8_t  g_tight_freeze = 0;
// 7D 40 -> 7D 41: clamp-release rebound trace (bench). Park the selects so
// the status group gates onto PA, release the PB0-2 clamp ONCE, then take
// 16 back-to-back PINB samples 3 cycles apart -- 187.5 ns at 16 MHz, 750 ns
// at the shipping 4 MHz, so the trace SPAN is 3 us or 12 us depending on the
// clock and a trace is only comparable to another at the same divide. First
// sample ~2 cycles after the release. The 3-cycle figure is enforced by
// inline asm (bench_sample16_quiet); until 2026-08-25 it was aspirational
// and the real spacing was 7.
// Idle trace = the pump alone (how fast each phantom rebuilds); trace with
// RUN (or TAP) held = the real drive. The sample index where they separate
// is the usable read window per net; feed it to 0x3F byte 2. Unplugged
// (clamp not engaged) the release is a no-op and all 16 samples just show
// the parked lines. Interrupt-atomic; the single 3 us release costs the
// matrix less pump charge than four scan passes.
// The 16 samples, with an EXACT and stated timebase. Both blocks are inline
// asm on purpose: written as plain C, gcc spilled raw[] to the stack and
// recomputed the frame pointer around every store, so the real spacing was
// 7 cycles, not the 3 this file has claimed since the trace was written
// (corrected 2026-08-25, A606). That mattered twice over. The documented
// workflow is "read the crossing index off the trace and feed it to SysEx
// 0x3F byte 2", and that knob counts _delay_loop_1 iterations, which really
// are 3 cycles, so the trace was over-stating the available window by 2.3x.
// And finding 17 read "sample 1 already high" as a rebound inside one AVR
// cycle; at 7 cycles per sample the same trace only bounds the crossing
// between +2 and +9 cycles.
//   quiet: in (1) + st Z+ (2)                        = 3 cycles per sample
//   aggr : out (1) + in (1) + st Z+ (2)              = 4 cycles per sample,
//          with an aggressor edge exactly 2 cycles before each sample
//   both : out + out + in + st Z+                    = 6 cycles per sample
//
// Each block RELEASES THE CLAMP ITSELF, as its first instruction, so sample 0
// lands a fixed and known 1 cycle (quiet) or 2 cycles (aggressed) after the
// release in every mode. Released by the caller instead, the switch that picks
// the mode sits between the DDRB write and the call, and the offset then
// differs per mode by several cycles, which at 16 MHz is the whole quantity
// under measurement.
static __attribute__((noinline)) void bench_sample16_quiet(uint8_t *p, uint8_t rel) {
  asm volatile(
      "out  %[ddrb], %[rel]        \n\t"
      ".rept 16                    \n\t"
      "in   __tmp_reg__, %[pinb]   \n\t"
      "st   Z+, __tmp_reg__        \n\t"
      ".endr                       \n\t"
      : "+z"(p)
      : [pinb] "I"(_SFR_IO_ADDR(PINB)), [ddrb] "I"(_SFR_IO_ADDR(DDRB)),
        [rel] "r"(rel)
      : "memory");
}
// One aggressor variant per candidate harness, because "some switching net
// couples" is not an answer: the fix differs entirely depending on WHICH.
//   PORTC = the 606's RAM address bus + instrument data. Runs to the voice
//           board, a different connector from the panel.
//   PORTF high nibble = the four STEP-LED row drives. These share the panel
//           connector with the status nets being pumped, so if the aggressor
//           is the panel harness this is the one that reaches it. The low
//           nibble stays 0x0F (scan selects inactive-high) so no column sinks
//           and nothing lights during the window.
#define BENCH_AGGR16(fname, port, hi_v, lo_v)                                 \
  static __attribute__((noinline)) void fname(uint8_t *p, uint8_t rel) {      \
    const uint8_t hi = (hi_v), lo = (lo_v);                                   \
    asm volatile("out  %[ddrb], %[rel]      \n\t"                             \
                 ".rept 8                   \n\t"                             \
                 "out  %[prt], %[hi]        \n\t"                             \
                 "in   __tmp_reg__, %[pinb] \n\t"                             \
                 "st   Z+, __tmp_reg__      \n\t"                             \
                 "out  %[prt], %[lo]        \n\t"                             \
                 "in   __tmp_reg__, %[pinb] \n\t"                             \
                 "st   Z+, __tmp_reg__      \n\t"                             \
                 ".endr                     \n\t"                             \
                 : "+z"(p)                                                    \
                 : [prt] "I"(_SFR_IO_ADDR(port)),                             \
                   [pinb] "I"(_SFR_IO_ADDR(PINB)), [hi] "r"(hi), [lo] "r"(lo),\
                   [ddrb] "I"(_SFR_IO_ADDR(DDRB)), [rel] "r"(rel)             \
                 : "memory");                                                 \
  }
BENCH_AGGR16(bench_sample16_portc, PORTC, 0xFF, 0x00)   // 4 cycles per sample
BENCH_AGGR16(bench_sample16_portf, PORTF, 0xFF, 0x0F)   // 4 cycles per sample
static __attribute__((noinline)) void bench_sample16_both(uint8_t *p, uint8_t rel) {
  const uint8_t chi = 0xFF, clo = 0x00, fhi = 0xFF, flo = 0x0F;
  asm volatile("out  %[ddrb], %[rel]      \n\t"
               ".rept 8                   \n\t"
               "out  %[pc], %[chi]        \n\t"
               "out  %[pf], %[fhi]        \n\t"
               "in   __tmp_reg__, %[pinb] \n\t"
               "st   Z+, __tmp_reg__      \n\t"
               "out  %[pc], %[clo]        \n\t"
               "out  %[pf], %[flo]        \n\t"
               "in   __tmp_reg__, %[pinb] \n\t"
               "st   Z+, __tmp_reg__      \n\t"
               ".endr                     \n\t"
               : "+z"(p)
               : [pc] "I"(_SFR_IO_ADDR(PORTC)), [pf] "I"(_SFR_IO_ADDR(PORTF)),
                 [pinb] "I"(_SFR_IO_ADDR(PINB)), [chi] "r"(chi), [clo] "r"(clo),
                 [fhi] "r"(fhi), [flo] "r"(flo),
                 [ddrb] "I"(_SFR_IO_ADDR(DDRB)), [rel] "r"(rel)
               : "memory");
}
static void midi_send_rebound_trace(bool freeze) {
  uint8_t raw[16];
  PORTF = 0x0F;                        // park: status group gated onto PA
  delayMicroseconds(40);
  const uint8_t sreg = SREG;
  cli();
  // Optional FRZCLK micro-freeze (7D 40 <flags> bit0): halt the USB engine
  // clock for just the 16-sample window (~13 us at 4 MHz), so the trace shows
  // the nets' rebound with the pump SOURCE dead rather than merely drained.
  // The discriminator for USB_C_STATUS.md open item 3: frozen-flat where the
  // unfrozen trace climbs = the pump dies with the engine clock; identical
  // traces = the reservoir refill dominates and the micro-freeze buys nothing.
  const uint8_t usbcon_was = USBCON;
  if (freeze) USBCON = (uint8_t)(usbcon_was | _BV(FRZCLK));
  const uint8_t ddr_was = DDRB;        // restore, don't assume: engaging a
  bench_sample16_quiet(raw, (uint8_t)(ddr_was & ~0xF7));   // releases the clamp
  DDRB = ddr_was;                      // the panel low for a pass unplugged
  if (freeze) USBCON = usbcon_was;
  SREG = sreg;
  uint8_t msg[4 + 2 * sizeof(raw)];
  uint8_t m = 0;
  msg[m++] = 0xF0; msg[m++] = SYX_MFR; msg[m++] = 0x41;
  for (uint8_t i = 0; i < 16; ++i) {
    msg[m++] = (uint8_t)(raw[i] >> 4);
    msg[m++] = (uint8_t)(raw[i] & 0x0F);
  }
  msg[m++] = 0xF7;
  midi_tx_msg(msg, m);
}
// 7D 48 <clkps> <aggr> <dwell> -> 7D 49: clock-and-activity rebound sweep.
// Bench only, RAM state only, restores every register it touches. claim-039,
// gate G13.
//
// WHY A NEW OPCODE RATHER THAN THREE FLASHES OF 0x40. The phantom tracks the
// CORE clock (16 MHz dirty, findings 15-19; 8 MHz clean, finding 22; 4 MHz
// clean, finding 19) while the USB engine sits at 48 MHz off the PLL at every
// divide. Two simulated mechanisms are already refuted (claim-039): a
// bottom-clamper cannot hold the steady level finding 17 measured, and a peak
// detector charges to the same level at any rate. The survivors are (C) an
// aggressor whose amplitude follows the core's switching current, and (D) a
// real discharge path with tau near the clock period. Running the plain 0x40
// trace at three clocks cannot separate them: its samples are 3 CORE cycles
// apart, so the sample grid is locked to the clock under test and a
// cycle-locked pump aliases the same way at every divide.
//
// So vary the two independently, in one build:
//   clkps  CLKPR prescaler FOR THE WINDOW ONLY. 0=16, 1=8, 2=4, 3=2, 4=1 MHz.
//   aggr   0 = quiet (instruction fetch only, samples 3 cycles apart, i.e.
//              exactly the 0x40 trace at the requested clock)
//          1 = PORTC driven hard, one edge between every sample. PORTC is the
//              606's RAM address bus plus the four instrument-data bits, the
//              widest external switcher on this machine, and it runs to the
//              VOICE board. RAM CE/WE (PI0/PI1) and COMMON TRIG (PI2) are
//              untouched, so nothing is written and no voice fires.
//          2 = PORTF step-LED rows, which share the PANEL connector with the
//              status nets being pumped. Selects stay inactive-high.
//          3 = both.
// Modes 1 and 2 are the ones that matter: they separate "some switching net
// couples" (useless) from "THIS harness couples" (a fix).
// Model C predicts the net follows ACTIVITY, so aggr=1 can raise it at a clock
// measured clean. Model D predicts activity is irrelevant and only the clock
// rate moves it. Different observable curves from the same 16 samples.
//
// The reply carries its own clock check, because a build must never be trusted
// about its own clock: n_iter counts a fixed tight loop across one USB frame,
// and the frame counter runs off the PLL, immune to CLKPR. The RATIO of n_iter
// between two clkps values IS the divide, measured, and needs no calibration
// of the loop's cycle cost.
#ifdef SUPEROS_USB_MIDI
static uint16_t bench_frame_iters() {
  uint16_t n = 0;
  uint8_t f = UDFNUML;
  while (UDFNUML == f) { }           // align to a frame edge first
  f = UDFNUML;
  while (UDFNUML == f && n < 16383) ++n;
  return n;
}
#endif
// noinline on purpose: inlined into rx_byte this function's unrolled asm made
// the enclosing block big enough that a 7-bit PC-relative back-branch in an
// adjacent loop could not reach, and the link failed.
static __attribute__((noinline)) void
midi_bench_clock_trace(uint8_t clkps, uint8_t aggr, uint16_t dwell) {
  uint8_t raw[16];
  if (clkps > 4) clkps = 4;          // never slower than 1 MHz: USB is unserviced
  // Equal REAL-time dwell at every prescaler (~33 ms), so the window is the
  // same experiment at each clock and short enough that the host does not see
  // the device go quiet.
  const uint16_t cap = (uint16_t)512 >> clkps;
  if (dwell > cap) dwell = cap;

  PORTF = 0x0F;                      // park: status group gated onto PA
  delayMicroseconds(40);
  wdt_reset();

  const uint8_t sreg = SREG;
  cli();
  const uint8_t clk_was   = CLKPR & 0x0F;
  const uint8_t ddrc_was  = DDRC;
  const uint8_t portc_was = PORTC;
  CLKPR = _BV(CLKPCE);
  CLKPR = clkps;

  uint16_t n_iter = 0;
#ifdef SUPEROS_USB_MIDI
  n_iter = bench_frame_iters();      // measures the divide, and settles 1 ms
#endif

  if (aggr & 1) DDRC = 0xFF;         // PORTF is already all-output (LED rows)
  // Two link-level constraints shaped this loop, both hit and both fixed here.
  // The switch stays OUTSIDE the tight loop, and the inner trip count is read
  // through a volatile so gcc cannot see 128 and fully unroll it: unrolled, the
  // body ran to ~512 bytes and the outer back-branch fell outside the 7-bit
  // PC-relative range, which is a link error, not a warning.
  volatile uint8_t inner = 128;
  for (uint16_t k = 0; k < dwell; ++k) {
    const uint8_t n = inner;
    switch (aggr & 3) {
      case 1:
        for (uint8_t j = n; j; --j) { PORTC = 0xFF; PORTC = 0x00; }
        break;
      case 2:
        for (uint8_t j = n; j; --j) { PORTF = 0xFF; PORTF = 0x0F; }
        break;
      case 3:
        for (uint8_t j = n; j; --j) { PORTC = 0xFF; PORTF = 0xFF;
                                      PORTC = 0x00; PORTF = 0x0F; }
        break;
      default:
        _delay_loop_2(256);
        break;
    }
    wdt_reset();
  }

  // Dispatch FIRST, release inside the block: the switch must not sit between
  // the clamp release and sample 0.
  // aggr bit2 = FRZCLK micro-freeze across the sample window only (the dwell
  // above stays unfrozen, so the experiment isolates the release window; the
  // n_iter frame measurement ran earlier, before any freeze, or its UDFNUML
  // wait would never terminate). This is the decisive shot for
  // USB_C_STATUS.md open item 3: clkps=0 puts the CORE at 16 MHz for the
  // window, where the pump is known-dirty, and the freeze bit then asks
  // whether killing the engine clock kills the pump.
  const uint8_t ddr_was = DDRB;      // restore, don't assume (see 0x40)
  const uint8_t rel = (uint8_t)(ddr_was & ~0xF7);
  const uint8_t usbcon_was = USBCON;
  if (aggr & 4) USBCON = (uint8_t)(usbcon_was | _BV(FRZCLK));
  switch (aggr & 3) {
    case 1:  bench_sample16_portc(raw, rel); break;
    case 2:  bench_sample16_portf(raw, rel); break;
    case 3:  bench_sample16_both(raw, rel);  break;
    default: bench_sample16_quiet(raw, rel); break;
  }
  DDRB = ddr_was;
  if (aggr & 4) USBCON = usbcon_was;

  PORTF = 0x0F;                      // selects back to parked-inactive
  PORTC = portc_was;
  DDRC  = ddrc_was;
  CLKPR = _BV(CLKPCE);
  CLKPR = clk_was;                   // back to the build's own divide
  SREG  = sreg;

  uint8_t msg[12 + 2 * sizeof(raw)];
  uint8_t m = 0;
  msg[m++] = 0xF0; msg[m++] = SYX_MFR; msg[m++] = 0x49;
  msg[m++] = (uint8_t)(clkps & 0x0F);
  msg[m++] = (uint8_t)(aggr & 0x0F);
  msg[m++] = (uint8_t)(dwell & 0x7F);
  msg[m++] = (uint8_t)((dwell >> 7) & 0x7F);
  msg[m++] = (uint8_t)(n_iter & 0x7F);
  msg[m++] = (uint8_t)((n_iter >> 7) & 0x7F);
  for (uint8_t i = 0; i < 16; ++i) {
    msg[m++] = (uint8_t)(raw[i] >> 4);
    msg[m++] = (uint8_t)(raw[i] & 0x0F);
  }
  // AMBIENT CLKPR, sampled at the top of this function before the window
  // touched it. 0x48 sets the prescaler for its own window, so every number
  // above describes the WINDOW's clock and not the clock the machine actually
  // runs at: a build that lost its CLKPR write (finding 14) still returns a
  // textbook /2 ratio between two 0x48 windows, because each window sets its
  // own divide. This byte is the only thing in the reply that answers "what
  // clock is this machine on", and until it existed that answer was an
  // INFERENCE from the build-side env audit plus loop_avg. Appended at the END
  // so decoders that index the fixed header and the 16 raw pairs are unaffected.
  msg[m++] = (uint8_t)(clk_was & 0x0F);
  msg[m++] = 0xF7;
  midi_tx_msg(msg, m);
}
static void midi_send_usb_probe() {
  uint8_t raw[40];   // 22 prefix + 8 TX accounting + 2 G10; widened with the
                     // G10 pair, which would otherwise have exactly filled 32
  uint8_t n = 0;
#ifdef SUPEROS_USB_MIDI
  raw[n++] = USBCON; raw[n++] = UDCON; raw[n++] = UDIEN; raw[n++] = UDINT;
  raw[n++] = usb_configuration;
  raw[n++] = UDFNUML; raw[n++] = UDFNUMH;
  delayMicroseconds(2500);
  raw[n++] = UDFNUML; raw[n++] = UDFNUMH;
  raw[n++] = usb_sof_alive() ? 1 : 0;
#else
  for (uint8_t i = 0; i < 10; ++i) raw[n++] = 0x7F;
#endif
  PORTF = 0x0F;                        // park: status group gated onto PA
  delayMicroseconds(40);
  raw[n++] = PINB;                     // RAW undrained sample: live noise view
  uint8_t cell[4], status;
  hw::ScanMatrix(cell, &status);       // the real (drained in USB builds) path
  raw[n++] = status;
  raw[n++] = cell[3];
  PORTF = 0x0F;
  delayMicroseconds(40);
  raw[n++] = PINB;                     // parked raw again, post-scan
  raw[n++] = g_probe_run;              // transport run latch (plug-mode chord check)
  raw[n++] = g_probe_step;             // engine step counter
  raw[n++] = g_probe_loop_avg;         // loop pass period avg, 16 us units
  raw[n++] = g_probe_loop_max;         // worst pass since last probe, 16 us units
  g_probe_loop_max = 0;
  raw[n++] = g_probe_mode;             // bits1:0 mode, 4:2 instrument, 5 midi-transport, 6 tool
  raw[n++] = g_probe_keys;             // held: 1 FN, 2 CLEAR, 4 GROUP, 8 TAP, 16 RUN
  raw[n++] = g_probe_frame_lo;         // LED frame as shown
  raw[n++] = g_probe_frame_hi;
  // claim-086 TX accounting, APPENDED AT THE END so every existing 0x3C
  // decoder is unaffected: they index a fixed prefix, and usbprobe.swift takes
  // prefix(28). Same discipline as 0x49's clk_ambient byte. Little-endian
  // pairs. Snapshot is taken here, BEFORE this reply is handed to
  // midi_tx_msg, so the counters never include the message reporting them.
  raw[n++] = (uint8_t)(tx_sx_offered & 0xFF);
  raw[n++] = (uint8_t)(tx_sx_offered >> 8);
  raw[n++] = (uint8_t)(tx_sx_usb & 0xFF);
  raw[n++] = (uint8_t)(tx_sx_usb >> 8);
  raw[n++] = (uint8_t)(tx_sx_nosof & 0xFF);
  raw[n++] = (uint8_t)(tx_sx_nosof >> 8);
  raw[n++] = (uint8_t)(tx_sx_qfull & 0xFF);
  raw[n++] = (uint8_t)(tx_sx_qfull >> 8);
  // G10 / claim-020 tempo-blink telemetry, APPENDED AFTER the TX pairs for the
  // same reason they were appended after the panel bytes. Putting these two
  // beside the other g_probe_* bytes at index 22 would have been the obvious
  // place and would have shifted the TX counters by two: `txcount.py` hardcodes
  // FIRST = 22, so offered/usb/nosof/qfull would have silently decoded as
  // plausible wrong numbers in the very tool that detects resets by watching
  // those counters DECREASE. Caught before flashing, by reading the decoder
  // rather than the firmware.
  raw[n++] = g_probe_half_tick;        // blink phase, half-ticks mod 48  (idx 30)
  raw[n++] = g_probe_clk;              // 1 ext in charge, 2 src=MIDI, 4 running (31)
  uint8_t msg[4 + 2 * sizeof(raw)];
  uint8_t m = 0;
  msg[m++] = 0xF0; msg[m++] = SYX_MFR; msg[m++] = CMD_USB_STATUS;
  for (uint8_t i = 0; i < n; ++i) {
    msg[m++] = (uint8_t)(raw[i] >> 4);
    msg[m++] = (uint8_t)(raw[i] & 0x0F);
  }
  msg[m++] = 0xF7;
  midi_tx_msg(msg, m);
}

// Panel-edit broadcasts: keep the web editor's copy live while writing on the
// 606 (step entry, tap write, chase-delete, length, scale). Tiny messages,
// human-rate — fine to drop if the queue is somehow full.
void midi_send_step_update(uint8_t pat, uint8_t inst, uint8_t step, bool on) {
  // step is 0..63 (64-step patterns): mask to 7 bits, NOT 4 — & 0x0F reported
  // the wrong step for anything past step 16.
  const uint8_t msg[8] = { 0xF0, SYX_MFR, CMD_STEP_UPDATE, (uint8_t)(pat & 0x1F),
                           (uint8_t)(inst & 7), (uint8_t)(step & 0x3F), (uint8_t)(on ? 1 : 0), 0xF7 };
  midi_tx_msg(msg, sizeof(msg));
}
void midi_send_length_update(uint8_t pat, uint8_t len) {
  const uint8_t msg[6] = { 0xF0, SYX_MFR, CMD_LENGTH_UPDATE, (uint8_t)(pat & 0x1F),
                           (uint8_t)(len & 0x7F), 0xF7 };   // 1..64 needs 7 bits
  midi_tx_msg(msg, sizeof(msg));
}
void midi_send_scale_update(uint8_t pat, uint8_t scale) {
  const uint8_t msg[6] = { 0xF0, SYX_MFR, CMD_SCALE_UPDATE, (uint8_t)(pat & 0x1F),
                           (uint8_t)(scale & 3), 0xF7 };
  midi_tx_msg(msg, sizeof(msg));
}

// Build + queue a pattern or track dump: F0 7D <cmd> <idx> <xor_lo> <xor_hi> <packed> F7
static bool send_dump(uint8_t cmd, uint8_t idx, const uint8_t *raw, uint8_t raw_len) {
  uint8_t msg[7 + MAX_PACKED];     // sized for the larger of pattern / track
  const uint8_t x = xor_bytes(raw, raw_len);
  msg[0] = 0xF0; msg[1] = SYX_MFR; msg[2] = cmd; msg[3] = idx;
  msg[4] = x & 0x7F; msg[5] = (uint8_t)((x >> 7) & 1);
  const uint16_t packed = pack7(raw, raw_len, msg + 6);
  msg[6 + packed] = 0xF7;
  return midi_tx_msg(msg, (uint16_t)(7 + packed));
}

// Dump requests wait here until the TX queue has room (a request burst from
// the editor must not silently lose replies).
static uint32_t pending_pat_dumps = 0;   // bit per pattern
static uint8_t  pending_trk_dumps = 0;   // bit per track

// Queue a full pattern dump (0x11) toward the editor — used after PATTERN
// CLEAR on the panel, where per-step broadcasts would take 16 messages.
void midi_send_pattern_dump(uint8_t pat) {
  if (pat < NUM_PATTERNS) pending_pat_dumps |= (uint32_t)1 << pat;
}

static void service_pending_dumps(Engine &eng) {
  uint8_t raw[MAX_RAW];
  for (uint8_t p = 0; p < NUM_PATTERNS && pending_pat_dumps; ++p) {
    if (!(pending_pat_dumps & ((uint32_t)1 << p))) continue;
    Pattern tmp; eng.ReadPattern(p, tmp); serialize_pattern(tmp, raw);
    if (!send_dump(CMD_PATTERN_DUMP, p, raw, PATTERN_BYTES)) return;   // queue full, retry next pass
    pending_pat_dumps &= ~((uint32_t)1 << p);
  }
  for (uint8_t t = 0; t < NUM_TRACKS && pending_trk_dumps; ++t) {
    if (!(pending_trk_dumps & ((uint8_t)1 << t))) continue;
    serialize_track(eng.track[t], raw);
    if (!send_dump(CMD_TRACK_DUMP, t, raw, TRACK_BYTES)) return;
    pending_trk_dumps &= ~((uint8_t)1 << t);
  }
}

// ---------------------------------------------------------------------------
// RX: SysEx capture + dispatch
// ---------------------------------------------------------------------------
// Largest inner message: push pattern = 7D + cmd + idx + 2 xor + PACKED_PATTERN.
static uint8_t  rx_buf[5 + MAX_PACKED + 2];
static uint16_t rx_len     = 0;
static bool    rx_active   = false;   // between F0 and F7
static bool    rx_overflow = false;
static bool     save_pending = false;  // pushed data awaiting a flash save
static uint32_t last_rx_ms   = 0;      // for the idle-save gate

static void handle_push_pattern(Engine &eng) {
  // rx_buf: 7D 12 <pat> <xor_lo> <xor_hi> <packed...>
  if (rx_len < 5 + PACKED_PATTERN) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t pat = rx_buf[2];
  if (pat >= NUM_PATTERNS) { send_ack(ACK_BAD_INDEX); return; }
  uint8_t raw[PATTERN_BYTES];
  if (!unpack7(rx_buf + 5, (uint16_t)(rx_len - 5), raw, PATTERN_BYTES)) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t x = (uint8_t)(rx_buf[3] | (rx_buf[4] << 7));
  if (xor_bytes(raw, PATTERN_BYTES) != x) { send_ack(ACK_BAD_CHECKSUM); return; }
  Pattern tmp; deserialize_pattern(tmp, raw);   // clamps length/scale
  eng.WritePattern(pat, tmp);                    // to cache (dirty) or flash/deferred
  save_pending = true;
  send_ack(ACK_OK);
}

static void handle_push_track(Engine &eng) {
  // rx_buf: 7D 26 <trk> <xor_lo> <xor_hi> <packed...>
  if (rx_len < 5 + PACKED_TRACK) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t trk = rx_buf[2];
  if (trk >= NUM_TRACKS) { send_ack(ACK_BAD_INDEX); return; }
  uint8_t raw[TRACK_BYTES];
  if (!unpack7(rx_buf + 5, (uint16_t)(rx_len - 5), raw, TRACK_BYTES)) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t x = (uint8_t)(rx_buf[3] | (rx_buf[4] << 7));
  if (xor_bytes(raw, TRACK_BYTES) != x) { send_ack(ACK_BAD_CHECKSUM); return; }
  deserialize_track(eng.track[trk], raw);       // clamps len + pattern indices
  eng.mark_trk_dirty(trk);
  save_pending = true;
  send_ack(ACK_OK);
}

// Select a pattern or range chain remotely (web editor pill click / drag).
// Same semantics as the panel: immediate when stopped, queued at the next
// pattern wrap when running. The displayed group follows so the panel LEDs
// show what was just selected.
static void handle_select(Engine &eng, uint8_t &disp_group) {
  if (rx_buf[1] == CMD_SELECT_PAT) {
    if (rx_len < 3 || rx_buf[2] >= NUM_PATTERNS) return;
    eng.SelectPattern(rx_buf[2]);
    disp_group = rx_buf[2] / 16;
    return;
  }
  // CMD_SELECT_CHAIN: 7D 1A <n> <p0..pn-1>
  if (rx_len < 3) return;
  const uint8_t n = rx_buf[2];
  if (n < 1 || n > CHAIN_MAX || rx_len < (uint16_t)(3 + n)) return;
  uint8_t pats[CHAIN_MAX];
  for (uint8_t i = 0; i < n; ++i) {
    pats[i] = rx_buf[3 + i];
    if (pats[i] >= NUM_PATTERNS) return;
  }
  if (n == 1) eng.SelectPattern(pats[0]);
  else        eng.SelectChain(pats, n);
  disp_group = pats[0] / 16;
}

// --- G4 shared live-edit incoming handlers (claim-014, docs/EDIT_OPCODES.md) --
// These are the INCOMING (host->machine) side of opcodes the 606 previously only
// EMITTED as panel notifications; direction disambiguates. Every edit acks 0x14;
// an out-of-range pat/step/inst/length acks status 2 (ACK_BAD_INDEX), never a
// silent drop. Edits go through the cache-aware ReadPattern/WritePattern, so an
// edit to the playing (cached) pattern applies live and one to any other slot
// writes flash -- the same path a whole-pattern push uses.

// 0x16 SET STEP: [pat, step, inst, state]. state 1 = add, 0 = remove.
static void handle_set_step(Engine &eng) {
  if (rx_len < 6) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t pat = rx_buf[2], step = rx_buf[3], inst = rx_buf[4], state = rx_buf[5];
  if (pat >= NUM_PATTERNS || step >= MAX_STEPS || inst >= NUM_INSTRUMENTS || state > 1) {
    send_ack(ACK_BAD_INDEX); return;
  }
  Pattern tmp; eng.ReadPattern(pat, tmp);
  if (state) tmp.step_set(inst, step); else tmp.step_clr(inst, step);
  eng.WritePattern(pat, tmp);
  send_ack(ACK_OK);
}

// 0x18 SET LENGTH: [pat, length], length 1..MAX_STEPS.
static void handle_set_length(Engine &eng) {
  if (rx_len < 4) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t pat = rx_buf[2], length = rx_buf[3];
  if (pat >= NUM_PATTERNS || length < 1 || length > MAX_STEPS) { send_ack(ACK_BAD_INDEX); return; }
  Pattern tmp; eng.ReadPattern(pat, tmp);
  tmp.length = length;
  eng.WritePattern(pat, tmp);
  send_ack(ACK_OK);
}

// 0x13 REQUEST ALL: no payload; queue one 0x11 dump per pattern (they drain as
// the TX queue frees). No ack: the dumps are the reply.
static void handle_request_all() {
  for (uint8_t p = 0; p < NUM_PATTERNS; ++p) midi_send_pattern_dump(p);
}

// 0x2E RANDOMIZE: [pat, lane, density, seed_lo, seed_hi]. CORE's claim-057
// ruling, docs/EDIT_OPCODES.md at 7749fb4. density 0..127 = probability each
// step is on (0 clears, 127 fills). seed 14-bit: 0 = machine entropy
// (non-reproducible), nonzero = deterministic (seeded xorshift16) so a G4
// capture repeats.
//
// `lane` replaces the retired `scope`. RANDOMIZE_LANE_ALL randomizes every
// lane; otherwise it is an explicit instrument index in the SAME numbering
// 0x16 SET STEP uses here (ACCENT=0, BD=1, SD=2, LT=3, HT=4, CY=5, OH=6,
// CH=7). A lane this machine does not have acks ACK_BAD_INDEX; it must NEVER
// widen silently to the whole pattern, which is the claim-057 bug. The reason
// `scope` had to go is worth keeping: `scope=1` meant "the selected
// instrument", which is device state the host does not control, so the same
// message produced different results depending on the panel. G4's pass
// condition compares two captures, so an edit that is not a total function of
// its own payload cannot be in a G4 schedule at all.
//
// The stream is advanced over EVERY lane and only the selected lane is
// written, so a lane's content is a function of (seed, density, lane) alone
// and does not depend on whether the message asked for one lane or all of
// them. Two consequences worth having: a single-lane randomize reproduces
// exactly that lane of the all-lane randomize with the same seed (the suite
// checks it), and the handler costs the same whatever `lane` says, so the
// argument cannot show up as timing in a G4 capture.
//
// A randomized lane also drops its ratchet and probability slots, because the
// bits they were bound to have been overwritten rather than moved (claim-056's
// second half). The clear is scoped to the lanes this message actually WROTE,
// so an unwritten lane keeps everything, and it happens on `tmp` before the
// write so the store never sees the intermediate state. The generator itself
// cannot do it: randomize.h is deliberately Pattern-free so the G12 model can
// compile it natively, and that cross-check is worth more than the symmetry.
static void handle_randomize(Engine &eng) {
  if (rx_len < 7) { send_ack(ACK_BAD_LENGTH); return; }
  const uint8_t pat = rx_buf[2], lane = rx_buf[3], density = rx_buf[4];
  const uint16_t seed = (uint16_t)(rx_buf[5] | (rx_buf[6] << 7));
  if (pat >= NUM_PATTERNS || density > 127 ||
      (lane != RANDOMIZE_LANE_ALL && lane >= NUM_INSTRUMENTS)) { send_ack(ACK_BAD_INDEX); return; }
  const uint16_t s = seed ? seed : (uint16_t)(micros() | 1u);
  Pattern tmp; eng.ReadPattern(pat, tmp);
  randomize_steps(&tmp.steps[0][0], NUM_INSTRUMENTS, NUM_SECTIONS, lane, density, s);
  for (uint8_t inst = 0; inst < NUM_INSTRUMENTS; ++inst) {
    if (lane != RANDOMIZE_LANE_ALL && lane != inst) continue;
    for (uint8_t sec = 0; sec < NUM_SECTIONS; ++sec) tmp.attrs_clear_section(inst, sec);
  }
  eng.WritePattern(pat, tmp);
  send_ack(ACK_OK);
}

// 0x44 -> 0x45 STATE PROBE (G12): the live engine state that 0x10 (pattern
// content) and 0x3B (USB/transport) do not expose, so a headless combinatorial
// test can OBSERVE chain / direction / mute, not just drive them. Reply is 6
// bytes nibble-encoded [hi,lo]: cur_pat, chain_len, chain_pos, play_dir,
// mute_mask, playhead_step. An agent that cannot observe a feature cannot test it.
static void handle_state_probe(Engine &eng) {
  const uint8_t st[6] = {
    (uint8_t)eng.cur_pat, (uint8_t)eng.chain_len, (uint8_t)eng.chain_pos,
    (uint8_t)eng.play_dir, (uint8_t)eng.mute_mask, g_probe_step
  };
  // A CHECKSUM, appended LAST so a decoder that reads only the six pairs is
  // unaffected: the 0x49 clk_ambient precedent, and the reason older tools do
  // not break on this. Every field above is a small integer whose legal range
  // is almost the whole byte, so a decoder off by one byte or one nibble
  // produces values that all look plausible. That matters because after CORE's
  // cbb3d3f the 0x45 frame is what `set_pattern.py --read --expect` REFUSES on,
  // so a silent misdecode does not read as garbage, it turns a refusal into a
  // pass. Seeded with the field count so a truncated frame is caught, and
  // weighted by position so a shifted or transposed decode is caught: a plain
  // sum or XOR cannot tell field order, which is the failure mode being sought.
  uint8_t ck = (uint8_t)(sizeof st);
  for (uint8_t i = 0; i < sizeof st; ++i)
    ck = (uint8_t)(ck + (uint8_t)((i + 1) * st[i]));
  ck &= 0x7F;

  uint8_t msg[4 + 14];
  uint8_t n = 0;
  msg[n++] = 0xF0; msg[n++] = SYX_MFR; msg[n++] = 0x45;
  for (uint8_t i = 0; i < 6; ++i) {
    msg[n++] = (uint8_t)(st[i] >> 4);
    msg[n++] = (uint8_t)(st[i] & 0x0F);
  }
  msg[n++] = (uint8_t)(ck >> 4);
  msg[n++] = (uint8_t)(ck & 0x0F);
  msg[n++] = 0xF7;
  midi_tx_msg(msg, n);
}

// 0x46 -> 0x47 STORE PROBE (G12): is the persistent store actually working?
// A dead store is invisible from the host, which is how claim-029 hid: the RAM
// pattern cache answers every read-back, so a push acks and reads back correct
// while nothing reaches flash, and only a reboot exposes it. Request is
// `7D 46 [pat]` (pat defaults to 0). Reply is 5 bytes nibble-encoded [hi,lo]:
// store_state, write_fails, stored_len, PATTERN_BYTES, pat. stored_len equal to
// PATTERN_BYTES means that slot is genuinely loadable; 0 means absent.
static void handle_store_probe() {
  const uint8_t pat = (rx_len >= 3) ? rx_buf[2] : 0;
  const uint8_t st[5] = {
    store_probe_state(), store_probe_write_fails(),
    store_probe_stored_len(pat), PATTERN_BYTES, pat
  };
  uint8_t msg[4 + 10];
  uint8_t n = 0;
  msg[n++] = 0xF0; msg[n++] = SYX_MFR; msg[n++] = 0x47;
  for (uint8_t i = 0; i < 5; ++i) {
    msg[n++] = (uint8_t)(st[i] >> 4);
    msg[n++] = (uint8_t)(st[i] & 0x0F);
  }
  msg[n++] = 0xF7;
  midi_tx_msg(msg, n);
}

// Used bytes of the record: magic + 6 x uint16 + 2 reset-flag bytes. Reserved
// for it in the EEPROM map is EE_N_TXFAULT and is larger; the static_assert
// below ties the two together so growing one without the other fails to
// build rather than reading into whatever comes next.
// 16, not 15: +15 is the RAW MCUSR the app itself saw, added 2026-08-26 when
// the mirror was found to be structurally incapable of reading anything but
// zero (see combined.cpp: the bootloader clears MCUSR before we run). Appended
// at the END so a decoder built for the 15-byte reply still parses the first
// 15 fields; a shorter reply means "this firmware cannot tell you", which the
// decoder must report as such and not as a zero.
static constexpr uint8_t TXF_BYTES = 16;

// 0x58 -> 0x59: the PERSISTED claim-086 TX fault record, read back out of
// EEPROM.
//
// MOVED FROM 0x4E, which was a COLLISION and never reached hardware. 0x4E is
// the fleet's shared ADDRESSED ENVELOPE (F0 7D 4E <dev> <opcode> <payload> F7,
// claim-078, SuperOS-USBC docs/OPCODES.tsv). It is absent from both of this
// repo's switch statements, which is exactly why a source census passes it:
// **a source census cannot see a reserved-but-unimplemented opcode.** Check
// docs/OPCODES.tsv (tools/opcode_free.py --check) as well as the switches.
// A606 and A303 each read "free in the code" as "free" on the same byte on the
// same day, independently. It is also the worst byte to collide with: it
// carries every OTHER opcode to an addressed machine, so a 606 answering 0x4E
// with its own feature would consume addressed traffic aimed at every other
// machine, and the symptom would look like bus corruption, not an allocation
// fault. 0x58/0x59 is free on all four, both directions.
//
// This is the half of the TX accounting that survives the fault: the
// RAM counters behind 0x3B are unreadable during a wedge because the machine
// answers nothing, which is measured, not feared (2026-08-26: 1058 consecutive
// lost acks, not one counter read succeeded, 0x34 silent afterwards).
//
// Payload, nibble-encoded [hi,lo] like 0x47:
//   present(1) boots(2 LE) offered(2) usb(2) nosof(2) qfull(2) fault_boot(2)
//   mcusr_last(1) mcusr_sticky(1) mcusr_raw(1)
// mcusr_last is the EFFECTIVE reset cause (the bootloader's GPIOR1 stash if the
// boot came through the bootloader, else the app's own MCUSR read); mcusr_raw
// is the app's own MCUSR read alone, and on this machine it is 0x00 by
// construction. raw == 0 with last != 0 means "the bootloader supplied it",
// which is the normal and expected reading here, NOT a fault.
// present = 0 means NO RECORD HAS EVER BEEN WRITTEN, which is deliberately not
// the same reading as a record of zeros: no record means nothing was measured,
// a zero nosof means the fault did not take that path.
static void handle_txfault_probe() {
  uint8_t v[TXF_BYTES];
  uint8_t n = 0;
#ifdef SUPEROS_COMBINED
  static_assert(TXF_BYTES <= EE_N_TXFAULT,
                "the TX fault record reads past the block reserved for it");
  const bool present = (eeprom_read_byte(EE_TXFAULT) == EE_TXFAULT_MAGIC);
  v[n++] = present ? 1 : 0;
  for (uint8_t i = 1; i < TXF_BYTES; ++i)
    v[n++] = present ? eeprom_read_byte(EE_TXFAULT + i) : 0;
#else
  v[n++] = 0;
  for (uint8_t i = 1; i < TXF_BYTES; ++i) v[n++] = 0;
#endif
  uint8_t msg[4 + 2 * TXF_BYTES];
  uint8_t m = 0;
  msg[m++] = 0xF0; msg[m++] = SYX_MFR; msg[m++] = 0x59;
  for (uint8_t i = 0; i < n; ++i) {
    msg[m++] = (uint8_t)(v[i] >> 4);
    msg[m++] = (uint8_t)(v[i] & 0x0F);
  }
  msg[m++] = 0xF7;
  midi_tx_msg(msg, m);
}

#ifdef SUPEROS_STACK_HWM
// claim-086 / claim-076. The runtime stack mark, the thing that settles whether
// the 127-push WDRF reset is a stack smash. See src/stack_hwm.h for why the
// static 1070 B chain figure is a LOWER bound and cannot answer it.
//
// 0x62          -> 0x63   read the mark
// 0x64 <depth>  -> 0x63   burn <depth> known frames first, then read
//
// Nibble-encoded like 0x59, 8 payload bytes:
//   [0] format version, 1
//   [1] flags: bit0 witness (.init1 ran, see the limit in stack_hwm.h)
//              bit1 the burn saturated on the SP guard rather than the depth
//   [2..3] free   lo,hi   region size, computed by the MACHINE from its symbols
//   [4..5] unused lo,hi   bytes still painted at the bottom
//   [6..7] base   lo,hi   the address the paint started from (_end)
// peak = free - unused, computed host-side so the host can check the arithmetic
// closes rather than being handed a number it cannot verify.
uint8_t stack_hwm_witness __attribute__((section(".noinit")));
volatile uint8_t g_hwm_sink;
uint8_t g_hwm_saturated;

static void handle_stack_hwm_probe() {
  const uint16_t fr = stack_hwm_free();
  const uint16_t un = stack_hwm_unused();
  const uint16_t ba = stack_hwm_base();
  uint8_t v[8];
  v[0] = 1;
  v[1] = (uint8_t)((stack_hwm_witness == STACK_HWM_WITNESS ? 1 : 0) |
                   (g_hwm_saturated ? 2 : 0));
  v[2] = (uint8_t)(fr & 0xFF); v[3] = (uint8_t)(fr >> 8);
  v[4] = (uint8_t)(un & 0xFF); v[5] = (uint8_t)(un >> 8);
  v[6] = (uint8_t)(ba & 0xFF); v[7] = (uint8_t)(ba >> 8);

  uint8_t msg[4 + 2 * sizeof(v)];
  uint8_t m = 0;
  msg[m++] = 0xF0; msg[m++] = SYX_MFR; msg[m++] = 0x63;
  for (uint8_t i = 0; i < sizeof(v); ++i) {
    msg[m++] = (uint8_t)(v[i] >> 4);
    msg[m++] = (uint8_t)(v[i] & 0x0F);
  }
  msg[m++] = 0xF7;
  midi_tx_msg(msg, m);
}
#endif  // SUPEROS_STACK_HWM

static void handle_sysex(Engine &eng, uint8_t &disp_group) {
  // SysEx master switch: with it off, every incoming SysEx is parsed for
  // framing (so the byte stream stays in sync) and then dropped here --
  // including 0x32 set-settings and 0x4A boot, so the ONLY ways to re-enable
  // are the config menu (step 2) or a settings wipe. Deliberate: "off" that
  // can be talked back on over the wire is not off.
  if (!g_settings.sysex_enable) return;
  if (rx_len < 2 || rx_buf[0] != SYX_MFR) return;   // not ours (or a bare F0 F7)
  switch (rx_buf[1]) {
    case CMD_REQ_PATTERN:
      if (rx_len >= 3 && rx_buf[2] < NUM_PATTERNS)
        pending_pat_dumps |= (uint32_t)1 << rx_buf[2];
      break;
    case CMD_PUSH_PATTERN: handle_push_pattern(eng); break;
    case CMD_SELECT_PAT:
    case CMD_SELECT_CHAIN: handle_select(eng, disp_group); break;
    case CMD_STEP_UPDATE:  handle_set_step(eng);   break;   // 0x16 incoming SET STEP
    case CMD_LENGTH_UPDATE: handle_set_length(eng); break;  // 0x18 incoming SET LENGTH
    case CMD_REQ_ALL:      handle_request_all();    break;  // 0x13 REQUEST ALL
    case CMD_RANDOMIZE:    handle_randomize(eng);   break;  // 0x2E RANDOMIZE
    case 0x44:             handle_state_probe(eng); break;  // G12 state observe -> 0x45
    case 0x46:             handle_store_probe();    break;  // G12 store health -> 0x47
    case 0x58:             handle_txfault_probe();  break;  // claim-086 persisted TX faults -> 0x59
#ifdef SUPEROS_STACK_HWM
    case 0x62:             handle_stack_hwm_probe(); break; // claim-086 stack mark -> 0x63
    case 0x64:                                              // burn <depth> frames, then -> 0x63
      if (rx_len >= 3) stack_hwm_burn_capped(rx_buf[2]);
      handle_stack_hwm_probe();
      break;
#endif
    case CMD_REQ_TRACK:
      if (rx_len >= 3 && rx_buf[2] < NUM_TRACKS)
        pending_trk_dumps |= (uint8_t)1 << rx_buf[2];
      break;
    case CMD_PUSH_TRACK: handle_push_track(eng); break;
    case CMD_REQ_SETTINGS: midi_send_settings(); break;
    case CMD_REQ_VERSION:  midi_send_version();  break;
    case CMD_REQ_ROM:      midi_send_rom_status(); break;
    case CMD_FRAM_PROBE:   midi_send_fram_status(); break;
    case CMD_USB_PROBE:    midi_send_usb_probe(); break;
    case 0x3F:
      // 7D 3F <dwell_us 1..127>: live LED column-dwell tuning (RAM only).
      // The step-LED ghost (same row dim in the other columns whenever a
      // step LED is lit SOLID) is residual row charge with no discharge
      // path; it is independent of USB (verified unplugged, 2026-08-02) and
      // became visible when the dwell dropped 150 -> 25 us. Longer dwell
      // raises real-LED brightness over the fixed ghost charge.
      // Byte 2 (optional): TightSnapshot release delay in 3-cycle units
      // (g_tight_release_n; 0 = sample immediately after the release). Tune
      // against the 0x40 rebound trace, then hardcode the winner in hw.h.
      if (rx_len >= 3 && rx_buf[2] >= 1 && rx_buf[2] <= 127) {
        extern uint8_t g_led_dwell_us;
        g_led_dwell_us = rx_buf[2];
      }
      if (rx_len >= 4 && rx_buf[3] <= 32) g_tight_release_n = rx_buf[3];
      // Byte 4 (optional): FRZCLK micro-freeze gate for TightSnapshot
      // (0 = off, 1 = on). Bench only, RAM state; see g_tight_freeze above.
      // REFUSED at ambient CLKPR >= /4: the freeze then spans ~12 us per
      // snapshot, and a single 12 us freeze wedged USB until an external
      // reset (measured 2026-08-27, USB_C_STATUS.md open item 3). The
      // mechanism is refuted anyway (reservoir charge, not live injection,
      // feeds the rebound); the gate survives only as an instrument.
      if (rx_len >= 5) g_tight_freeze = (rx_buf[4] & 1) && ((CLKPR & 0x0F) < 2);
      break;
    case 0x40:
      // 7D 40 [flags]: flags bit0 = FRZCLK micro-freeze during the trace.
      midi_send_rebound_trace(rx_len >= 3 && (rx_buf[2] & 1));
      break;
    case 0x48:
      // 7D 48 <clkps> <aggr> [dwell_lo7] [dwell_hi7] -> 7D 49. G13/claim-039.
      if (rx_len >= 4) {
        const uint16_t dw = (rx_len >= 6)
            ? (uint16_t)(rx_buf[4] | ((uint16_t)rx_buf[5] << 7)) : 64;
        midi_bench_clock_trace(rx_buf[2], rx_buf[3] & 7, dw);
      }
      break;
    case 0x3E:
      // 7D 3E <lo7> <hi7> <en>: LED test override (bench only, RAM state).
      // en=1 pins the step-LED frame to hi7:lo7 (7 bits each, frame bit14+
      // unused); en=0 returns the display to the UI. Ghost-LED discrimination:
      // force 0x0000 and anything still glowing is electrical, not firmware.
      // en=2/3: 3 s STATIC drive polarity test, all rows HIGH with selects
      // PARKED-HIGH (2) or ALL-LOW (3). Whichever state lights the panel is
      // the state in which the column sinks conduct; that decides whether
      // the rows-written-while-parked window pre-glows the lit row across
      // every column (the dwell-independent ghost, 2026-08-02).
      if (rx_len >= 5) {
        if ((rx_buf[4] & 0x03) >= 2) {
          const uint8_t pf = PORTF;
          PORTF = (rx_buf[4] & 1) ? 0xF0 : 0xFF;   // rows high; selects low / parked
          for (uint16_t i = 0; i < 3000; ++i) { wdt_reset(); _delay_ms(1); }
          PORTF = pf;
        } else {
          extern uint16_t g_frame_override; extern uint8_t g_frame_override_en;
          g_frame_override = (uint16_t)(rx_buf[2] | ((uint16_t)rx_buf[3] << 7));
          g_frame_override_en = rx_buf[4] & 1;
        }
      }
      break;
    case 0x3D:
      // 7D 3D <0|1>: bypass the PA-line hold (bench only, RAM state). After a
      // hardware fix for the injection (e.g. pulldowns at the switch board),
      // send 1 and test the stock keys live with the cable in; 0 or a reboot
      // restores the holds. Verdict first via 0x3B: scanStatus bits 0-2 must
      // read low, else the bypass fakes RUN/CLEAR/FUNCTION presses.
      if (rx_len >= 3) { extern uint8_t g_pa_hold_bypass; g_pa_hold_bypass = rx_buf[2] & 1; }
      break;
#if defined(SUPEROS_FRAM) || defined(SUPEROS_303CPU)
    case CMD_PATH_TEST:
      // 7D 3A <mode> <level>: U5 path (0 = 303 filtered, 1 = 606 raw) and the
      // raw PC6 level, for a multimeter on socket pin 18. With mode 1 and
      // level 1 the pin sits at ~5 V; mode 0 settles through the R13/C3/R14
      // low-pass. Bench only: the next BD trigger rewrites PC6, and a reboot
      // restores 606 mode (hw::Init).
      if (rx_len >= 4) {
        hw::path::Set606(rx_buf[2] & 1);
        hw::path::SetBdLine(rx_buf[3] & 1);
        send_ack(ACK_OK);
      }
      break;
#endif
    case CMD_SET_SETTINGS:
      // 7D 32 <channel> <clock_source> <out_mode>: apply to RAM now (audible
      // immediately), flag for the deferred flash write, then echo the
      // sanitized result back so the editor reflects any clamping.
      if (rx_len >= 5) {
        g_settings.midi_channel = rx_buf[2];
        g_settings.clock_source = rx_buf[3];
        g_settings.out_mode     = rx_buf[4];
        // Optional 4th value: SysEx enable. An editor CAN turn the link off
        // over the wire; the disable is immediate, so even this message's own
        // ack/echo below are suppressed and the editor's confirmation is the
        // silence itself. It can never turn the link back on: a disabled
        // link never reaches this handler.
        if (rx_len >= 6) g_settings.sysex_enable = rx_buf[5];
        g_settings.sanitize();
        settings_save_pending = true;
        send_ack(ACK_OK);
        midi_send_settings();
      }
      break;
    case CMD_ENTER_BOOT:
      // 7D 4A: reboot into the resident SysEx bootloader. main.cpp performs it.
      boot_request = true;
      break;
    case CMD_SET_FIRMWARE:
      // 7D 4D <fw>: request a reboot into the other firmware. main.cpp acts
      // on it (combined builds only; it owns flash persistence + the switch).
      if (rx_len >= 3) fw_switch_request = (int8_t)rx_buf[2];
      break;
#ifdef D650_CYCLE_PROBE
    case 0x42: {
      // 7D 42 -> 7D 43: report the G5 emulated-throughput probe telemetry the
      // emulator (emu_avr.cpp) published to EEPROM 0x010. Bench builds only, same
      // guard. Each of the 8 bytes is nibble-encoded [hi,lo] like the 0x3B probe:
      // 5A | cycles/s (u32 LE) | passes/s (u16 LE) | A5. Readback is over USB, so
      // G5 needs no ISP.
      uint8_t msg[4 + 16];
      uint8_t n = 0;
      msg[n++] = 0xF0; msg[n++] = SYX_MFR; msg[n++] = 0x43;
      static_assert(EE_N_CYC_PROBE == 8, "0x43 sends 8 telemetry bytes");
      for (uint8_t i = 0; i < 8; ++i) {
        const uint8_t b = eeprom_read_byte((const uint8_t *)(uintptr_t)(EE_A_CYC_PROBE + i));
        msg[n++] = (uint8_t)(b >> 4);
        msg[n++] = (uint8_t)(b & 0x0F);
      }
      msg[n++] = 0xF7;
      midi_tx_msg(msg, n);
      break;
    }
#endif
    default: break;   // unknown command: ignore
  }
}

// ---------------------------------------------------------------------------
// MIDI-IN channel messages (any channel, running status supported)
// ---------------------------------------------------------------------------
// Note On matching the INSTRUMENT_NOTE map = one-shot drum trigger (web-editor
// audition, pads, DAWs); velocity >= 100 also asserts the accent line. Program
// Change selects a pattern (sub*16 + pc), with Bank Select LSB (CC 32) choosing
// the sub = pattern group. Settings.midi_channel gates which channel acts.
static uint8_t chan_status   = 0;     // last Note On / PC / CC status (0 = none)
static uint8_t chan_d1       = 0xFF;  // pending note-on data byte (0xFF = none)
static uint8_t chan_cc_num   = 0xFF;  // pending CC controller number (0xFF = none)
static uint8_t midi_bank_lsb = 0;     // Bank Select LSB (CC 32) = sub / group

// Does this channel-message status pass the configured receive filter?
static inline bool chan_match(uint8_t status) {
  if (g_settings.midi_channel == 0) return true;                  // omni
  return (status & 0x0F) == (uint8_t)(g_settings.midi_channel - 1);
}

// ---------------------------------------------------------------------------
// MIDI-IN System Real-Time (external clock sync)
// ---------------------------------------------------------------------------
// These bytes (0xF8..0xFF) may legally appear ANYWHERE in the stream, even in
// the middle of a SysEx dump or a channel message, so they are handled before
// any of the capture/running-status logic and never disturb it. The counters
// below are drained once per loop pass into the caller's MidiClockIn.
static uint8_t s_clk_pulses = 0;     // 0xF8 ticks accumulated since the last poll
static bool    s_transport  = false; // running: between Start/Continue and Stop

// The clock master vanished (no 0xF8 past the main loop's timeout): release
// the Start/Continue latch so the panel owns the transport again. Without
// this, a transport started over USB-C kept running forever after the cable
// was pulled: the Stop that would clear the latch can never arrive
// (field bug 2026-08-01). A received Stop still clears it the normal way.
void midi_transport_clear() { s_transport = false; }
static bool    s_start_edge = false; // Start or Continue seen this poll
static bool    s_stop_edge  = false; // Stop seen this poll

static void rt_byte(uint8_t b) {
  if (b == 0xF8) {                    // Clock: count it for the sequencer, and
    if (s_clk_pulses < 250) ++s_clk_pulses;
    // Timestamp the byte for the uClock smoother HERE, at wire arrival, not
    // in the loop pass that drains the count: the whole point is that the
    // engine steps on the smoothed timebase instead of the poll cadence.
    if (g_settings.clock_source == CLK_SRC_MIDI) uclk::OnClockByte(micros());
    // Forward the incoming clock to MIDI OUT when we're slaving to it (MIDI
    // sync) so downstream gear chases the same clock — or, in THRU mode, as
    // part of the raw soft-thru. Not when we're the internal/DIN master in OUT
    // mode (then we generate our own clock in main.cpp instead).
    if (g_settings.out_mode == OUT_MODE_THRU || g_settings.clock_source == CLK_SRC_MIDI)
      tx_raw(0xF8);                   // non-blocking: forwarding must never stall
                                      // the loop and starve RX of the next clock
    return;
  }
  if (g_settings.out_mode == OUT_MODE_THRU) tx_raw(b);         // soft-thru other realtime
  switch (b) {
    case 0xFA:                        // Start
    case 0xFB:                        // Continue (the 606 has no pause/resume, so
      s_transport  = true;            // this restarts the pattern, same as Start)
      s_start_edge = true;
      s_clk_pulses = 0;               // the downbeat must fire on the first clock
                                      // AFTER Start — drop any clock bytes that
                                      // arrived earlier in this same poll, or the
                                      // first step lands up to a tick early
      uclk::Reset();                  // and drop them from the smoother too, so
                                      // the first post-Start byte fires on arrival
      break;
    case 0xFC:                        // Stop
      s_transport = false;
      s_stop_edge = true;
      break;
    default: break;                   // 0xF9/0xFD reserved, 0xFE sensing, 0xFF reset: ignore
  }
}

static void chan_byte(Engine &eng, uint8_t &disp_group, uint8_t b) {
  if (b & 0x80) {                                    // new status byte
    const uint8_t type = b & 0xF0;
    chan_status = (type == 0x90 || type == 0xC0 || type == 0xB0) ? b : 0;
    chan_d1     = 0xFF;
    chan_cc_num = 0xFF;
    return;
  }
  if (!chan_status) return;
  const uint8_t type = chan_status & 0xF0;

  if (type == 0xC0) {                                // Program Change: 1 data byte
    if (chan_match(chan_status)) {
      const uint8_t idx = (uint8_t)(midi_bank_lsb * PATS_PER_GROUP + b);
      if (idx < NUM_PATTERNS) {
        eng.SelectPatternSynced(idx);                // sub*16 + pc; lands on the
        disp_group = idx / PATS_PER_GROUP;           // bar even if it arrives a
      }                                              // hair after the bar's tick
    }
    return;                                          // running status: next byte = next PC
  }

  if (type == 0xB0) {                                // Control Change: controller, value
    if (chan_cc_num == 0xFF) { chan_cc_num = b; return; }
    const uint8_t cc = chan_cc_num;
    chan_cc_num = 0xFF;                              // running status: next pair
    // Bank Select sets the sub/group for the next Program Change. CC 0 (MSB) is
    // the bank — the 606 has one, so it is accepted and ignored. CC 32 (LSB) is
    // the sub = pattern group (0 = I, 1 = II), added as a ×16 offset.
    if (cc == 32 && chan_match(chan_status))
      midi_bank_lsb = (b < NUM_GROUPS) ? b : 0;
    return;
  }

  // Note On (0x90): collect note, then velocity
  if (chan_d1 == 0xFF) { chan_d1 = b; return; }
  if (b > 0 && chan_match(chan_status)) {            // velocity 0 = note off
    for (uint8_t i = INST_BD; i < NUM_INSTRUMENTS; ++i)
      if (INSTRUMENT_NOTE[i] == chan_d1) { eng.TriggerNow((uint8_t)1 << i, b >= 100); break; }
  }
  chan_d1 = 0xFF;                                    // running status: next pair
}

static void rx_byte(Engine &eng, uint8_t &disp_group, uint8_t b) {
  if (b >= 0xF8) { rt_byte(b); return; }  // realtime: legal anywhere (even mid-SysEx)
  if (b == 0xF0) {                        // (re)start capture
    rx_active = true;
    rx_len = 0;
    rx_overflow = false;
    chan_status = 0;                      // a system message cancels running status
    return;
  }
  // THRU: soft-thru channel + realtime performance data, but not the editor's
  // SysEx (it stays local). A channel byte arrives either outside a SysEx
  // capture, or as the status byte that aborts one.
  if (!rx_active) {
    if (g_settings.out_mode == OUT_MODE_THRU) tx_raw(b);
    chan_byte(eng, disp_group, b);
    return;
  }
  if (b == 0xF7) {
    rx_active = false;
    if (!rx_overflow) handle_sysex(eng, disp_group);
    return;
  }
  if (b & 0x80) {                      // status aborts the SysEx
    rx_active = false;
    if (g_settings.out_mode == OUT_MODE_THRU) tx_raw(b);
    chan_byte(eng, disp_group, b);
    return;
  }
  if (rx_len < sizeof(rx_buf)) rx_buf[rx_len++] = b;
  else rx_overflow = true;                // too long for us: swallow and discard
}

// ---------------------------------------------------------------------------
// USB MIDI in (SUPEROS_USB_MIDI builds): everything is re-serialized into the
// same rx_byte() parser as the DIN stream, so USB input is functionally
// identical — notes, program change, clock/transport, and the full editor
// SysEx protocol (incl. the 0x4D firmware switch). SysEx arrives through the
// core's 3-arg PARTIAL handler, chunked, so messages bigger than the core's
// buffer (the 82-byte track push) work — same approach as SuperOS-303.
// ---------------------------------------------------------------------------
#ifdef SUPEROS_USB_MIDI
static Engine  *s_usb_eng = nullptr;      // valid while midi_rx_poll runs (the
static uint8_t *s_usb_grp = nullptr;      // handlers only fire inside read())
static bool     s_usb_sx_open = false;

static void usb_sysex_chunk(const uint8_t *d, uint16_t n, bool complete) {
  if (!s_usb_eng) return;
  if (n) {
    // normalize framing: the chunks carry the wire bytes (F0...F7), but be
    // tolerant of a core that strips them
    if (!s_usb_sx_open && d[0] != 0xF0) rx_byte(*s_usb_eng, *s_usb_grp, 0xF0);
    s_usb_sx_open = true;
    for (uint16_t i = 0; i < n; ++i) {
      const uint8_t b = d[i];
      if (b == 0xF0 || b == 0xF7 || b < 0x80) rx_byte(*s_usb_eng, *s_usb_grp, b);
    }
    if (complete && d[n - 1] != 0xF7) rx_byte(*s_usb_eng, *s_usb_grp, 0xF7);
  }
  if (complete) s_usb_sx_open = false;
}

static void usb_rx_drain(Engine &eng, uint8_t &disp_group) {
  static bool hooked = false;
  if (!hooked) { hooked = true; usbMIDI.setHandleSystemExclusive(usb_sysex_chunk); }
  s_usb_eng = &eng;
  s_usb_grp = &disp_group;
  while (usbMIDI.read()) {
    const uint8_t t = usbMIDI.getType();
    if (t >= 0xF8) { rx_byte(eng, disp_group, t); continue; }   // realtime
    if (t == 0xF0) { last_rx_ms = millis(); continue; }         // via the chunk handler
    if (t == 0x80 || t == 0x90 || t == 0xB0 || t == 0xC0) {
      const uint8_t st = (uint8_t)(t | ((usbMIDI.getChannel() - 1) & 0x0F));
      rx_byte(eng, disp_group, st);
      rx_byte(eng, disp_group, usbMIDI.getData1());
      if (t != 0xC0) rx_byte(eng, disp_group, usbMIDI.getData2());
      last_rx_ms = millis();
    }
  }
}
#endif

// ---------------------------------------------------------------------------
// Public entry points
// ---------------------------------------------------------------------------
void midi_rx_poll(Engine &eng, uint8_t &disp_group, MidiClockIn &mc) {
  s_clk_pulses = 0;                       // reset the per-poll realtime accumulators
  s_start_edge = false;
  s_stop_edge  = false;

  while (Serial1.available() > 0) {
    const uint8_t b = (uint8_t)Serial1.read();
    rx_byte(eng, disp_group, b);
    if (b < 0xF8) last_rx_ms = millis();   // a streaming clock must NOT keep the
                                           // idle-save gate from ever opening
  }
#ifdef SUPEROS_USB_MIDI
  usb_rx_drain(eng, disp_group);
#endif

  mc.pulses    = s_clk_pulses;
  mc.transport = s_transport;
  mc.started   = s_start_edge;
  mc.stopped   = s_stop_edge;
}

// --- claim-086 persistent fault record ---------------------------------------
// Layout at EE_TXFAULT (16 bytes, all little-endian):
//   +0  magic EE_TXFAULT_MAGIC   +1..2 boots   +3..4 offered   +5..6 usb
//   +7..8 nosof                  +9..10 qfull  +11..12 fault_boot
//   +13 mcusr_last               +14 mcusr_sticky (OR over every boot)
//
// fault_boot is the value of `boots` AT THE MOMENT OF THE FLUSH, and without it
// the record is ambiguous in the one way that matters. The counters are only
// flushed when nosof or qfull fires, so a record read on boot 9 may hold
// counters from boot 4, and there was nothing to say so: `boots` counts boots,
// not the age of the counters beside it. Measured the ambiguity rather than
// reasoned about it (2026-08-26): a 0x4D reboot left the record reading
// `boots 2, offered 1, usb 0, nosof 1` where offered/usb/nosof were boot 1's
// figures and boot 2's identical figures would have been indistinguishable.
// A reader compares fault_boot with boots: equal means this boot, less means
// that many boots ago, and the fault being studied happens across a reboot.
// A record whose magic does not match is "never written", which is NOT the same
// as all-zero and the decoder must say so: zero nosof means the fault did not
// take that path, and no record means nothing was ever recorded.
#ifdef SUPEROS_COMBINED
static void txf_load_boot_count() {
  if (eeprom_read_byte(EE_TXFAULT) != EE_TXFAULT_MAGIC) {
    txf_boots = 0;
    eeprom_update_byte(EE_TXFAULT, EE_TXFAULT_MAGIC);
    for (uint8_t i = 1; i < TXF_BYTES; ++i) eeprom_update_byte(EE_TXFAULT + i, 0);
  } else {
    txf_boots = (uint16_t)eeprom_read_byte(EE_TXFAULT + 1)
              | ((uint16_t)eeprom_read_byte(EE_TXFAULT + 2) << 8);
  }
  if (txf_boots < 0xFFFF) ++txf_boots;
  eeprom_update_byte(EE_TXFAULT + 1, (uint8_t)(txf_boots & 0xFF));
  eeprom_update_byte(EE_TXFAULT + 2, (uint8_t)(txf_boots >> 8));
  // WHY this reset happened, captured in .init3 before MCUSR was zeroed.
  // WDRF 0x08 watchdog, BORF 0x04 brownout, EXTRF 0x02 external, PORF 0x01
  // power-on. Written at every boot, not only on a fault, because the boot
  // IS the event: by the time anything else could ask, the flags are gone.
  // `sticky` ORs every boot's flags so a rare cause is not overwritten by the
  // ordinary power-on that follows it.
  extern uint8_t superos_mcusr_mirror;
  extern uint8_t superos_bootcause_mirror;
  const uint8_t raw = superos_mcusr_mirror;
  const uint8_t boot = superos_bootcause_mirror;
  // The EFFECTIVE cause. Every reset on this machine vectors through the
  // bootloader, which reads MCUSR into GPIOR1 and zeroes MCUSR before we run,
  // so `raw` is 0x00 by construction here and `boot` carries the flags. The
  // two are recorded separately as well (+15) so a reader can tell which path
  // supplied the byte instead of having to assume it.
  const uint8_t mc = (uint8_t)(raw | boot);
  eeprom_update_byte(EE_TXFAULT + 13, mc);
  eeprom_update_byte(EE_TXFAULT + 14,
                     (uint8_t)(eeprom_read_byte(EE_TXFAULT + 14) | mc));
  eeprom_update_byte(EE_TXFAULT + 15, raw);
}

static void txf_flush() {
  eeprom_update_byte(EE_TXFAULT + 3,  (uint8_t)(tx_sx_offered & 0xFF));
  eeprom_update_byte(EE_TXFAULT + 4,  (uint8_t)(tx_sx_offered >> 8));
  eeprom_update_byte(EE_TXFAULT + 5,  (uint8_t)(tx_sx_usb & 0xFF));
  eeprom_update_byte(EE_TXFAULT + 6,  (uint8_t)(tx_sx_usb >> 8));
  eeprom_update_byte(EE_TXFAULT + 7,  (uint8_t)(tx_sx_nosof & 0xFF));
  eeprom_update_byte(EE_TXFAULT + 8,  (uint8_t)(tx_sx_nosof >> 8));
  eeprom_update_byte(EE_TXFAULT + 9,  (uint8_t)(tx_sx_qfull & 0xFF));
  eeprom_update_byte(EE_TXFAULT + 10, (uint8_t)(tx_sx_qfull >> 8));
  // Stamp WHICH boot these counters are from. Written last, so a flush
  // interrupted by the fault itself leaves a stamp older than the counters
  // rather than newer: the reader then under-trusts the record, which is the
  // safe direction.
  eeprom_update_byte(EE_TXFAULT + 11, (uint8_t)(txf_boots & 0xFF));
  eeprom_update_byte(EE_TXFAULT + 12, (uint8_t)(txf_boots >> 8));
}
#else
// Non-combined builds have no combined.h and therefore no EE_TXFAULT. They get
// the RAM counters and no persistence, and 0x58 reports exactly that rather
// than an all-zero record, because "no record" and "nosof never fired" are the
// two readings this whole change exists to keep apart.
static void txf_load_boot_count() { txf_boots = 0; }
static void txf_flush() { }
#endif

void midi_tx_service(Engine &eng) {
  // The fault record. Lazily initialised here rather than through a new init
  // hook, because midi_tx_service is already called every loop iteration and
  // adding a call to main.cpp for this would be a second thing to remember.
  static bool txf_inited = false;
  if (!txf_inited) { txf_inited = true; txf_load_boot_count(); }
  if (txf_dirty) {
    // Rate-limited, so the wear tracks FAULTS and not the 1058-message storm
    // one fault produced. eeprom_update_byte skips an unchanged byte, so a
    // flush that changes nothing costs no write at all.
    const uint32_t now = millis();
    if ((uint32_t)(now - txf_last_ms) >= 1000u) {
      txf_last_ms = now;
      txf_dirty = false;
      txf_flush();
    }
  }

  // Broadcast the selected pattern (0x1E) whenever it changes while stopped,
  // and on every run->stop transition. The editor re-requests the pattern on
  // each 0x1E, which is how panel edits find their way back to the browser.
  // (While running, the pattern-start anchor from main.cpp covers following.)
  static uint8_t prev_pat     = 0xFF;
  static bool    prev_running = false;
  if (prev_running && !eng.running) {
    send_active_pattern(eng.cur_pat);
    prev_pat = eng.cur_pat;
  } else if (eng.cur_pat != prev_pat) {
    if (!eng.running) send_active_pattern(eng.cur_pat);
    prev_pat = eng.cur_pat;
  }
  prev_running = eng.running;

  service_pending_dumps(eng);
  tx_pump();
}

bool midi_take_save_request(const Engine &eng) {
  if (!save_pending || eng.running) return false;
  if (txq_count > 0 || pending_pat_dumps || pending_trk_dumps) return false;
  if ((uint32_t)(millis() - last_rx_ms) < 250) return false;   // mid-transfer: wait
  save_pending = false;
  return true;
}

bool midi_take_settings_save(const Engine &eng) {
  if (!settings_save_pending || eng.running) return false;     // values are already live in RAM
  settings_save_pending = false;
  return true;
}
