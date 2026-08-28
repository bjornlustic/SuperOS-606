// SuperOS-606 — global device settings (MIDI channel, clock source, OUT/THRU)
//
// One small struct of user-configurable globals, edited from the web editor
// over SysEx (commands 0x30-0x32, see midi_api.h) and persisted to the
// FB_SETTINGS flash block (flash_persist.h). All three apply to RAM the moment
// they change; the flash write is deferred to the next stopped/idle moment.
//
//   midi_channel  0 = omni (act on every channel), 1..16 = that channel only.
//                 Gates MIDI-IN Note On (drum triggers), Program Change and
//                 Bank Select (pattern selection). The web-editor SysEx link is
//                 channel-less and always works.
//
//   clock_source  MIDI     = slave to an incoming MIDI clock whenever one is
//                            present (auto, with internal fallback when it
//                            stops); the received clock is forwarded to OUT.
//                 INTERNAL = ignore MIDI clock + transport entirely; always run
//                            from the 606's own TEMPO knob / rear DIN-sync jack,
//                            and clock MIDI OUT as the master.
//
//   out_mode      OUT  = MIDI OUT carries the 606's own play — a note per drum
//                        hit, transport, clock (when master) — plus the editor
//                        SysEx replies.
//                 THRU = MIDI OUT mirrors MIDI IN performance data (channel +
//                        realtime) as a soft thru; the 606's own note/clock/
//                        transport output is muted. Editor SysEx still flows so
//                        the editor keeps working; SysEx is not echoed.
#pragma once
#include <Arduino.h>

enum : uint8_t { CLK_SRC_MIDI = 0, CLK_SRC_INTERNAL = 1 };
enum : uint8_t { OUT_MODE_OUT = 0, OUT_MODE_THRU = 1 };

struct Settings {
  uint8_t midi_channel = 1;             // 0 = omni, 1..16. Default channel 1
                                        // (user decision 2026-08-27: omni off
                                        // by default; omni stays selectable in
                                        // the channel submenu via WRITE/NEXT).
  uint8_t clock_source = CLK_SRC_MIDI;  // CLK_SRC_* (the 2026-08-27 INTERNAL
                                        // diagnostic flip is reverted: the
                                        // clean GitHub-v0.5 control run had
                                        // clock_source MIDI, so the EMI-faked-
                                        // 0xF8 theory is dead and MIDI stays
                                        // the shipping default)
  uint8_t out_mode     = OUT_MODE_OUT;  // OUT_MODE_*
  uint8_t sysex_enable = 1;             // 1 = editor SysEx link live (in AND
                                        // out); 0 = every SysEx in is ignored
                                        // and none is sent. Notes, clock and
                                        // transport are unaffected. When off,
                                        // the ONLY ways back on are the config
                                        // menu (step 2) or a settings wipe:
                                        // SysEx 0x32 cannot re-enable itself.

  void sanitize() {
    if (midi_channel > 16)               midi_channel = 1;
    if (clock_source > CLK_SRC_INTERNAL) clock_source = CLK_SRC_MIDI;
    if (out_mode     > OUT_MODE_THRU)    out_mode     = OUT_MODE_OUT;
    if (sysex_enable > 1)                sysex_enable = 1;
  }
};

// Single global instance, defined in main.cpp and read from midi.cpp.
extern Settings g_settings;
