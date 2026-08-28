// SuperOS-606 — device glue between the sequencer and the flash block store
// (flash_eeprom.h). Provides the page program/read hooks, the single
// FlashEeprom instance, the logical block-id map, and pattern/track/settings
// load+save helpers.
//
// Writes go through the boot-section SPM service (flash_store.h). The service
// is installed once per board via service-install.syx (env:flash-service); if
// it is absent, everything still runs — patterns just don't survive power-off.
//
// SUPEROS_FRAM builds (SuperOS-303 CPU board v1.2FINAL in the 606's D650C
// socket) swap the backend for the CY15B104Q SPI FRAM (fram_eeprom.h): same
// block-id map and API, no SPM service, saves never halt the CPU.
#pragma once
#include <Arduino.h>
#include "flash_store.h"
#include "flash_eeprom.h"
#ifdef SUPEROS_FRAM
#include "fram_eeprom.h"
#endif
#include "pattern.h"
#include "engine.h"
#include "settings.h"

// Logical block ids (must stay < FE_MAX_BLOCKS = 48).
static constexpr uint8_t FB_PATTERN_BASE = 0;                          //  0..31
static constexpr uint8_t FB_TRACK_BASE   = NUM_PATTERNS;               // 32..39
static constexpr uint8_t FB_SETTINGS     = FB_TRACK_BASE + NUM_TRACKS; // 40

// FB_SETTINGS payload: magic, midi_channel, clock_source, out_mode (see
// settings.h). The magic gates a blank/older block so a fresh device falls back
// to the struct defaults instead of garbage.
// 5 as of 2026-08-27 (+sysex_enable). Older 4-byte records fail the length
// check in load_settings and fall back to defaults, the same clean
// invalidation the pattern format uses; settings just need one re-save.
static constexpr uint8_t FB_SETTINGS_LEN  = 5;
static constexpr uint8_t SETTINGS_MAGIC   = 0x96;

// Page hooks: program via the boot SPM service, read via far program-memory reads.
inline uint8_t fe_dev_program(uint16_t abs_page, const uint8_t *buf) {
  return flash_write_page(abs_page, buf);
}
inline void fe_dev_read(uint16_t abs_page, uint8_t *buf) {
  uint32_t a = (uint32_t)abs_page << 8;
  for (uint16_t i = 0; i < FE_PAGE; ++i) buf[i] = pgm_read_byte_far(a + i);
}

// Store backend: the wear-leveled internal-flash arena by default, or the
// CY15B104Q SPI FRAM on the 303 CPU board (-DSUPEROS_FRAM). Same block-id map
// and API either way; the FRAM ignores the page hooks.
#ifdef SUPEROS_FRAM
typedef FramEeprom PersistStore;
#else
typedef FlashEeprom PersistStore;
#endif
PersistStore g_flash;
static bool g_flash_ok = false;

// Why the store is (not) usable, for the 0x46 store probe. A dead store is
// invisible from outside: the RAM pattern cache answers every read-back, so
// pushes look like they persisted until a reboot throws the cache away
// (claim-029). These are the three states a host cannot otherwise tell apart.
static constexpr uint8_t STORE_OK          = 0;
static constexpr uint8_t STORE_NO_SERVICE  = 1;   // SPM service not installed
static constexpr uint8_t STORE_MOUNT_FAIL  = 2;   // service present, arena unmountable
static constexpr uint8_t STORE_UNMOUNTED   = 3;   // flash_persist_begin never ran
static uint8_t g_store_state     = STORE_UNMOUNTED;
static uint8_t g_last_write_fail = 0;   // pattern writes rejected since boot

// Mount the arena (formats if blank). False if the SPM service is missing —
// the app then runs RAM-only. The FRAM backend has no service to check and
// never fails to mount.
inline bool flash_persist_begin() {
#ifndef SUPEROS_FRAM
  if (!flash_service_present()) { g_store_state = STORE_NO_SERVICE; return false; }
#endif
  g_flash_ok   = g_flash.begin(fe_dev_program, fe_dev_read);
  g_store_state = g_flash_ok ? STORE_OK : STORE_MOUNT_FAIL;
  return g_flash_ok;
}

// Flash-resident pattern IO hooks (registered with the Engine). Patterns live in
// the flash block store; only the active one is cached in RAM. Read returns false
// on a blank/older block so the cache falls back to an empty pattern.
inline bool flash_pat_read(uint8_t idx, Pattern &out) {
  if (!g_flash_ok) return false;
  uint8_t buf[FE_MAX_PAYLOAD];
  // Cap at the full buffer, not PATTERN_BYTES: read() clamps to the cap, so a
  // longer record from an OLD format would otherwise clamp to exactly
  // PATTERN_BYTES and load truncated garbage instead of being rejected.
  if (g_flash.read(FB_PATTERN_BASE + idx, buf, sizeof(buf)) != PATTERN_BYTES) return false;
  deserialize_pattern(out, buf);
  return true;
}
inline bool flash_pat_write(uint8_t idx, const Pattern &in) {
  if (!g_flash_ok) { if (g_last_write_fail < 0xFF) ++g_last_write_fail; return false; }
  uint8_t buf[FE_MAX_PAYLOAD];
  serialize_pattern(in, buf);
  const bool ok = g_flash.write(FB_PATTERN_BASE + idx, buf, PATTERN_BYTES);
  if (!ok && g_last_write_fail < 0xFF) ++g_last_write_fail;
  return ok;
}

// Raw stored payload length for a pattern block, for the 0x46 probe: 0 means
// never written or rejected, PATTERN_BYTES means loadable. Reads the record
// only; no side effects.
inline uint8_t flash_pat_stored_len(uint8_t idx) {
  if (!g_flash_ok) return 0;
  uint8_t buf[FE_MAX_PAYLOAD];
  return g_flash.read(FB_PATTERN_BASE + idx, buf, sizeof(buf));
}

// Register the pattern hooks and load tracks. Patterns are loaded lazily by the
// engine cache on first access. Power-on selection is deliberately NOT restored:
// the device always wakes on pattern 1, group I, like the stock 606.
inline void load_all(Engine &eng) {
  eng.SetPatIO(flash_pat_read, flash_pat_write);   // hooks self-guard on g_flash_ok
  if (!g_flash_ok) return;
  uint8_t buf[FE_MAX_PAYLOAD];
  for (uint8_t i = 0; i < NUM_TRACKS; ++i)
    if (g_flash.read(FB_TRACK_BASE + i, buf, TRACK_BYTES) == TRACK_BYTES)
      deserialize_track(eng.track[i], buf);
}

// Load the global settings, falling back to the struct defaults when the block
// is blank or from an older firmware (magic mismatch). Call once at boot.
inline void load_settings(Settings &s) {
  if (!g_flash_ok) return;
  uint8_t buf[FB_SETTINGS_LEN];
  if (g_flash.read(FB_SETTINGS, buf, FB_SETTINGS_LEN) == FB_SETTINGS_LEN &&
      buf[0] == SETTINGS_MAGIC) {
    s.midi_channel = buf[1];
    s.clock_source = buf[2];
    s.out_mode     = buf[3];
    s.sysex_enable = buf[4];
    s.sanitize();
  }
}

// Persist the global settings (one tiny flash write). Call only while stopped.
inline void save_settings(const Settings &s) {
  if (!g_flash_ok) return;
  const uint8_t buf[FB_SETTINGS_LEN] = {
    SETTINGS_MAGIC, s.midi_channel, s.clock_source, s.out_mode, s.sysex_enable };
  g_flash.write(FB_SETTINGS, buf, FB_SETTINGS_LEN);
}

// Write everything whose dirty bit is set, then clear the bits. Each flash page
// write halts the CPU for a few ms, so call only while the sequencer is stopped.
inline void save_dirty(Engine &eng) {
  if (!g_flash_ok) return;
  eng.Flush();                  // persist the dirty pattern cache + any deferred write
  uint8_t buf[FE_MAX_PAYLOAD];
  for (uint8_t i = 0; i < NUM_TRACKS; ++i) {
    if (!(eng.dirty_trk & (1 << i))) continue;
    serialize_track(eng.track[i], buf);
    if (g_flash.write(FB_TRACK_BASE + i, buf, TRACK_BYTES))
      eng.dirty_trk &= ~(uint8_t)(1 << i);
  }
}
