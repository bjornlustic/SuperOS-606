// combined.h -- combined SuperOS-606 + D650C-128 emulator build
// (SUPEROS_COMBINED). Scheme ported from SuperOS-303's combined build.
//
// One image, one firmware active per boot, selected by a byte in the internal
// EEPROM. SuperOS keeps its patterns in the flash-EEPROM arena (0xE000+); the
// d650c side keeps ALL of its state (the uPD444 pattern store) in the 4 KB
// internal EEPROM, which SuperOS never touches.
//
// SUPEROS_FRAM builds (303 CPU board): the d650 area below keeps its layout
// but lives on the SPI FRAM at 0x10000 through the d650_st_* shims; SuperOS
// blocks live in the FRAM cell store (fram_eeprom.h) below 0x10000. Only the
// firmware-select byte stays in internal EEPROM.
//
// Switching:
//   - SysEx `F0 7D 4D <fw> F7` from either firmware (fw: 0 = SuperOS, 1 = D650C)
//   - power-on escape: hold CLEAR + FUNCTION + PATTERN GROUP while switching
//     on -> boots SuperOS regardless of the stored selection (recovery path;
//     checked before either firmware starts, so the ROM never sees the keys)
//
// Internal EEPROM map (AT90USB1286, 4096 bytes):
//   0x000            firmware select: 0/0xFF = SuperOS, 1 = D650C
//   0x001            d650 area magic (EE_EMU_MAGIC_VAL when initialized)
//   0x008            mask-ROM magic (EE_ROM_MAGIC_VAL when a valid ROM is stored)
//   0x009..0x00A     mask-ROM sum16 (LE) over the 2048 ROM bytes
//   0x00B..0x00F     reserved (future d650 settings)
//   0x010..0x017     G5 emulated-throughput telemetry, published by
//                    src/d650/emu_avr.cpp and read by SysEx 0x42 -> 0x43
//                    (bench builds only). THIS WAS UNDOCUMENTED and the line
//                    above used to say 0x00B..0x01F was reserved, so a "future
//                    d650 setting" placed by that comment would have landed on
//                    live telemetry. Found 2026-08-26 while placing the block
//                    at 0xC20; same class as A808's 4d794ac overlaps.
//   0x018..0x01F     reserved
//   0x020..0x41F     d650 uPD444 packed pattern store (D650_EXT_BYTES = 1024)
//   0x420..0xC1F     user-loaded D650C mask ROM (2048 bytes; the firmware ships
//                    without the copyrighted ROM, the user uploads their own
//                    dump via SysEx, see src/d650/rom_store.h)
//   0xC20..0xC2F     claim-086 TX fault + reset record, persisted (EE_TXFAULT).
//                    Lives
//                    here because the RAM counters are read over SysEx 0x3B,
//                    and during the fault they measure NOTHING: the machine
//                    stops answering, so the probe dies with the patient
//                    (measured 2026-08-26, 1058 consecutive lost acks and not
//                    one counter read succeeded). EEPROM survives the wedge
//                    and the USB re-enumeration that ends it.
//                    CORRECTED 2026-08-26: this said "the power cycle that
//                    ends it" and there was no power cycle. `uhubctl -a cycle`
//                    drops VBUS only; the 606 runs off the machine's own
//                    supply and the AVR does not reset. Measured with this
//                    very record's boot counter (1 across a uhubctl cycle,
//                    2 after a 0x4D round trip as the control).
//   0xC30..0xFFF     free
#pragma once
#include <stdint.h>

// --- the map as INTEGERS, so it can be checked -------------------------------
// The addresses used to be bare pointer literals in the macros below and the
// map above was a comment, which is to say NOTHING CHECKED THEM. That is what
// CORE's fleet-wide EEPROM action found on the 303 and the 101: not a wrong
// address, a missing check. The 606's addresses are in fact correct (audited
// 2026-08-26, every eeprom_* and d650_st_* call site in src/ resolved against
// this map, no overlap), so these asserts exist to keep them that way.
//
// They are on INTEGER constants and the pointers are DERIVED from them, not
// the other way round. A cast from a pointer to an integer is not a constant
// expression, so `static_assert` on the old `(uint8_t *)` macros does not
// compile at all: A101 hit exactly that on their first attempt and CORE relayed
// it. The failure is loud, which is the good case; the bad case is deleting the
// asserts to make a wall of compile errors go green.
static constexpr uint16_t EE_END          = 4096;   // AT90USB1286, E2END + 1

static constexpr uint16_t EE_A_FW_SELECT  = 0x000;  // 1  firmware select
static constexpr uint16_t EE_A_EMU_MAGIC  = 0x001;  // 1  d650 area magic
static constexpr uint16_t EE_A_ROM_MAGIC  = 0x008;  // 1  mask-ROM magic
static constexpr uint16_t EE_A_ROM_SUM    = 0x009;  // 2  mask-ROM sum16 LE
static constexpr uint16_t EE_A_CYC_PROBE  = 0x010;  // 8  G5 telemetry (0x42)
static constexpr uint16_t EE_A_EMU_PATT   = 0x020;  // 1024 uPD444 store
static constexpr uint16_t EE_A_ROM_DATA   = 0x420;  // 2048 user mask ROM
static constexpr uint16_t EE_A_TXFAULT    = 0xC20;  // 16 claim-086 record

static constexpr uint16_t EE_N_CYC_PROBE  = 8;
static constexpr uint16_t EE_N_EMU_PATT   = 1024;   // = D650_EXT_BYTES
static constexpr uint16_t EE_N_ROM_DATA   = 2048;   // = D650_ROM_SIZE
static constexpr uint16_t EE_N_TXFAULT    = 16;     // 16 used, 0 spare

// Every block ends at or before the next one begins, in map order, and the last
// one fits in the device. Written as a chain rather than as pairwise tests so
// that inserting a block forces a line here.
static_assert(EE_A_FW_SELECT + 1 <= EE_A_EMU_MAGIC, "EEPROM: fw select overruns emu magic");
static_assert(EE_A_EMU_MAGIC + 1 <= EE_A_ROM_MAGIC, "EEPROM: emu magic overruns rom magic");
static_assert(EE_A_ROM_MAGIC + 1 <= EE_A_ROM_SUM,   "EEPROM: rom magic overruns rom sum");
static_assert(EE_A_ROM_SUM   + 2 <= EE_A_CYC_PROBE, "EEPROM: rom sum overruns the G5 telemetry");
static_assert(EE_A_CYC_PROBE + EE_N_CYC_PROBE <= EE_A_EMU_PATT,
              "EEPROM: G5 telemetry overruns the uPD444 pattern store. This is "
              "the exact overlap A808 found on their machine (4d794ac).");
static_assert(EE_A_EMU_PATT  + EE_N_EMU_PATT  <= EE_A_ROM_DATA,
              "EEPROM: uPD444 pattern store overruns the mask ROM");
static_assert(EE_A_ROM_DATA  + EE_N_ROM_DATA  <= EE_A_TXFAULT,
              "EEPROM: mask ROM overruns the claim-086 TX fault record");
static_assert(EE_A_TXFAULT   + EE_N_TXFAULT   <= EE_END,
              "EEPROM: the claim-086 TX fault record runs off the end of the device");

#define EE_FW_SELECT   ((uint8_t *)(uintptr_t)EE_A_FW_SELECT)
#define EE_EMU_MAGIC   ((uint8_t *)(uintptr_t)EE_A_EMU_MAGIC)
#define EE_ROM_MAGIC   ((uint8_t *)(uintptr_t)EE_A_ROM_MAGIC)
#define EE_ROM_SUM     ((uint8_t *)(uintptr_t)EE_A_ROM_SUM)
#define EE_EMU_PATT    ((uint8_t *)(uintptr_t)EE_A_EMU_PATT)
#define EE_ROM_DATA    ((uint8_t *)(uintptr_t)EE_A_ROM_DATA)
#define EE_TXFAULT     ((uint8_t *)(uintptr_t)EE_A_TXFAULT)   // see the map above

static constexpr uint8_t FW_SUPEROS = 0;   // also 0xFF (virgin EEPROM)
static constexpr uint8_t FW_D650    = 1;

// --- d650 storage backend shims ---------------------------------------------
// Same signatures and argument order as the avr-libc eeprom calls they replace.
// SUPEROS_FRAM (303 CPU board v1.2FINAL): the whole d650 area above lives on
// the SPI FRAM at FR_D650_BASE with the SAME internal offsets (the EE_*
// pointer values double as offsets), so the map comment stays authoritative.
// Non-FRAM boards keep the internal EEPROM. EE_FW_SELECT stays in internal
// EEPROM on ALL boards: it is read before any driver init and must not depend
// on the FRAM bus. Scheme ported from SuperOS-303's FRAM branch.
#ifdef SUPEROS_FRAM
#include "fram.h"
static constexpr uint32_t FR_D650_BASE = 0x10000UL;
inline uint8_t d650_st_read(const uint8_t *ee) {
  uint8_t v;
  Fram::read(FR_D650_BASE + (uint16_t)(uintptr_t)ee, &v, 1);
  return v;
}
inline void d650_st_write(uint8_t *ee, uint8_t v) {
  Fram::write(FR_D650_BASE + (uint16_t)(uintptr_t)ee, &v, 1);
}
inline void d650_st_read_block(void *dst, const void *ee, uint16_t n) {
  Fram::read(FR_D650_BASE + (uint16_t)(uintptr_t)ee, (uint8_t *)dst, n);
}
inline void d650_st_write_block(const void *src, void *ee, uint16_t n) {
  Fram::write(FR_D650_BASE + (uint16_t)(uintptr_t)ee, (const uint8_t *)src, n);
}
inline bool d650_st_ready() { return true; }
#else
#include <avr/eeprom.h>
inline uint8_t d650_st_read(const uint8_t *ee) { return eeprom_read_byte(ee); }
inline void d650_st_write(uint8_t *ee, uint8_t v) { eeprom_update_byte(ee, v); }
inline void d650_st_read_block(void *dst, const void *ee, uint16_t n) { eeprom_read_block(dst, ee, n); }
inline void d650_st_write_block(const void *src, void *ee, uint16_t n) { eeprom_update_block(src, ee, n); }
inline bool d650_st_ready() { return eeprom_is_ready(); }
#endif
// Bump this whenever the seeded store layout changes; it forces every device to
// re-seed once via patt_load (emulator patterns reset on that one boot; SuperOS
// patterns live in the separate flash arena and are untouched).
//   0x66 -> 0x67: fixed the ROM-upload path leaving the store flash-erased 0xFF
//                 (= every step of every pattern filled).
// Bump this whenever the TX fault record's LAYOUT changes, exactly as
// EE_EMU_MAGIC_VAL is bumped for the store: a stale record whose magic
// still matches is read with the new field offsets and yields plausible
// numbers, which is the failure this whole record exists to avoid.
//   0x86 -> 0x87: added fault_boot at +11..+12 (2026-08-26). A 0x86
//                 record has 0xFF or 0 there and would decode as a
//                 nonsense boot stamp rather than as 'no record'.
//   0x87 -> 0x88: added the MCUSR reset flags at +13 (last) and +14
//                 (sticky OR of every boot's flags) (2026-08-26).
static constexpr uint8_t EE_TXFAULT_MAGIC = 0x88;   // claim-086
static constexpr uint8_t EE_EMU_MAGIC_VAL = 0x67;
static constexpr uint8_t EE_ROM_MAGIC_VAL = 0x6D;

// Select the other firmware and reboot through the bootloader's app entry.
void combined_switch_firmware(uint8_t fw);

// Shared-settings bridge (defined in main.cpp, which owns the flash_persist.h
// store instance; the emulator side must not include that header or it would
// instantiate a second store). load runs flash_persist_begin() first, so the
// emulator can call it from a cold boot.
void combined_settings_load();
void combined_settings_save();
