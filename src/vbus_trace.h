#pragma once
// Bench diagnostic (claim-086). Answers ONE question that no host-side
// instrument can reach: does this AVR's USB engine actually SEE VBUS?
//
// Why it has to exist. When the 606 is in the fault, hub 1-1 port 4 reads
// `0100 power` with no connect. A device that parked itself
// (usb_vbus_gate's else-branch: DETACH + FRZCLK + PLL off) and a USB-C cable
// that is not in the socket produce THE SAME BYTES at the hub, so the host
// cannot separate them, and USB is exactly the channel that is down.
//
// The channel this uses instead is ISP: stash the gate's own inputs into
// EEPROM while the machine runs, then read them back with avrdude. It needs
// no USB and no DIN.
//
// READ THIS BEFORE FLASHING IT: on the 606 EESAVE is UNPROGRAMMED
// (hfuse 0xDA, claim-112), so the chip erase that precedes a flash write
// WIPES this record along with everything else. Write flash FIRST, then
// EEPROM, and take the reading before any subsequent flash.
#ifdef SUPEROS_VBUS_TRACE
#include <avr/eeprom.h>
#include <avr/io.h>
#include <Arduino.h>

// Immediately above the claim-086 record at 0xC20+16. combined.h owns the map;
// this is bench-only and does not edit it, so it asserts its own place instead.
static constexpr uint16_t EE_A_VBUSTRACE = 0xC30;
static constexpr uint8_t  VBUSTRACE_MAGIC = 0x5B;

// +0  magic          +1 USBSTA first pass   +2 USBSTA OR   +3 USBSTA AND
// +4..5 gate passes (saturating)            +6 flags       +7 UDCON last
// +8..9 first vbus-high, millis>>8 (0xFFFF = never)
// +10..11 last flush, millis>>8             +12 USBSTA last
// +13 USBCON last    +14 PLLCSR last        +15 reserved
//
// flags: bit0 latch ever set    bit1 attach ever taken
//        bit2 vbus ever high    bit3 PLL lock timed out
static uint8_t  vbt_first  = 0xFF, vbt_or = 0x00, vbt_and = 0xFF;
static uint16_t vbt_passes = 0;
static uint8_t  vbt_flags  = 0;
static uint16_t vbt_first_high = 0xFFFF;
static uint32_t vbt_last_ms = 0;
static bool     vbt_started = false;

static inline void vbus_trace_flag(uint8_t bit) { vbt_flags |= (uint8_t)(1u << bit); }

static inline void vbus_trace_sample() {
  const uint8_t st = USBSTA;
  if (!vbt_started) { vbt_started = true; vbt_first = st; }
  vbt_or  |= st;
  vbt_and &= st;
  if (vbt_passes != 0xFFFF) ++vbt_passes;
  if (st & _BV(VBUS)) {
    vbus_trace_flag(2);
    if (vbt_first_high == 0xFFFF) vbt_first_high = (uint16_t)(millis() >> 8);
  }

  // Flush on CHANGE, plus a slow heartbeat. The first version of this flushed
  // once a second, and that was a defect worth naming: eeprom_update_byte only
  // burns a cell when the value differs, but the PASS COUNTER differs every
  // second by construction, so it wrote ~2 cells/s forever. Against a 100k
  // endurance that is ~27 hours to exhaustion on a machine somebody plays.
  // A diagnostic must not consume the part it is watching.
  //
  // What actually needs to be caught is a TRANSITION (vbus dropping, the latch
  // arming, an attach), so those flush immediately; the counter rides along on
  // a 60 s heartbeat, which is 60x less wear and still dates any event to the
  // minute.
  static uint8_t vbt_seen_or = 0xFF, vbt_seen_flags = 0xFF, vbt_seen_udcon = 0xFF;
  const bool changed = (vbt_or != vbt_seen_or) || (vbt_flags != vbt_seen_flags) ||
                       (UDCON  != vbt_seen_udcon);
  const uint32_t now = millis();
  if (!changed && (now - vbt_last_ms) < 60000) return;
  vbt_seen_or = vbt_or; vbt_seen_flags = vbt_flags; vbt_seen_udcon = UDCON;
  vbt_last_ms = now;

  uint8_t *p = (uint8_t *)(uintptr_t)EE_A_VBUSTRACE;
  eeprom_update_byte(p +  0, VBUSTRACE_MAGIC);
  eeprom_update_byte(p +  1, vbt_first);
  eeprom_update_byte(p +  2, vbt_or);
  eeprom_update_byte(p +  3, vbt_and);
  eeprom_update_byte(p +  4, (uint8_t)(vbt_passes & 0xFF));
  eeprom_update_byte(p +  5, (uint8_t)(vbt_passes >> 8));
  eeprom_update_byte(p +  6, vbt_flags);
  eeprom_update_byte(p +  7, UDCON);
  eeprom_update_byte(p +  8, (uint8_t)(vbt_first_high & 0xFF));
  eeprom_update_byte(p +  9, (uint8_t)(vbt_first_high >> 8));
  const uint16_t t = (uint16_t)(now >> 8);
  eeprom_update_byte(p + 10, (uint8_t)(t & 0xFF));
  eeprom_update_byte(p + 11, (uint8_t)(t >> 8));
  eeprom_update_byte(p + 12, USBSTA);
  eeprom_update_byte(p + 13, USBCON);
  eeprom_update_byte(p + 14, PLLCSR);
  eeprom_update_byte(p + 15, 0);
}
#else
static inline void vbus_trace_sample() {}
static inline void vbus_trace_flag(uint8_t) {}
#endif
