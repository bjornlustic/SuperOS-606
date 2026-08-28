// combined.cpp -- entry dispatch for the combined SuperOS-606 + D650C build.
// Empty TU in non-combined builds. Ported from SuperOS-303's combined.cpp
// (same MCU, same bootloader scheme, same USB-PLL failure mode).
#ifdef SUPEROS_COMBINED
#include <Arduino.h>
#include <avr/eeprom.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include "pins.h"
#include "hw.h"
#include "combined.h"
#ifdef SUPEROS_FRAM
#include "fram_eeprom.h"
#endif

// Pre-main boot guard. The Teensy core's usb_init() runs BEFORE setup() and
// busy-waits forever on USB PLL lock. If the PLL misses lock -- seen on the
// 303 after a watchdog reboot landed while the previous firmware's USB/PLL
// was still running -- the unit wedges dead until power-off. Arm a 2 s
// watchdog from .init3 so ANY pre-setup hang retries the boot. setup()
// replaces it with the permanent 8 s loop watchdog.
// MCUSR MIRROR. The reset flags say WHY the last reset happened (WDRF
// watchdog, BORF brownout, EXTRF external, PORF power-on) and they are the
// only instrument that separates them. This function zeroes MCUSR, and so
// does setup(), so before today the flags were destroyed in .init3 and the
// cause of a reset was UNOBSERVABLE on this machine.
//
// It became worth observing on 2026-08-26: the boot counter showed the 606
// restarting under sustained SysEx pattern-push load (boots 1 -> 4 over ~250
// pushes), which is a different fault from claim-086's deafness (that leaves
// the machine running and merely silent, with boots unchanged across it).
//
// .noinit so the value survives the reset that produced it; it must NOT be
// zero-initialised by the C runtime, which runs after .init3.
//
// THE MIRROR READ 0x00 ON EVERY BOOT AND THE CONTROL FAILED (2026-08-26). A
// 0x4D round trip reboots through wdt_enable(WDTO_15MS) and MUST leave WDRF
// 0x08; it left 0x00 while `boots` correctly went 1 -> 2, so the reboot
// happened and the mirror did not see it. Cause, found by reading the boot
// path rather than by another trial: **the BOOTLOADER gets there first.**
// BOOTRST is programmed, so EVERY reset vectors into the boot section, and
// `bootloader/bootload.c:369` does
//
//     GPIOR1 = MCUSR;  MCUSR = 0;  wdt_disable();
//
// before it jumps to us. It must: WDRF forces WDE on, and after a watchdog
// reset wdt_disable() alone cannot clear it, so the chip reset-loops every
// 15 ms until power-off. So MCUSR is ALWAYS 0 by the time .init3 runs on this
// machine, and reading it here could never have produced anything else. The
// cause is not lost, it is in GPIOR1, which the bootloader stashed it in and
// which survives the jump.
//
// Both are captured, and kept SEPARATE rather than merged, because they answer
// different questions. GPIOR1 is the cause when the boot came through the
// bootloader; MCUSR is the cause when it did not (an image with BOOTRST
// unprogrammed, or a bootloader older than 70d6f2b that does not stash). If
// they are OR-ed at the source, a reader can never tell a real flag from an
// artifact of the path.
//
// GPIOR1 is honest on the no-reset path too: SysEx 0x4A jumps into the
// bootloader without a reset, MCUSR is already 0 (setup() zeroed it), so the
// stash writes 0 and the app boots reading "no reset cause", which is true.
extern "C" {
uint8_t superos_mcusr_mirror __attribute__((section(".noinit")));
uint8_t superos_bootcause_mirror __attribute__((section(".noinit")));
}

extern "C" __attribute__((naked, used, section(".init3")))
void combined_boot_guard(void) {
  superos_mcusr_mirror = MCUSR;   // BEFORE the zero, or there is nothing to read
  superos_bootcause_mirror = GPIOR1;  // what the bootloader saw, before it zeroed
  MCUSR = 0;
  wdt_enable(WDTO_2S);
}

// main.cpp and d650/emu_avr.cpp rename their entry points to these.
void superos_setup(); void superos_loop(); void superos_pcint();
void emu_setup();     void emu_loop();     void emu_pcint();

// Matrix-line snapshot for the boot probe / switch lockout below. usb_init()
// runs pre-main, so in USB builds the engine clock is already corrupting raw
// reads by the time setup() probes the panel (phantom-HIGH = pressed would
// fake the escape chord and pin the lockout at its timeout): use the
// drained/frozen read from hw.h there, raw PINB everywhere else.
static inline uint8_t matrix_pinb() {
#ifdef SUPEROS_USB_SCAN_FREEZE
  return hw::ClampedSnapshot();
#else
  return PINB;
#endif
}

static uint8_t g_fw = FW_SUPEROS;

// Both firmwares use PCINT0 on the PA3 status line; dispatch by active side.
ISR(PCINT0_vect) {
  if (g_fw == FW_D650) emu_pcint(); else superos_pcint();
}

// Power-on escape: CLEAR + FUNCTION + PATTERN GROUP held while switching on
// forces SuperOS. One direct matrix probe of row 3 (PH3 low, PA0/1/2 = the
// three buttons), before either firmware starts.
static bool escape_held() {
  hw::Init();                       // selects high, inputs floating-defined
  PORTF = 0x0F & ~(1 << 3);         // select row 3
  delayMicroseconds(90);            // PA lines settle slowly (see hw.h note)
  const uint8_t pa = matrix_pinb() & 0x07;  // PA0=CLEAR, PA1=FUNCTION, PA2=GROUP
  PORTF = 0x0F;
  return pa == 0x07;
}

void setup() {
  MCUSR = 0;
  // Permanent 8 s freeze-recovery watchdog, petted every loop() pass (root
  // cause on the 303: intermittent post-swap USB freeze below our code).
  wdt_enable(WDTO_8S);
#ifdef SUPEROS_USB_MIDI
  UDCON  |= _BV(DETACH);   // park the engine BEFORE any matrix read: usb_init
  USBCON |= _BV(FRZCLK);   // (pre-main) left it running, and with a cable in
  PLLCSR  = 0;             // the escape probe below would read phantom
                           // CLEAR+FUNCTION+GROUP. The loop's VBUS gate
                           // attaches it ~150 ms in.
#endif
  const uint8_t sel = eeprom_read_byte(EE_FW_SELECT);
  g_fw = (sel == FW_D650) ? FW_D650 : FW_SUPEROS;
#ifdef SUPEROS_FRAM
  // Mount the FRAM store before dispatch: the d650 side's storage shims
  // (combined.h) need the bus initialized and the first-boot format (which
  // kills stale d650 magics) to have run. superos_setup() mounts it again via
  // flash_persist_begin(); begin() is idempotent. FramEeprom is stateless, so
  // a local instance is free.
  { FramEeprom m; m.begin(); }
#endif
  if (g_fw == FW_D650 && escape_held()) {
    g_fw = FW_SUPEROS;
    eeprom_update_byte(EE_FW_SELECT, FW_SUPEROS);
  }
  if (g_fw == FW_D650) emu_setup(); else superos_setup();
}

void loop() {
  wdt_reset();
  if (g_fw == FW_D650) emu_loop(); else superos_loop();
}

void combined_switch_firmware(uint8_t fw) {
  wdt_reset();                       // fresh 8 s budget for the lockout below
  eeprom_update_byte(EE_FW_SELECT, fw);
  // Input lockout before the reboot: a key still held through the reset can
  // land in the bootloader's stay-resident window (TAP = PINB bit1 sampled
  // ~40 ms after reset; the diode-less matrix can ghost held keys onto it).
  // Wait until every momentary key reads released for 250 ms straight:
  // TAP (status PA1), the 16 step keys (PB x 4 rows), and the row-3 buttons
  // (CLEAR/FUNCTION/GROUP). Rotary levels and the RUN FF level are ignored.
  // Hard 4 s timeout so a stuck line can't block the switch forever.
  {
    const uint32_t t0 = millis();
    uint32_t idle_since = millis();
    while (millis() - t0 < 4000) {
      bool any = false;
      PORTF = 0x0F; delayMicroseconds(90);
      if (matrix_pinb() & 0x02) any = true;           // TAP
      for (uint8_t s = 0; s < 4; ++s) {
        PORTF = (uint8_t)(0x0F & ~(1 << s)); delayMicroseconds(90);
        const uint8_t b = matrix_pinb();              // one snapshot per row
        if (b & 0xF0) any = true;                     // step keys
        if (s == 3 && (b & 0x07)) any = true;         // CLEAR/FUNCTION/GROUP
      }
      PORTF = 0x0F;
      const uint32_t now = millis();
      if (any) idle_since = now;
      // 100 ms of verified-released is plenty: the bootloader samples TAP
      // ~40 ms after the reset that follows, and the reset path adds ~45 ms
      // on its own. (Was 250 ms; part of the switch-latency trim 2026-08-27.)
      else if (now - idle_since >= 100) break;
      delay(2);
    }
  }
  // Shut USB and its PLL down cleanly before the reset so the next boot's
  // usb_init() starts the PLL cold (the 303's PLL-lock-hang trigger).
  cli();
  UDIEN = 0;
  UDCON |= (1 << DETACH);
  _delay_ms(30);
  USBCON = 0;
  PLLCSR = 0;
  wdt_enable(WDTO_15MS);             // hardware reset via watchdog
  for (;;) {}
}
#endif
