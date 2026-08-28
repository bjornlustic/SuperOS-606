// ---------------------------------------------------------------------------
// Stack high-water mark for the 606, measured on the machine instead of derived
// from `.su` sidecars. claim-086 / claim-076.
//
// WHY THIS EXISTS ON THIS MACHINE. claim-086's 127-push reset is a WATCHDOG
// reset (WDRF 0x08, BORF never set across 6 boots, finding 45). The two live
// mechanisms are "the loop watchdog simply expired" and "the stack was smashed".
// The duration branch got WEAKER on 2026-08-26, not stronger: `gc()` is ~41 page
// programs at ~9 ms = ~370 ms, and SPM timing comes off the internal RC
// oscillator so the /4 divide does not slow it. That is 4% of the 8 s window.
// So the stack branch is what is left, and the only number it has is STATIC:
// `tools/bench/stackchain.py` reports a 1070 B deepest mainline chain (through
// `FlashEeprom::gc`) plus 33 B worst ISR against 1422 B free.
//
// **That 1070 is a LOWER BOUND and must not be read as a measurement.** 18
// symbols on the chain contain `icall` sites the walker cannot follow,
// `FlashEeprom`'s among them, and the SPM service's own frame is uncounted
// entirely. A 22% margin quoted from a lower bound is not a margin. claim-080 on
// the 808 was exactly this shape and it was an overflow.
//
// A painted mark has none of the walker's failure modes: it follows every
// indirect call, every library call and every path nobody thought to walk,
// because it is not a model of the program, it is the RAM the program actually
// touched.
//
// HOW IT WORKS. Fill the whole free region with a known byte before the C
// runtime sets SP, then later find the lowest address that is no longer that
// byte. Everything from there up to RAMEND has been under the stack at some
// point since the paint ran.
//
// WHAT MAKES IT SOUND HERE. Two preconditions, both checked on this firmware
// rather than inherited from the 808:
//
//  1. **The painted region must be stack and nothing else.** `avr-nm` on
//     `combined-rom-usb-4mhz` shows NO `malloc`, NO `free` and NO `__brkval`, so
//     no heap ever grows up out of `_end`. If a future build links malloc, this
//     instrument reports the heap as stack usage and must be re-derived, not
//     trusted.
//  2. **The paint must not eat `.noinit`, which on the 606 carries the reset
//     cause.** `.noinit` is at 0x1B6C..0x1B71 (`superos_mcusr_mirror`,
//     `superos_bootcause_mirror` and this file's own witness) and `_end` is
//     ABOVE it, so the painter never reaches them. This is not a detail: the
//     whole of claim-086's cause evidence lives in those bytes, and painting
//     over them would have destroyed the one result this machine has.
//
// THE ONE FALSE READING IT CAN GIVE, stated so nobody has to discover it: if the
// deepest frame happened to store 0xC5 at the very byte the walk stops on, the
// mark reads shallower than the truth, by whatever run of 0xC5 sits at the
// bottom of that frame. That is the SAME direction of error as the static
// walker, so a hardware number WORSE than 1070 is unambiguous and a hardware
// number better than it is the case to be careful with. Drive it differentially
// (read, exercise, read again) rather than trusting one absolute figure.
//
// RE-ARMING WITHOUT A POWER CYCLE. The paint only happens on a trip through the
// crt. `F0 7D 4A F7` (into the bootloader) then `F0 7D 02 F7` (EXECUTE) jumps to
// 0x0000, which runs `.init1` again, so the mark re-arms over the wire with no
// hands and no flash write. That matters here because the machine this is for
// has spent a day needing hands.
// ---------------------------------------------------------------------------
#pragma once

#ifdef SUPEROS_STACK_HWM

#include <stdint.h>

// Linker-provided bounds of the free region. `_end` is the first byte past
// .bss/.noinit; `__stack` is RAMEND. Both are addresses in the data space.
extern "C" uint8_t _end;
extern "C" uint8_t __stack;

// Not 0x00 and not 0xFF: both of those are what uninitialised RAM and cleared
// .bss look like, so either would make "the paint never ran" indistinguishable
// from "the stack never got here".
// A macro and not a constexpr: the painter needs it as an assembler immediate in
// a `naked` function, and gcc will not fold a C++ constant into an "M" operand
// there.
#define STACK_HWM_PAINT 0xC5

// Witness that `.init1` actually executed, in `.noinit` so the paint cannot
// reach it and `.init4`'s bss clear cannot zero it.
//
// **What this check is worth, stated with its limit.** It catches the paint
// being dropped from the image (a linker/section mistake), because then nothing
// ever writes 0xA5 here. It does NOT catch it on a warm restart if a previous
// boot of a DIFFERENT image had set it, since `.noinit` survives a reset. It is
// a cheap secondary check and it is not the instrument's red condition; the burn
// ladder below is.
extern "C" uint8_t stack_hwm_witness __attribute__((section(".noinit")));
#define STACK_HWM_WITNESS 0xA5

// Runs in .init1, which is BEFORE avr-libc sets SP in .init2, before .bss is
// cleared in .init4, and before `combined_boot_guard` in .init3 stashes the
// reset cause. So the whole region including the top of the stack is painted,
// and nothing is live on the stack to destroy: this is reached by fall-through
// from .init0 with no return address pushed. `naked` is what keeps it that way,
// and it must not return: control falls through to .init2.
//
// Deliberately assembly rather than a C loop. A C loop here would need SP set up
// to be safe, which is exactly what has not happened yet.
__attribute__((used, naked, section(".init1")))
static void stack_hwm_paint(void) {
  __asm__ volatile (
    "  ldi r30, lo8(_end)                \n"
    "  ldi r31, hi8(_end)                \n"
    "  ldi r24, 0xC5                     \n"   // STACK_HWM_PAINT
    "  ldi r25, hi8(__stack)             \n"
    "  rjmp 2f                           \n"
    "1:                                  \n"
    "  st   Z+, r24                      \n"
    "2:                                  \n"
    "  cpi  r30, lo8(__stack)            \n"
    "  cpc  r31, r25                     \n"
    "  brlo 1b                           \n"
    "  breq 1b                           \n"
    "  ldi  r24, 0xA5                    \n"   // STACK_HWM_WITNESS
    "  sts  stack_hwm_witness, r24       \n"
  );
}

// Bytes at the bottom of the free region that are still painted, i.e. RAM the
// stack has never reached. The peak is stack_hwm_free() - stack_hwm_unused().
static uint16_t stack_hwm_unused(void) {
  const uint8_t *p   = &_end;
  const uint8_t *top = &__stack;
  uint16_t n = 0;
  while (p <= top && *p == STACK_HWM_PAINT) { ++p; ++n; }
  return n;
}

// Total size of the region the stack has to live in, computed by the MACHINE
// from its own linker symbols rather than carried between sessions as a number
// (L39). Expected 1422 on `combined-rom-usb-4mhz`; if the host sees a different
// figure the flashed image is not the one the static numbers describe.
static uint16_t stack_hwm_free(void) {
  return (uint16_t)(&__stack - &_end + 1);
}

// The address the paint started from. Published so the host can check it against
// the ELF it is analysing: if these disagree, the flashed binary is not the one
// the static numbers describe, and that has been a real failure here (L12/L14).
static uint16_t stack_hwm_base(void) {
  return (uint16_t)(uintptr_t)&_end;
}

// ---------------------------------------------------------------------------
// Deliberate stack burn, so the instrument has a RED CONDITION.
//
// This is the whole lesson of finding 43 and it is why the ladder exists at all:
// **an unmoving mark is exactly what a broken mark looks like.** The 808's first
// hardware read was 494 B and did not move under sixteen slot dumps, four
// pushes, sixteen randomizes, transport plus 400 clocks or an edit storm, and
// that number was unquotable until a burn of a KNOWN size made it rise by about
// that much. Do not quote a 606 number that has not been through the ladder.
//
// Bench only: everything in this file lives inside SUPEROS_STACK_HWM, which is
// `env:combined-rom-usb-4mhz-hwm` and nothing that ships.
// ---------------------------------------------------------------------------
extern "C" volatile uint8_t g_hwm_sink;

#define STACK_HWM_BURN_PAD   32
// The cap is a BACKSTOP, not the real limit: `stack_hwm_burn` stops on its own
// when SP would fall within STACK_HWM_BURN_FLOOR of `_end`, so the burn can
// never become the overflow it is measuring for. 32 frames at ~36 B is ~1150 B,
// which is more than the 1422 B region has to spare once the mainline chain is
// in it, so on this machine the SP guard is what will actually stop the ladder.
// That saturation is OBSERVABLE (the reply carries a `saturated` flag) and it is
// the cap working, not a ceiling in the measurement.
#define STACK_HWM_BURN_MAX   32
// Bytes that must stay untouched below the deepest burn frame. The worst ISR on
// this build is 33 B (`stackchain.py`), so 192 is ~5.8x that. An ISR landing at
// the bottom of the ladder is the one way this instrument could itself cause the
// fault it is looking for.
#define STACK_HWM_BURN_FLOOR 192

extern "C" uint8_t g_hwm_saturated;

__attribute__((noinline)) static void stack_hwm_burn(uint8_t depth) {
  volatile uint8_t pad[STACK_HWM_BURN_PAD];
  for (uint8_t i = 0; i < STACK_HWM_BURN_PAD; ++i) pad[i] = (uint8_t)(depth + i);
  if (depth) {
    // Read SP as it stands INSIDE this frame, i.e. after `pad` is allocated, so
    // the guard is checked against the depth already reached and not against
    // where the caller was.
    const uint16_t sp = (uint16_t)SP;
    if (sp > (uint16_t)(uintptr_t)&_end + STACK_HWM_BURN_FLOOR + STACK_HWM_BURN_PAD)
      stack_hwm_burn((uint8_t)(depth - 1));
    else
      g_hwm_saturated = 1;
  }
  g_hwm_sink = (uint8_t)(g_hwm_sink + pad[0]);
}

static inline void stack_hwm_burn_capped(uint8_t depth) {
  g_hwm_saturated = 0;
  stack_hwm_burn(depth > STACK_HWM_BURN_MAX ? STACK_HWM_BURN_MAX : depth);
}

#endif  // SUPEROS_STACK_HWM
