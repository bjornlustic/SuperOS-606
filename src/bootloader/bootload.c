/*
 * Minimal Serial MIDI SysEx Bootloader
 * Target: AT90USB1286
 * Clock : 16 MHz
 */

// #define F_CPU 16000000UL

#include <avr/boot.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>

#define APP_ADDRESS 0x0000
#define PAGE_SIZE SPM_PAGESIZE
#define SYSEX_MAX (PAGE_SIZE*2)

static uint8_t page_buffer[PAGE_SIZE];
static uint8_t sysex_buf[SYSEX_MAX];

static volatile uint16_t sysex_index = 0;
static volatile uint8_t in_sysex = 0;

static void uart_init(void) {
  // 31250 baud @ 16 MHz → UBRR = 31
  UBRR1H = 0;
  UBRR1L = 31;

  UCSR1A = 0;
  UCSR1B = (1 << RXEN1);                  // RX only
  UCSR1C = (1 << UCSZ11) | (1 << UCSZ10); // 8N1
}

static uint8_t uart_rx(void) {
  while (!(UCSR1A & (1 << RXC1)))
    ;
  return UDR1;
}

/* returns checksum of decoded bytes */
static uint8_t decode_7bit(uint8_t *in, uint16_t len, uint8_t *out) {
  uint16_t i = 0, o = 0;
  uint8_t check = 0;

  while (i < len) {
    uint8_t msb = in[i++];

    for (uint8_t b = 0; b < 7 && i < len; b++) {
      uint8_t v = in[i++];
      out[o] = v | (((msb >> b) & 1) << 7);
      check ^= out[o++];
      if (o >= PAGE_SIZE)
        return check;
    }
  }
  return check;
}

static void flash_write_page(uint16_t page) {
  uint32_t addr = (uint32_t)page * PAGE_SIZE;

  uint8_t sreg = SREG;
  cli();

  eeprom_busy_wait();

  boot_page_erase(addr);
  boot_spm_busy_wait();

  for (uint16_t i = 0; i < PAGE_SIZE; i += 2) {
    uint16_t w = (uint16_t)(page_buffer[i]) | ((uint16_t)(page_buffer[i + 1]) << 8);
    boot_page_fill(addr + i, w);
  }

  boot_page_write(addr);
  boot_spm_busy_wait();
  boot_rww_enable();

  SREG = sreg;
}

static void jump_to_app(void) {
  cli();

  // If application not blank
  if (*(uint16_t *)APP_ADDRESS != 0xFFFF) {
    ((void (*)(void))APP_ADDRESS)();
  }

  // Otherwise stay here forever?
  //while (1) ;
  // nah, we'll just dump back into the updater
}

static uint8_t count = 0;
static void process_sysex(uint8_t *data, uint16_t len) {
  if (len < 2)
    return;

  if (data[0] != 0x7D)
    return;

  uint8_t cmd = data[1];

  if (cmd == 0x01 && len > 9) {
    uint16_t page = ((uint16_t)data[2] << 7) | data[3];
    uint16_t packed_len = ((uint16_t)data[4] << 7) | data[5];
    uint8_t cksum = (data[6] << 4) | data[7];

    if (packed_len + 8 > len)
      return;

    // progress: cycle step LEDs 1-4 (PORTF: select 0 low, one PG row high).
    // The old PORTD indicator was the 303's; on the 606 PD4-7 go to the RAM
    // data bus, so nothing was visible.
    PORTF = 0x0E | (uint8_t)(0x10 << (count++ & 3));

    // if they match, cksum will become zero
    cksum ^= decode_7bit(&data[8], packed_len, page_buffer);
    if (cksum) {
      // uh-oh bad checksum: blink step LEDs 1-4 together forever
      while (1) {
        PORTF ^= 0xF0;
        _delay_ms(200);
      }
    }
    flash_write_page(page);
  } else if (cmd == 0x02) {
    jump_to_app();
  }
}

static void midi_task(void) {
  uint8_t b = uart_rx();

  if (b == 0xF0) {
    in_sysex = 1;
    sysex_index = 0;
    return;
  }

  if (!in_sysex)
    return;

  if (b == 0xF7) {
    process_sysex(sysex_buf, sysex_index);
    in_sysex = 0;
    return;
  }

  if (b < 0x80 && sysex_index < SYSEX_MAX)
    sysex_buf[sysex_index++] = b;
}

int main(void) {
  // SysEx entry flag FIRST: the app parks BOOT_MAGIC in GPIOR0 before its
  // `jmp 0x1F000` (main.cpp, SysEx 0x4A), so a MIDI-requested update stays
  // resident with no hand on the panel. Consumed immediately -- any real
  // reset (power-on, watchdog, EXECUTE-then-reset) reads 0 and falls
  // through to the app as before. Until 2026-08-27 this flag was written by
  // the app and checked by NOBODY, so 0x4A bounced straight back to the app
  // and the only way in was holding TAP at power-on.
  uint8_t stay = (GPIOR0 == 0xB7);   // BOOT_MAGIC, keep in sync with main.cpp
  GPIOR0 = 0;
  // Stash the reset cause for the app's diagnostics (combined.cpp reads
  // GPIOR1 into superos_bootcause_mirror), THEN clear it: WDRF pins WDE on,
  // and once MCUSR is zeroed the cause is gone for good.
  GPIOR1 = MCUSR;
  MCUSR = 0;     // clear WDRF so a watchdog reboot can't pin WDE on
  wdt_disable();
  // Full-speed clock, whatever the app was running: the 4 MHz app envs
  // divide the core via CLKPR and a jump here does not reset it, which
  // would leave the 31250-baud divisor 4x wrong. Timed sequence.
  CLKPR = (1 << CLKPCE);
  CLKPR = 0;
  DDRF = 0xFF; // select pin outputs
  DDRB = 0x00; // button inputs
  uart_init();

  // check for button combo to stop the jump
  PORTF = 0x00;
  PORTF = 0x0F;
  _delay_ms(40);
  if (stay || (PINB & (1 << 1))) { // SysEx 0x4A entry, or hold WRITE/NEXT/TAP
    // indicate bootloader mode on the 606's own step LEDs: blink steps 1-4
    // twice, then hold step 1 solid while waiting for SysEx
    for (uint8_t i = 0; i < 4; ++i) {
      PORTF = (i & 1) ? 0x0E : 0xFE;
      _delay_ms(150);
    }
    PORTF = 0x1E;  // step 1 solid = bootloader resident

    while (1) {
      midi_task();
    }
  }

  jump_to_app();
}
