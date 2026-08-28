/* host shim: flatten PROGMEM for the difftest build */
#pragma once
#define PROGMEM
#define pgm_read_byte(x) (*(const unsigned char *)(x))
#define pgm_read_word(x) (*(const unsigned short *)(x))
