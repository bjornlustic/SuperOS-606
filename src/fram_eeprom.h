#pragma once
// fram_eeprom.h -- FRAM-backed block store, API-compatible with FlashEeprom.
// CY15B104Q 512 KB SPI FRAM (SuperOS-303 CPU board v1.2FINAL). Same logical
// block-id space as the flash arena but with none of its mechanics: no banks,
// no GC, no wear budget (~10^13 cycles), and no CPU-halting SPM page writes --
// SPI runs with interrupts live, so saves can never stall the sequencer or
// the UART. Ported from SuperOS-303's combined650csuperOS-FRAM branch.
//
// Layout: 16-byte arena header at address 0, then one fixed 256-byte cell per
// block id:
//   cell(id) = 16 + id * 256
//   cell[0] = 0xA7 magic   cell[1] = payload len (1..FE_MAX_PAYLOAD)
//   cell[2..3] = CRC16-CCITT of payload (lo, hi)   cell[4..] = payload
// 48 cells end at ~12.3 KB; the d650 area starts at 0x10000 (combined.h) and
// the rest of the 512 KB is free for future use.
//
// The header magic is 'S','6','F' (vs the 303 firmware's 'S','3','F'): the
// same physical board can serve either instrument, and the pattern formats
// differ, so a board moved between hosts re-formats its SuperOS area on the
// first mount instead of misreading the other firmware's blocks.
//
// Fresh (or garbage) FRAM is caught twice: the arena header magic triggers a
// one-time format() on first mount, and the per-cell CRC rejects stray data.
// Power-cut safety: write() kills the cell magic first, then payload, then the
// full header. A cut anywhere leaves the cell reading as absent (never torn);
// losing the in-flight block is the accepted cost of a single-copy layout.

#include "fram.h"
#include "flash_eeprom.h"   // FE_MAX_BLOCKS / FE_MAX_PAYLOAD / fe_crc16

class FramEeprom {
public:
  typedef uint8_t (*ProgramFn)(uint16_t abs_page, const uint8_t *buf256);
  typedef void    (*ReadFn)(uint16_t abs_page, uint8_t *buf256);

  static constexpr uint32_t kHeaderAddr    = 0;
  static constexpr uint32_t kCellBase      = 16;
  static constexpr uint32_t kCellSize      = 256;
  static constexpr uint8_t  kMagic         = 0xA7;
  static constexpr uint8_t  kFormatVersion = '1';

  // Page-hook args accepted for FlashEeprom drop-in compatibility; unused.
  bool begin(ProgramFn, ReadFn) { return begin(); }
  bool begin() {
    Fram::init();
    uint8_t h[4];
    Fram::read(kHeaderAddr, h, 4);
    if (h[0] == 'S' && h[1] == '6' && h[2] == 'F' && h[3] == kFormatVersion)
      return true;
    // First mount of a fresh/unknown FRAM: also kill the d650 area magics
    // (combined.h map at 0x10000: EE_EMU_MAGIC at +0x001, EE_ROM_MAGIC at
    // +0x008) so random FRAM contents can never masquerade as valid emulator
    // state or a stored mask ROM. Explicit format() calls (SuperOS layout
    // change) leave the d650 area alone, mirroring how the flash build never
    // touched the d650 EEPROM.
    const uint8_t dead = 0;
    Fram::write(0x10001UL, &dead, 1);
    Fram::write(0x10008UL, &dead, 1);
    return format();
  }

  // Returns the stored payload length (clamped to dst_cap), 0 if absent/bad.
  uint8_t read(uint8_t id, uint8_t *dst, uint8_t dst_cap) {
    if (id >= FE_MAX_BLOCKS) return 0;
    uint8_t hdr[4];
    Fram::read(cell(id), hdr, 4);
    if (hdr[0] != kMagic) return 0;
    uint8_t len = hdr[1];
    if (len == 0 || len > FE_MAX_PAYLOAD) return 0;
    uint8_t buf[FE_MAX_PAYLOAD];
    Fram::read(cell(id) + 4, buf, len);
    if (fe_crc16(0xFFFF, buf, len) !=
        (uint16_t(hdr[2]) | (uint16_t(hdr[3]) << 8)))
      return 0;
    if (len > dst_cap) len = dst_cap;
    memcpy(dst, buf, len);
    return len;
  }

  bool write(uint8_t id, const uint8_t *src, uint8_t len) {
    if (id >= FE_MAX_BLOCKS || len == 0 || len > FE_MAX_PAYLOAD) return false;
    const uint16_t crc = fe_crc16(0xFFFF, src, len);
    uint8_t hdr[4] = {kMagic, len, uint8_t(crc), uint8_t(crc >> 8)};
    const uint8_t dead = 0;
    Fram::write(cell(id), &dead, 1);        // invalidate first (power-cut safe)
    Fram::write(cell(id) + 4, src, len);
    Fram::write(cell(id), hdr, 4);          // header last = commit
    return true;
  }

  bool format() {
    const uint8_t dead = 0;
    for (uint16_t id = 0; id < FE_MAX_BLOCKS; ++id)
      Fram::write(kCellBase + uint32_t(id) * kCellSize, &dead, 1);
    const uint8_t h[4] = {'S', '6', 'F', kFormatVersion};
    Fram::write(kHeaderAddr, h, 4);
    return true;
  }

private:
  static uint32_t cell(uint8_t id) { return kCellBase + uint32_t(id) * kCellSize; }
};
