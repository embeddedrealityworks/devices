#pragma once

/// @defgroup sd_spi SD card
/// SD card in SPI mode (SDSC v1/v2, SDHC, SDXC), SPI mode 0: a
/// hal::block_device, so fatfs runs on it.
///
/// @code
/// using sd = hal::device::sd_spi<hal::spi<mcu::spi2, {.max_speed = 400'000 * Hz}>, cs, hal::clock>;
/// sd::init(1000 * ms);     // the bus at 100-400 kHz until this returns
/// // then the SPI may be set up again at up to 25 MHz
/// fatfs::volume vol{sd{}};
/// @endcode
///
/// shortcut: the driver doesn't change the bus speed; the app inits the SPI
/// slow for init() and fast after. One block per command (CMD17/CMD24): fine
/// for files, slow for big transfers; CMD18/CMD25 when that matters. No CRC
/// (SPI mode has it off by default).
#include <hal/block.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup sd_spi
/// @{

/// An SD card: a hal::block_device.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
/// @tparam Clock times the waits.
template <spi_bus Spi, auto Cs, monotonic_clock Clock>
struct sd_spi {
  static inline bool          block_addressed = false; ///< SDHC/SDXC: LBA, not bytes
  static inline std::uint32_t blocks          = 0;

  /// Identifies the card: CMD0, CMD8, ACMD41 until ready, CMD58, CSD.
  /// Error::absent for no card (or one that never answers).
  static auto init(milliseconds t) -> result<> {
    blocks = 0;
    auto const expired = Clock{}.deadline(t);
    Cs.write(true);
    std::array<std::uint8_t, 10> ff{};
    ff.fill(0xFF);
    if (auto r = Spi{}.write(ff, t); not r) { // 80 clocks with CS high
      return r;
    }
    if (auto r1 = command(0, 0, t); not r1 or *r1 != idle) {
      return end(std::unexpected(Error::absent));
    }
    end({});
    auto r1 = command(8, 0x1AAU, t); // 2.7-3.6 V, check pattern 0xAA
    if (not r1) {
      return end(std::unexpected(r1.error()));
    }
    bool const v2 = (*r1 & illegal) == 0;
    if (v2) {
      std::array<std::uint8_t, 4> r7{};
      if (auto r = Spi{}.read(r7, t); not r or (r7[2] & 0xFU) != 1U or r7[3] != 0xAA) {
        return end(std::unexpected(Error::absent));
      }
    }
    end({});
    while (true) {
      r1 = command(55, 0, t);
      end({});
      if (r1) {
        r1 = command(41, v2 ? 0x4000'0000U : 0U, t); // HCS
        end({});
      }
      if (r1 and *r1 == 0) {
        break;
      }
      if (expired()) {
        return std::unexpected(Error::absent);
      }
    }
    block_addressed = false;
    if (v2) {
      std::array<std::uint8_t, 4> ocr{};
      r1 = command(58, 0, t);
      if (not r1 or *r1 != 0 or not Spi{}.read(ocr, t)) {
        return end(std::unexpected(Error::bus));
      }
      end({});
      block_addressed = (ocr[0] & 0x40U) != 0; // CCS
    }
    if (not block_addressed) {
      if (r1 = command(16, block_size, t); not r1 or *r1 != 0) {
        return end(std::unexpected(Error::bus));
      }
      end({});
    }
    std::array<std::uint8_t, 16> csd{};
    if (r1 = command(9, 0, t); not r1 or *r1 != 0) {
      return end(std::unexpected(Error::bus));
    }
    if (auto r = data_in(csd, t); not r) {
      return end(r);
    }
    end({});
    blocks = capacity(csd);
    return {};
  }

  /// The card's 512-byte blocks, known after init().
  static auto block_count() -> std::uint32_t { return blocks; }

  /// Whole blocks from lba on; t is per block.
  static auto read(std::uint32_t lba, std::span<std::byte> out, milliseconds t) -> result<> {
    for (std::size_t i = 0; i < out.size() / block_size; ++i) {
      auto const r1 = command(17, address(lba + static_cast<std::uint32_t>(i)), t);
      if (not r1 or *r1 != 0) {
        return end(std::unexpected(r1 ? Error::bus : r1.error()));
      }
      auto const blk = out.subspan(i * block_size, block_size);
      if (auto r = data_in({reinterpret_cast<std::uint8_t *>(blk.data()), block_size}, t); not r) {
        return end(r);
      }
      end({});
    }
    return {};
  }

  /// Whole blocks from lba on; t is per block.
  static auto write(std::uint32_t lba, std::span<std::byte const> in, milliseconds t) -> result<> {
    for (std::size_t i = 0; i < in.size() / block_size; ++i) {
      auto const r1 = command(24, address(lba + static_cast<std::uint32_t>(i)), t);
      if (not r1 or *r1 != 0) {
        return end(std::unexpected(r1 ? Error::bus : r1.error()));
      }
      auto const blk = in.subspan(i * block_size, block_size);
      std::array<std::uint8_t, 2> const start{0xFF, 0xFE}; // a gap byte, the data token
      std::array<std::uint8_t, 2> const crc{0xFF, 0xFF};
      auto r = Spi{}.write(start, t);
      if (r) {
        r = Spi{}.write({reinterpret_cast<std::uint8_t const *>(blk.data()), block_size}, t);
      }
      if (r) {
        r = Spi{}.write(crc, t);
      }
      std::array<std::uint8_t, 1> resp{};
      if (r) {
        r = Spi{}.read(resp, t);
      }
      if (r and (resp[0] & 0x1FU) != 0x05U) { // data accepted
        r = std::unexpected((resp[0] & 0x1FU) == 0x0BU ? Error::crc : Error::bus);
      }
      if (r) {
        r = wait_ready(t); // programming: MISO low until done
      }
      if (auto e = end(r); not e) {
        return e;
      }
    }
    return {};
  }

  /// Blocks from a CSD: v2 C_SIZE (bits 69:48), v1 C_SIZE, C_SIZE_MULT and READ_BL_LEN.
  static constexpr auto capacity(std::array<std::uint8_t, 16> const &c) -> std::uint32_t {
    if ((c[0] >> 6U) == 1U) {
      std::uint32_t const c_size = (std::uint32_t{c[7]} & 0x3FU) << 16U |
                                   std::uint32_t{c[8]} << 8U | c[9];
      return (c_size + 1U) * 1024U;
    }
    std::uint32_t const read_bl_len = c[5] & 0xFU;
    std::uint32_t const c_size = (std::uint32_t{c[6]} & 0x3U) << 10U | std::uint32_t{c[7]} << 2U |
                                 std::uint32_t{c[8]} >> 6U;
    std::uint32_t const mult = (std::uint32_t{c[9]} & 0x3U) << 1U | std::uint32_t{c[10]} >> 7U;
    return ((c_size + 1U) << (mult + 2U)) << read_bl_len >> 9U;
  }

private:
  static constexpr std::uint8_t idle = 0x01, illegal = 0x04;

  static auto address(std::uint32_t lba) -> std::uint32_t {
    return block_addressed ? lba : lba * block_size;
  }

  /// CS low, the command frame, then R1 within 8 bytes. CS stays low.
  static auto command(std::uint8_t cmd, std::uint32_t arg, milliseconds t) -> result<std::uint8_t> {
    Cs.write(false);
    // CRC only matters for CMD0 and CMD8 before CRC checking is off.
    std::uint8_t const crc = cmd == 0 ? 0x95 : cmd == 8 ? 0x87 : 0x01;
    std::array<std::uint8_t, 7> const f{0xFF,
                                        static_cast<std::uint8_t>(0x40U | cmd),
                                        static_cast<std::uint8_t>(arg >> 24U),
                                        static_cast<std::uint8_t>(arg >> 16U),
                                        static_cast<std::uint8_t>(arg >> 8U),
                                        static_cast<std::uint8_t>(arg),
                                        crc};
    if (auto r = Spi{}.write(f, t); not r) {
      return std::unexpected(r.error());
    }
    for (int i = 0; i < 8; ++i) {
      std::array<std::uint8_t, 1> b{};
      if (auto r = Spi{}.read(b, t); not r) {
        return std::unexpected(r.error());
      }
      if ((b[0] & 0x80U) == 0) {
        return b[0];
      }
    }
    return std::unexpected(Error::timeout);
  }

  /// A data block: wait for the 0xFE token, the bytes, then the 2 CRC bytes.
  static auto data_in(std::span<std::uint8_t> out, milliseconds t) -> result<> {
    auto const expired = Clock{}.deadline(t);
    std::array<std::uint8_t, 1> b{};
    do {
      if (auto r = Spi{}.read(b, t); not r) {
        return r;
      }
      if (b[0] != 0xFF and b[0] != 0xFE) {
        return std::unexpected(Error::bus); // a data error token
      }
      if (b[0] == 0xFF and expired()) {
        return std::unexpected(Error::timeout);
      }
    } while (b[0] != 0xFE);
    std::array<std::uint8_t, 2> crc{};
    if (auto r = Spi{}.read(out, t); not r) {
      return r;
    }
    return Spi{}.read(crc, t);
  }

  static auto wait_ready(milliseconds t) -> result<> {
    auto const expired = Clock{}.deadline(t);
    std::array<std::uint8_t, 1> b{};
    while (true) {
      if (auto r = Spi{}.read(b, t); not r) {
        return r;
      }
      if (b[0] == 0xFF) {
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// CS high and one more byte of clocks, so the card lets go of MISO.
  static auto end(result<> r) -> result<> {
    Cs.write(true);
    std::array<std::uint8_t, 1> const ff{0xFF};
    static_cast<void>(Spi{}.write(ff, milliseconds{}));
    return r;
  }
};

/// @}
} // namespace erworks::hal::device
