#pragma once

/// @defgroup at24cxx AT24Cxx EEPROM
/// 24Cxx I2C EEPROM (AT24C, M24C, CAT24C and the like), 24C01 to 24CM02: a
/// hal::flash_memory with one-page "erase blocks", so a settings store or a
/// small fwupdate stage runs on it.
///
/// @code
/// using eeprom = hal::device::at24cxx<hal::i2c<mcu::i2c1>, hal::clock, 32 * 1024, 64>; // 24C256
/// eeprom::program(0, bytes, 10 * ms);  // any length, split at pages
/// eeprom::read(0, out, 10 * ms);
/// @endcode
///
/// Up to 2 KB (24C16) the address is one byte and the bits above it go in the
/// device address; from 4 KB two bytes, and above 64 KB (24C1024, 24CM02) the
/// bits above those go in the device address. EEPROM needs no erase, but a
/// store expects erased bytes to read 0xFF, so erase() writes 0xFF over the
/// page. Each page write takes up to 5 ms: the chip NAKs until done, and
/// program() and erase() poll for the ACK. Timeouts are per page.
#include <hal/error.hpp>
#include <hal/flash.hpp>
#include <hal/i2c.hpp>
#include <hal/time.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup at24cxx
/// @{

/// A 24Cxx EEPROM: a hal::flash_memory.
/// @tparam I2c the bus.
/// @tparam Clock times the ACK polling.
/// @tparam Bytes the chip's size.
/// @tparam Page its page size, from the datasheet.
/// @tparam Address the device address, 0x50 with the address pins low.
template <i2c_bus I2c, monotonic_clock Clock, std::uint32_t Bytes, std::uint32_t Page,
          std::uint8_t Address = 0x50>
struct at24cxx {
  static_assert(Bytes >= 128 and Bytes <= 256 * 1024, "at24cxx: 24C01 to 24CM02");
  static_assert(Page > 0 and Page <= 256 and Bytes % Page == 0, "at24cxx: page size from the datasheet");
  static constexpr std::uint32_t size         = Bytes;
  static constexpr std::uint32_t program_size = 1;
  static constexpr std::size_t   addr_bytes   = Bytes > 2048 ? 2 : 1;
  static constexpr std::uint32_t window       = addr_bytes == 2 ? 0x1'0000U : 0x100U; ///< per device address

  /// The page holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block { return {addr / Page * Page, Page}; }

  /// 0xFF over the page holding addr.
  static auto erase(std::uint32_t addr, milliseconds t) -> result<> {
    if (addr >= size) {
      return std::unexpected(Error::denied);
    }
    std::array<std::byte, Page> ff{};
    ff.fill(std::byte{0xFF});
    return program(addr / Page * Page, ff, t);
  }

  /// Any bytes anywhere, split at page boundaries (a page write wraps inside its page).
  static auto program(std::uint32_t addr, std::span<std::byte const> in, milliseconds t)
    -> result<> {
    if (addr > size or in.size() > size - addr) {
      return std::unexpected(Error::denied);
    }
    while (not in.empty()) {
      auto const n = std::min<std::size_t>(Page - addr % Page, in.size());
      std::array<std::uint8_t, addr_bytes + Page> tx{};
      auto const head = address(addr, tx);
      std::ranges::transform(in.first(n), tx.begin() + addr_bytes,
                             [](std::byte b) { return std::to_integer<std::uint8_t>(b); });
      if (auto r = I2c{}.write(head, std::span{tx}.first(addr_bytes + n), t); not r) {
        return r;
      }
      if (auto r = wait_ready(head, t); not r) {
        return r;
      }
      addr += static_cast<std::uint32_t>(n);
      in = in.subspan(n);
    }
    return {};
  }

  /// Sequential reads, split where the device address changes.
  static auto read(std::uint32_t addr, std::span<std::byte> out, milliseconds t) -> result<> {
    if (addr > size or out.size() > size - addr) {
      return std::unexpected(Error::denied);
    }
    while (not out.empty()) {
      auto const n = std::min<std::size_t>(window - addr % window, out.size());
      std::array<std::uint8_t, addr_bytes> a{};
      auto const head = address(addr, a);
      if (auto r = I2c{}.write_read(head, a, {reinterpret_cast<std::uint8_t *>(out.data()), n}, t);
          not r) {
        return r;
      }
      addr += static_cast<std::uint32_t>(n);
      out = out.subspan(n);
    }
    return {};
  }

private:
  // The address bytes into the front of b; returns the device address.
  static auto address(std::uint32_t addr, std::span<std::uint8_t> b) -> std::uint8_t {
    if constexpr (addr_bytes == 2) {
      b[0] = static_cast<std::uint8_t>(addr >> 8U);
      b[1] = static_cast<std::uint8_t>(addr);
    } else {
      b[0] = static_cast<std::uint8_t>(addr);
    }
    return static_cast<std::uint8_t>(Address | addr / window);
  }

  /// ACK polling: the chip ignores its address until the write cycle ends.
  static auto wait_ready(std::uint8_t dev, milliseconds t) -> result<> {
    auto const expired = Clock{}.deadline(t);
    while (true) {
      auto const r = I2c{}.probe(dev, t);
      if (r or r.error() != Error::nack) {
        return r;
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::device
