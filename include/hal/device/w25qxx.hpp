#pragma once

/// @defgroup w25qxx W25Qxx flash
/// Winbond W25Qxx SPI NOR flash (and the compatible GD25Q, MX25L, IS25LP)
/// up to 16 MB (3-byte addresses), SPI mode 0 or 3: a hal::flash_memory with
/// 4 KB sectors and 256-byte pages, so fwupdate or a settings store runs on it.
///
/// @code
/// using nor = hal::device::w25qxx<hal::spi<mcu::spi2, {.max_speed = 20'000'000 * Hz}>,
///                                 cs, hal::clock, 8 * 1024>;     // W25Q64: 8 MB
/// auto id = nor::jedec_id(10 * ms);                               // 0xEF4017
/// nor::erase(0, 500 * ms);                                        // 45 ms typical
/// nor::program(0, bytes, 10 * ms);                                // any length
/// @endcode
///
/// Timeouts are per erase, and per page for program().
#include <hal/error.hpp>
#include <hal/flash.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup w25qxx
/// @{

/// A W25Qxx flash: a hal::flash_memory.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
/// @tparam Clock times the waits.
/// @tparam Kb the chip's size in KB.
template <spi_bus Spi, auto Cs, monotonic_clock Clock, std::uint32_t Kb>
struct w25qxx {
  static_assert(Kb <= 16 * 1024, "w25qxx: over 16 MB needs 4-byte addresses, not implemented");
  static constexpr std::uint32_t size         = Kb * 1024U;
  static constexpr std::uint32_t program_size = 1;
  static constexpr std::uint32_t sector       = 4096;
  static constexpr std::uint32_t page         = 256;

  static constexpr std::uint8_t write_enable = 0x06, read_status = 0x05, read_data = 0x03,
                                page_program = 0x02, sector_erase = 0x20, jedec = 0x9F;

  /// The 4 KB sector holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block { return {addr / sector * sector, sector}; }

  /// Manufacturer, memory type, capacity: 0xEF4017 for a W25Q64.
  static auto jedec_id(milliseconds t) -> result<std::uint32_t> {
    std::array<std::uint8_t, 3> id{};
    if (auto r = frame({jedec}, {}, id, t); not r) {
      return std::unexpected(r.error());
    }
    return std::uint32_t{id[0]} << 16U | std::uint32_t{id[1]} << 8U | id[2];
  }

  /// The 4 KB sector holding addr; t covers the wait.
  static auto erase(std::uint32_t addr, milliseconds t) -> result<> {
    if (addr >= size) {
      return std::unexpected(Error::denied);
    }
    return write_op(sector_erase, addr, {}, t);
  }

  /// Into erased flash, split at page boundaries (a page program wraps inside its page).
  static auto program(std::uint32_t addr, std::span<std::byte const> in, milliseconds t)
    -> result<> {
    if (addr > size or in.size() > size - addr) {
      return std::unexpected(Error::denied);
    }
    while (not in.empty()) {
      auto const n = std::min<std::size_t>(page - addr % page, in.size());
      if (auto r = write_op(page_program, addr, in.first(n), t); not r) {
        return r;
      }
      addr += static_cast<std::uint32_t>(n);
      in = in.subspan(n);
    }
    return {};
  }

  /// Any length, from any address.
  static auto read(std::uint32_t addr, std::span<std::byte> out, milliseconds t) -> result<> {
    if (addr > size or out.size() > size - addr) {
      return std::unexpected(Error::denied);
    }
    return frame(cmd_addr(read_data, addr), {}, as_u8(out), t);
  }

private:
  static auto as_u8(std::span<std::byte> b) -> std::span<std::uint8_t> {
    return {reinterpret_cast<std::uint8_t *>(b.data()), b.size()};
  }
  static auto cmd_addr(std::uint8_t c, std::uint32_t a) -> std::array<std::uint8_t, 4> {
    return {c, static_cast<std::uint8_t>(a >> 16U), static_cast<std::uint8_t>(a >> 8U),
            static_cast<std::uint8_t>(a)};
  }

  /// One command with CS low: the command bytes, data out, then data in.
  template <std::size_t N>
  static auto frame(std::array<std::uint8_t, N> const &cmd, std::span<std::byte const> out,
                    std::span<std::uint8_t> in, milliseconds t) -> result<> {
    Cs.write(false);
    auto r = Spi{}.write(cmd, t);
    if (r and not out.empty()) {
      r = Spi{}.write(std::span{reinterpret_cast<std::uint8_t const *>(out.data()), out.size()}, t);
    }
    if (r and not in.empty()) {
      r = Spi{}.read(in, t);
    }
    Cs.write(true);
    return r;
  }
  static auto frame(std::initializer_list<std::uint8_t> c, std::span<std::byte const> out,
                    std::span<std::uint8_t> in, milliseconds t) -> result<> {
    std::array<std::uint8_t, 1> cmd{*c.begin()};
    return frame(cmd, out, in, t);
  }

  /// Write enable, the operation, then WIP polled until clear.
  static auto write_op(std::uint8_t c, std::uint32_t addr, std::span<std::byte const> data,
                       milliseconds t) -> result<> {
    if (auto r = frame({write_enable}, {}, {}, t); not r) {
      return r;
    }
    if (auto r = frame(cmd_addr(c, addr), data, {}, t); not r) {
      return r;
    }
    auto const expired = Clock{}.deadline(t);
    while (true) {
      std::array<std::uint8_t, 1> sr{};
      if (auto r = frame({read_status}, {}, sr, t); not r) {
        return r;
      }
      if ((sr[0] & 1U) == 0U) { // WIP
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::device
