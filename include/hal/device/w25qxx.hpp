#pragma once

/// @defgroup w25qxx W25Qxx flash
/// Winbond W25Qxx SPI NOR flash (and the compatible GD25Q, MX25L, IS25LP)
/// up to 16 MB (3-byte addresses), SPI mode 0 or 3: a hal::flash_memory with
/// 4 KB sectors and 256-byte pages, so fwupdate or a settings store runs on it.
///
/// @code
/// // W25Q64: 8 MB, bus: a hal::spi
/// using nor = hal::device::w25qxx<bus, cs, 8 * 1024>;
/// // completes with 0xEF4017
/// nor::jedec_id();
/// nor::erase(0) | hal::timeout_after(500 * ms); // 45 ms typical
/// nor::program(0, bytes);                       // any length
/// @endcode
///
/// A stopped or timed-out erase or program goes on inside the chip: wait for it
/// to end before the next command.
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/flash.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>

#include <async/concepts.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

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
/// @tparam Kb the chip's size in KB.
template <spi_driver Spi, auto Cs, std::uint32_t Kb>
struct w25qxx {
  static_assert(Kb <= 16 * 1024,
                "w25qxx: over 16 MB needs 4-byte addresses, not implemented");
  static constexpr std::uint32_t size         = Kb * 1024U;
  static constexpr std::uint32_t program_size = 1;
  static constexpr std::uint32_t sector       = 4096;
  static constexpr std::uint32_t page         = 256;

  static constexpr std::uint8_t write_enable = 0x06, read_status = 0x05,
                                read_data = 0x03, page_program = 0x02,
                                sector_erase = 0x20, jedec = 0x9F;

  /// The 4 KB sector holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / sector * sector, sector};
  }

  /// Manufacturer, memory type, capacity: completes with 0xEF4017 for a W25Q64.
  static auto jedec_id() -> async::sender auto {
    return detail::spi_read<Spi, Cs, 3>(detail::to_bytes(jedec)) |
           async::then([](auto const &id) {
             return std::to_integer<std::uint32_t>(id[0]) << 16U |
                    std::to_integer<std::uint32_t>(id[1]) << 8U |
                    std::to_integer<std::uint32_t>(id[2]);
           });
  }

  /// Erases the 4 KB sector holding addr.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return check(addr < size, Error::denied) | async::let_value([addr] {
             return start_write(sector_erase, addr, {}) |
                    async::seq(poll_until(status(), is_idle));
           });
  }

  /// Into erased flash, split at page boundaries (a page program wraps inside
  /// its page).
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return check(addr <= size and in.size() <= size - addr, Error::denied) |
           async::let_value([=] {
             return repeat_while(
               chunk{addr, in},
               [](chunk const &c) {
                 return not c.left.empty();
               },
               [](chunk &c) {
                 return program_page(c);
               });
           });
  }

  /// Any length, from any address.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return check(addr <= size and out.size() <= size - addr, Error::denied) |
           async::let_value([=] {
             return detail::spi_frame<Spi, Cs>(command(read_data, addr), {},
                                               out);
           });
  }

private:
  struct chunk {
    std::uint32_t              addr;
    std::span<std::byte const> left;
  };

  static constexpr auto is_idle = [](std::byte status) {
    constexpr std::byte write_in_progress{0x01};
    return (status & write_in_progress) == std::byte{};
  };

  static auto command(std::uint8_t c, std::uint32_t a) {
    return detail::to_bytes(c, a >> 16U, a >> 8U, a);
  }

  static auto status() -> async::sender auto {
    return detail::spi_read<Spi, Cs, 1>(detail::to_bytes(read_status)) |
           async::then([](auto const &r) {
             return r.front();
           });
  }

  /// Write enable, then the operation; the chip is busy after it.
  static auto start_write(std::uint8_t               c,
                          std::uint32_t              addr,
                          std::span<std::byte const> data) -> async::sender
    auto {
    return detail::spi_frame<Spi, Cs>(detail::to_bytes(write_enable)) |
           async::seq(detail::spi_frame<Spi, Cs>(command(c, addr), data));
  }

  /// Programs c up to the end of its page and moves c past it.
  static auto program_page(chunk &c) -> async::sender auto {
    auto const at = c.addr;
    auto const in =
      c.left.first(std::min<std::size_t>(page - at % page, c.left.size()));
    c = {at + static_cast<std::uint32_t>(in.size()), c.left.subspan(in.size())};
    // No pause between the polls: a page takes under a millisecond.
    return start_write(page_program, at, in) |
           async::seq(detail::poll_tightly(status(), is_idle));
  }
};

/// @}
} // namespace erworks::hal::device
