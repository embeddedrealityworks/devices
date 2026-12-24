#pragma once

/// @defgroup at24cxx AT24Cxx EEPROM
/// 24Cxx I2C EEPROM (AT24C, M24C, CAT24C and the like), 24C01 to 24CM02: a
/// hal::flash_memory with one-page "erase blocks", so a settings store or a
/// small fwupdate stage runs on it.
///
/// @code
/// // 24C256, bus: a hal::i2c
/// using eeprom = hal::device::at24cxx<bus, 32 * 1024, 64>;
/// eeprom::program(0, bytes); // any length, split at pages
/// eeprom::read(0, out);
/// @endcode
///
/// Up to 2 KB (24C16) the address is one byte and the bits above it go in the
/// device address; from 4 KB two bytes, and above 64 KB (24C1024, 24CM02) the
/// bits above those go in the device address. EEPROM needs no erase, but a
/// store expects erased bytes to read 0xFF, so erase() writes 0xFF over the
/// page. Each page write takes up to 5 ms: the chip NAKs until done, and
/// program() and erase() poll for the ACK.
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/flash.hpp>
#include <hal/i2c.hpp>
#include <hal/sender.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/let_error.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>

namespace erworks::hal::device {
/// @addtogroup at24cxx
/// @{

/// A 24Cxx EEPROM: a hal::flash_memory.
/// @tparam I2c the bus.
/// @tparam Bytes the chip's size.
/// @tparam Page its page size, from the datasheet.
/// @tparam Address the device address, 0x50 with the address pins low.
template <i2c_driver    I2c,
          std::uint32_t Bytes,
          std::uint32_t Page,
          std::uint8_t  Address = 0x50>
struct at24cxx {
  static_assert(Bytes >= 128 and Bytes <= 256 * 1024,
                "at24cxx: 24C01 to 24CM02");
  static_assert(Page > 0 and Page <= 256 and Bytes % Page == 0,
                "at24cxx: page size from the datasheet");
  static constexpr std::uint32_t size         = Bytes;
  static constexpr std::uint32_t program_size = 1;
  static constexpr std::size_t   addr_bytes   = Bytes > 2048 ? 2 : 1;
  static constexpr std::uint32_t window =
    addr_bytes == 2 ? 0x10000U : 0x100U; ///< per device address

  /// The page holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / Page * Page, Page};
  }

  /// 0xFF over the page holding addr.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return check(addr < size, Error::denied) | async::let_value([addr] {
             page_write w{};
             w.device = address(addr / Page * Page, w.bytes);
             w.length = w.bytes.size();
             std::ranges::fill(std::span{w.bytes}.subspan(addr_bytes),
                               std::byte{0xFF});
             return write_page(w);
           });
  }

  /// Any bytes anywhere, split at page boundaries (a page write wraps inside
  /// its page).
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    using state = chunk<std::byte const>;
    return check(addr <= size and in.size() <= size - addr, Error::denied) |
           async::let_value([=] {
             return repeat_while(state{addr, in}, has_more, [](state &s) {
               page_write w{};
               w.device        = address(s.addr, w.bytes);
               auto const data = s.take(Page);
               w.length        = addr_bytes + data.size();
               std::ranges::copy(data, w.bytes.begin() + addr_bytes);
               return write_page(w);
             });
           });
  }

  /// Sequential reads, split where the device address changes.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    using state = chunk<std::byte>;
    return check(addr <= size and out.size() <= size - addr, Error::denied) |
           async::let_value([=] {
             return repeat_while(state{addr, out}, has_more, [](state &s) {
               std::array<std::byte, addr_bytes> a{};
               auto const                        device = address(s.addr, a);
               auto const                        rx     = s.take(window);
               return async::just(a) |
                      async::let_value([device, rx](auto const &tx) {
                        return detail::bus<I2c>.write_read(device, tx, rx);
                      });
             });
           });
  }

private:
  /// What is left to transfer.
  template <typename Byte>
  struct chunk {
    std::uint32_t   addr;
    std::span<Byte> left;

    /// The bytes up to the next multiple of boundary, and moves past them.
    auto take(std::uint32_t boundary) -> std::span<Byte> {
      auto const n =
        std::min<std::size_t>(boundary - addr % boundary, left.size());
      auto const taken  = left.first(n);
      addr             += static_cast<std::uint32_t>(n);
      left              = left.subspan(n);
      return taken;
    }
  };

  static constexpr auto has_more = [](auto const &c) {
    return not c.left.empty();
  };

  /// One page write: the address bytes, then the data.
  struct page_write {
    std::array<std::byte, addr_bytes + Page> bytes;
    std::size_t                              length;
    std::uint8_t                             device;
  };

  // The address bytes into the front of b; returns the device address.
  static auto address(std::uint32_t addr, std::span<std::byte> b)
    -> std::uint8_t {
    if constexpr (addr_bytes == 2) {
      std::ranges::copy(detail::to_bytes(addr >> 8U, addr), b.begin());
    } else {
      b[0] = static_cast<std::byte>(addr);
    }
    return static_cast<std::uint8_t>(Address | addr / window);
  }

  static auto write_page(page_write const &page) -> async::sender auto {
    return async::just(page) | async::let_value([](page_write const &w) {
             return detail::bus<I2c>.write(w.device,
                                           std::span{w.bytes}.first(w.length)) |
                    async::seq(
                      poll_until(acknowledges(w.device), std::identity{}));
           });
  }

  /// Completes with whether the chip answers: it ignores its address until the
  /// write cycle ends. Any other error is passed on.
  static auto acknowledges(std::uint8_t device) -> async::sender auto {
    return detail::bus<I2c>.probe(device) | async::then([] {
             return true;
           }) |
           async::let_error([](Error e) {
             return check(e == Error::nack, e) | async::then([] {
                      return false;
                    });
           });
  }
};

/// @}
} // namespace erworks::hal::device
