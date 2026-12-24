#pragma once

/// @defgroup ws2812 WS2812 LEDs
/// WS2812B / SK6812 addressable LEDs on SPI MOSI: a hal::led_strip of up to N
/// LEDs. Each data bit is four SPI bits, 1000 for 0 and 1110 for 1, so at
/// 2.5 to 3.5 MHz SCK (3.2 MHz: 312 ns a bit) the high times are 312 ns and
/// 937 ns, inside the WS2812B's 220-380 / 580-1000 ns windows. G, R, B, most
/// significant bit first; 24 zero bytes after the last LED (60 us low) latch.
///
/// @code
/// using strip = hal::device::ws2812<bus, 8>; // bus: a hal::spi at 3.2 MHz
/// std::array<hal::rgb888, 8> leds{};  leds[0] = {255, 0, 0};
/// strip{}.write(leds);   // leds must live until it completes
/// @endcode
///
/// The whole strip is encoded into one buffer and sent in one write: a pause
/// in the middle of the data longer than a few microseconds can read as a
/// latch. Use an SPI with a DMA write (no gaps between bytes).
/// shortcut: 12 bytes of RAM a LED plus the latch; encode on the fly in a
/// DMA interrupt when strips get long.
#include <hal/device/detail/bus.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/led.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>

#include <async/concepts.hpp>
#include <async/let_value.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup ws2812
/// @{

/// A strip of LEDs: a hal::led_strip.
/// @tparam Spi the bus, 2.5 to 3.5 MHz.
/// @tparam N the most LEDs.
template <spi_driver Spi, std::size_t N>
struct ws2812 {
  static constexpr std::size_t latch = 24; ///< zero bytes after the data

  /// The colours, first LED first; more than N is Error::bus.
  static auto write(std::span<rgb888 const> leds) -> async::sender auto {
    return check(leds.size() <= N, Error::bus) | async::let_value([leds] {
             return detail::bus<Spi>.write(encode(leds));
           });
  }

private:
  static inline std::array<std::byte, 12 * N + latch> buffer{};

  /// The strip's bytes, latch included, in buffer.
  static auto encode(std::span<rgb888 const> leds)
    -> std::span<std::byte const> {
    std::size_t n = 0;
    for (auto const &c : leds) {
      for (std::uint8_t const b : {c.g, c.r, c.b}) {
        for (unsigned i = 0; i < 8; i += 2) { // two data bits an SPI byte
          buffer[n++] = static_cast<std::byte>(code(b >> (7 - i)) << 4U |
                                               code(b >> (6 - i)));
        }
      }
    }
    std::ranges::fill(std::span{buffer}.subspan(n, latch), std::byte{});
    return std::span{buffer}.first(n + latch);
  }

  static constexpr auto code(unsigned bit) -> std::uint8_t {
    return (bit & 1U) != 0 ? 0b1110 : 0b1000;
  }
};

/// @}
} // namespace erworks::hal::device
