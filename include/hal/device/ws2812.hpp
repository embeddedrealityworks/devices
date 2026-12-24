#pragma once

/// @defgroup ws2812 WS2812 LEDs
/// WS2812B / SK6812 addressable LEDs on SPI MOSI: a hal::led_strip of up to N
/// LEDs. Each data bit is four SPI bits, 1000 for 0 and 1110 for 1, so at
/// 2.5 to 3.5 MHz SCK (3.2 MHz: 312 ns a bit) the high times are 312 ns and
/// 937 ns, inside the WS2812B's 220-380 / 580-1000 ns windows. G, R, B, most
/// significant bit first; 24 zero bytes after the last LED (60 us low) latch.
///
/// @code
/// using strip = hal::device::ws2812<hal::spi<mcu::spi2, {.max_speed = 3'200'000 * Hz},
///                                            hal::dma<mcu::dma1, 4, 0>>, 8>;
/// std::array<hal::rgb888, 8> leds{};  leds[0] = {255, 0, 0};
/// strip{}.write(leds, 10 * ms);
/// @endcode
///
/// The whole strip is encoded into one buffer and sent in one write: a pause
/// in the middle of the data longer than a few microseconds can read as a
/// latch. Use an SPI with a DMA write (no gaps between bytes).
/// shortcut: 12 bytes of RAM a LED plus the latch; encode on the fly in a
/// DMA interrupt when strips get long.
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/led.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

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
template <spi_bus Spi, std::size_t N>
struct ws2812 {
  static constexpr std::size_t latch = 24; ///< zero bytes after the data

  /// The colours, first LED first; more than N is Error::bus.
  static auto write(std::span<rgb888 const> leds, milliseconds t) -> result<> {
    if (leds.size() > N) {
      return std::unexpected(Error::bus);
    }
    std::size_t n = 0;
    for (auto const &c : leds) {
      for (std::uint8_t const b : {c.g, c.r, c.b}) {
        for (unsigned i = 0; i < 8; i += 2) { // two data bits an SPI byte
          buffer[n++] = static_cast<std::uint8_t>(code(b >> (7 - i)) << 4U | code(b >> (6 - i)));
        }
      }
    }
    for (std::size_t i = 0; i < latch; ++i) {
      buffer[n++] = 0;
    }
    return Spi{}.write(std::span{buffer}.first(n), t);
  }

private:
  static inline std::array<std::uint8_t, 12 * N + latch> buffer{};

  static constexpr auto code(unsigned bit) -> std::uint8_t { return (bit & 1U) != 0 ? 0b1110 : 0b1000; }
};

/// @}
} // namespace erworks::hal::device
