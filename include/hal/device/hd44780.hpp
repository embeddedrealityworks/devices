#pragma once

/// @defgroup hd44780 HD44780 character LCD
/// HD44780 character LCD behind a PCF8574 (@ref pcf8574) backpack (address
/// 0x27, or 0x3F on PCF8574A boards), 4-bit mode: a hal::text_display.
///
/// @code
/// // 20x4 at 0x27 (just <bus>: 16x2), bus: a hal::i2c
/// using lcd = hal::device::hd44780<bus, 0x27, 20, 4>;
/// lcd::init() | async::seq(lcd::cursor(0, 3)) |
///   async::seq(lcd::write("hello"));
/// @endcode
///
/// The backpack's port: P0 RS, P1 RW (kept low), P2 EN, P3 backlight, P4-P7
/// D4-D7. Each nibble is one I2C write of three port bytes: EN low, high, low,
/// as RS has to be there 60 ns before EN rises. An I2C byte (90 us at 100 kHz)
/// outlasts both the EN pulse (450 ns) and a command (37 us), so only clear and
/// the power-on steps wait.
#include <hal/device/detail/bus.hpp>
#include <hal/device/pcf8574.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/sender.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace erworks::hal::device {
/// @addtogroup hd44780
/// @{

/// A character LCD: a hal::text_display.
/// @tparam I2c the bus.
/// @tparam Address the backpack's: 0x27, or 0x3F with a PCF8574A.
/// @tparam Columns characters a row.
/// @tparam Rows the rows.
template <i2c_driver   I2c,
          std::uint8_t Address = 0x27,
          std::uint8_t Columns = 16,
          std::uint8_t Rows    = 2>
struct hd44780 {
  static_assert(Rows >= 1 and Rows <= 4 and Columns <= 40,
                "hd44780: 1 to 4 rows, up to 40 columns");
  static constexpr std::uint8_t columns = Columns;
  static constexpr std::uint8_t rows    = Rows;

  /// The datasheet's 4-bit initialisation by instruction (figure 24), then
  /// two lines, display on without cursor, cleared, left to right.
  static auto init() -> async::sender auto {
    using namespace units;
    constexpr std::array<milliseconds, 3> waits{5 * ms, 1 * ms, 1 * ms};
    constexpr std::array settings{two_lines, display_on, left_to_right};
    return delay(50 * ms) | // after VCC rises
           async::seq(detail::for_each(waits,
                                       [](milliseconds wait) {
                                         return nibble(0x3, false) |
                                                async::seq(delay(wait));
                                       })) |
           async::seq(nibble(0x2, false)) | // 4-bit from here
           async::seq(detail::for_each(settings,
                                       [](std::uint8_t c) {
                                         return byte(c, false);
                                       })) |
           async::seq(clear());
  }

  /// Blank, cursor home.
  static auto clear() -> async::sender auto {
    using namespace units;
    return byte(0x01, false) | async::seq(delay(2 * ms)); // 1.52 ms
  }

  /// Where the next write starts; past the edge is Error::bus.
  static auto cursor(std::uint8_t col, std::uint8_t row) -> async::sender auto {
    return check(col < Columns and row < Rows, Error::bus) |
           async::let_value([col, row] {
             // Rows 2 and 3 continue rows 0 and 1 in DDRAM.
             constexpr std::array<std::uint8_t, 4> start{0x00, 0x40, Columns,
                                                         0x40 + Columns};
             return byte(static_cast<std::uint8_t>(0x80 | (start[row] + col)),
                         false);
           });
  }

  /// Characters from the cursor on; past the end of a row they do not go to
  /// the next one (20x4: row 0 goes on in row 2). (The module's ROM: ASCII 0x20
  /// to 0x7D.) s must live until it completes.
  static auto write(std::string_view s) -> async::sender auto {
    return repeat_while(
      s,
      [](std::string_view left) {
        return not left.empty();
      },
      [](std::string_view &left) {
        auto const c = static_cast<std::uint8_t>(left.front());
        left.remove_prefix(1);
        return byte(c, true);
      });
  }

private:
  static constexpr std::uint8_t rs = 0x01, en = 0x04, backlight = 0x08;
  static constexpr std::uint8_t two_lines = 0x28, display_on = 0x0C,
                                left_to_right = 0x06;

  static auto nibble(std::uint8_t n, bool data) -> async::sender auto {
    auto const port = n << 4U | backlight | (data ? rs : 0U);
    return pcf8574<I2c, Address>::write(port, port | en,
                                        port); // falling EN latches
  }

  static auto byte(std::uint8_t b, bool data) -> async::sender auto {
    return nibble(b >> 4U, data) | async::seq(nibble(b & 0xFU, data));
  }
};

/// @}
} // namespace erworks::hal::device
