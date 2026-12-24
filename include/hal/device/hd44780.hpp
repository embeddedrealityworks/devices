#pragma once

/// @defgroup hd44780 HD44780 character LCD
/// HD44780 character LCD behind a PCF8574 I2C backpack (address 0x27, or 0x3F
/// on PCF8574A boards), 4-bit mode: a hal::text_display.
///
/// @code
/// using lcd = hal::device::hd44780<hal::i2c<mcu::i2c1>, hal::clock>;  // 16x2 at 0x27
/// lcd::init(10 * ms);
/// lcd::cursor(0, 1, 10 * ms);  lcd::write("hello", 10 * ms);
/// @endcode
///
/// The backpack's port: P0 RS, P1 RW (kept low), P2 EN, P3 backlight, P4-P7
/// D4-D7. Each nibble is one I2C write of two port bytes, EN high then low;
/// an I2C byte (90 us at 100 kHz) outlasts both the EN pulse (450 ns) and a
/// command (37 us), so only clear and the power-on steps wait.
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/time.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace erworks::hal::device {
/// @addtogroup hd44780
/// @{

/// A character LCD: a hal::text_display.
/// @tparam I2c the bus.
/// @tparam Clock times the waits.
/// @tparam Address the backpack's: 0x27, or 0x3F with a PCF8574A.
/// @tparam Columns characters a row.
/// @tparam Rows the rows.
template <i2c_bus I2c, monotonic_clock Clock, std::uint8_t Address = 0x27, std::uint8_t Columns = 16,
          std::uint8_t Rows = 2>
struct hd44780 {
  static_assert(Rows >= 1 and Rows <= 4 and Columns <= 40, "hd44780: 1 to 4 rows, up to 40 columns");
  static constexpr std::uint8_t columns = Columns;
  static constexpr std::uint8_t rows    = Rows;

  /// The datasheet's 4-bit initialisation by instruction (figure 24), then
  /// two lines, display on without cursor, cleared, left to right.
  static auto init(milliseconds t) -> result<> {
    using namespace mp_units::si::unit_symbols;
    Clock{}.delay(50 * ms); // after VCC rises
    for (auto const wait : {5 * ms, 1 * ms, 1 * ms}) {
      if (auto r = nibble(0x3, false, t); not r) {
        return r;
      }
      Clock{}.delay(wait);
    }
    if (auto r = nibble(0x2, false, t); not r) { // 4-bit from here
      return r;
    }
    for (std::uint8_t const c : {std::uint8_t{0x28}, std::uint8_t{0x0C}, std::uint8_t{0x06}}) {
      if (auto r = byte(c, false, t); not r) {
        return r;
      }
    }
    return clear(t);
  }

  /// Blank, cursor home.
  static auto clear(milliseconds t) -> result<> {
    using namespace mp_units::si::unit_symbols;
    auto const r = byte(0x01, false, t);
    Clock{}.delay(2 * ms); // 1.52 ms
    return r;
  }

  /// Where the next write starts; past the edge is Error::bus.
  static auto cursor(std::uint8_t col, std::uint8_t row, milliseconds t) -> result<> {
    if (col >= Columns or row >= Rows) {
      return std::unexpected(Error::bus);
    }
    // Rows 2 and 3 continue rows 0 and 1 in DDRAM.
    constexpr std::array<std::uint8_t, 4> start{0x00, 0x40, Columns, 0x40 + Columns};
    return byte(static_cast<std::uint8_t>(0x80 | (start[row] + col)), false, t);
  }

  /// Characters from the cursor on (the module's ROM: ASCII 0x20 to 0x7D).
  static auto write(std::string_view s, milliseconds t) -> result<> {
    for (char const c : s) {
      if (auto r = byte(static_cast<std::uint8_t>(c), true, t); not r) {
        return r;
      }
    }
    return {};
  }

private:
  static constexpr std::uint8_t rs = 0x01, en = 0x04, backlight = 0x08;

  static auto nibble(std::uint8_t n, bool data, milliseconds t) -> result<> {
    auto const port = static_cast<std::uint8_t>(n << 4U | backlight | (data ? rs : 0U));
    std::array<std::uint8_t, 2> const tx{static_cast<std::uint8_t>(port | en), port}; // falling EN latches
    return I2c{}.write(Address, tx, t);
  }

  static auto byte(std::uint8_t b, bool data, milliseconds t) -> result<> {
    if (auto r = nibble(b >> 4U, data, t); not r) {
      return r;
    }
    return nibble(b & 0xFU, data, t);
  }
};

/// @}
} // namespace erworks::hal::device
