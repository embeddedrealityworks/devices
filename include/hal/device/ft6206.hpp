#pragma once

/// @defgroup ft6206 FT6206 touch
/// FocalTech FT6206 / FT6236 capacitive touch controller on I2C (0x38), as on
/// 2.8 inch TFT shields: a hal::touch_panel reporting the first touch point.
///
/// @code
/// using touch = hal::device::ft6206<hal::i2c<mcu::i2c1>>;
/// touch::init(10 * ms);                            // Error::absent: no FocalTech chip
/// if (auto p = touch::touch(10 * ms); p and *p) { (*p)->x ... }
/// @endcode
///
/// Coordinates are the panel's own (portrait on most shields); rotate in the
/// app to match the display. One read of TD_STATUS and P1_XH..P1_YL (0x02 to
/// 0x06) a call: the chip updates them about 60 times a second.
/// shortcut: the second touch point and gestures are left out.
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/time.hpp>

#include <array>
#include <cstdint>
#include <optional>

namespace erworks::hal::device {
/// @addtogroup ft6206
/// @{

/// An FT6206 or FT6236: a hal::touch_panel.
/// @tparam I2c the bus.
/// @tparam Address the device address.
template <i2c_bus I2c, std::uint8_t Address = 0x38>
struct ft6206 {
  /// Checks the vendor id (FocalTech 0x11).
  static auto init(milliseconds t) -> result<> {
    std::array<std::uint8_t, 1> const reg{vendor_id};
    std::array<std::uint8_t, 1>       id{};
    if (auto r = I2c{}.write_read(Address, reg, id, t); not r) {
      return r;
    }
    return id[0] == focaltech ? result<>{} : std::unexpected(Error::absent);
  }

  /// The first touch point, or none when nothing touches.
  static auto touch(milliseconds t) -> result<std::optional<point>> {
    std::array<std::uint8_t, 1> const reg{td_status};
    std::array<std::uint8_t, 5>       rx{};
    if (auto r = I2c{}.write_read(Address, reg, rx, t); not r) {
      return std::unexpected(r.error());
    }
    auto const n = rx[0] & 0x0FU; // 1 or 2 points; 0x0F after power-up
    if (n == 0 or n > 2) {
      return std::optional<point>{};
    }
    return std::optional{point{static_cast<std::int16_t>((rx[1] & 0x0FU) << 8U | rx[2]),
                               static_cast<std::int16_t>((rx[3] & 0x0FU) << 8U | rx[4])}};
  }

private:
  static constexpr std::uint8_t td_status = 0x02, vendor_id = 0xA8, focaltech = 0x11;
};

/// @}
} // namespace erworks::hal::device
