#pragma once

/// @defgroup ft6206 FT6206 touch
/// FocalTech FT6206 / FT6236 capacitive touch controller on I2C (0x38), as on
/// 2.8 inch TFT shields: a hal::touch_panel reporting the first touch point.
///
/// @code
/// using touch = hal::device::ft6206<bus>; // bus: a hal::i2c
/// // Error::absent: no FocalTech chip
/// touch::init();
/// touch::touch() | async::then([](std::optional<hal::point> p) {
///   if (p) {
///     p->x...
///   }
/// });
/// @endcode
///
/// Coordinates are the panel's own (portrait on most shields); rotate in the
/// app to match the display. One read of TD_STATUS and P1_XH..P1_YL (0x02 to
/// 0x06) a call: the chip updates them about 60 times a second.
/// shortcut: the second touch point and gestures are left out.
#include <hal/device/detail/bus.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>

#include <async/concepts.hpp>
#include <async/then.hpp>

#include <cstdint>
#include <optional>

namespace erworks::hal::device {
/// @addtogroup ft6206
/// @{

/// An FT6206 or FT6236: a hal::touch_panel.
/// @tparam I2c the bus.
/// @tparam Address the device address.
template <i2c_driver I2c, std::uint8_t Address = 0x38>
struct ft6206 {
  /// Checks the vendor id (FocalTech 0x11).
  static auto init() -> async::sender auto {
    return detail::i2c_expect<I2c>(Address, vendor_id, focaltech,
                                   Error::absent);
  }

  /// Completes with the first touch point, or none when nothing touches.
  static auto touch() -> async::sender auto {
    return detail::i2c_read<I2c, 5>(Address, td_status) |
           async::then([](auto const &rx) {
             auto const n =
               detail::u8(rx[0]) & 0x0FU; // 1 or 2 points; 0x0F after power-up
             if (n == 0 or n > 2) {
               return std::optional<point>{};
             }
             auto const at = [&](unsigned i) {
               return static_cast<std::int16_t>(
                 (detail::u8(rx[i]) & 0x0FU) << 8U | detail::u8(rx[i + 1]));
             };
             return std::optional{
               point{at(1), at(3)}
             };
           });
  }

private:
  static constexpr std::uint8_t td_status = 0x02, vendor_id = 0xA8,
                                focaltech = 0x11;
};

/// @}
} // namespace erworks::hal::device
