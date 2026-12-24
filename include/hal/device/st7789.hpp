#pragma once

/// @defgroup st7789 ST7789 TFT
/// ST7789 TFT controller on 4-wire SPI (mode 0 or 3; modules without CS run in
/// mode 3), RGB565, portrait: the 240x320 and 240x240 IPS modules.
///
/// @code
/// // bus: a hal::spi
/// using lcd = hal::device::st7789<bus, cs, dc, rst, 240, 240>;
/// lcd::init() | // about 400 ms
///   async::seq(lcd::fill({0, 0, 240, 240}, hal::rgb565::from(0, 0, 64))) |
///   async::seq(lcd::text(10, 10, "hello", white, black, 3));
/// @endcode
///
/// The controller's RAM is 240x320; a 240x240 glass shows its first 240 rows
/// in this orientation (XOff/YOff 0). Turned upside down (MADCTL MX/MY) it
/// shows the last 240: YOff 80. Pins as for the ILI9488; commands, window,
/// fill, blit and text are the MIPI DCS part (detail/mipi_dcs.hpp), a
/// hal::pixel_display of hal::rgb565.
#include <hal/device/detail/mipi_dcs.hpp>
#include <hal/display.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/sequence.hpp>

#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup st7789
/// @{

/// An ST7789 panel; fill(), blit() and text() are inherited.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
/// @tparam Dc the data/command pin.
/// @tparam Rst the reset pin.
/// @tparam W the glass's width.
/// @tparam H its height.
/// @tparam XOff the glass's first column in the controller's RAM.
/// @tparam YOff its first row.
template <spi_driver    Spi,
          auto          Cs,
          auto          Dc,
          auto          Rst,
          std::uint16_t W    = 240,
          std::uint16_t H    = 320,
          std::uint16_t XOff = 0,
          std::uint16_t YOff = 0>
struct st7789 : detail::mipi_dcs<Spi, Cs, Dc, rgb565, W, H, XOff, YOff> {
  using dcs = detail::mipi_dcs<Spi, Cs, Dc, rgb565, W, H, XOff, YOff>;
  static_assert(W + XOff <= 240 and H + YOff <= 320, "st7789: RAM is 240x320");

  /// Hardware reset, software reset, sleep out, 16-bit pixels, portrait RGB,
  /// inversion on (the IPS modules' glass is inverted), display on.
  static auto init() -> async::sender auto {
    using namespace units;
    return dcs::template hardware_reset<Rst>() |
           async::seq(dcs::command(dcs::swreset)) |
           async::seq(delay(150 * ms)) |
           async::seq(dcs::command(dcs::sleep_out)) |
           async::seq(delay(120 * ms)) |
           async::seq(dcs::command(dcs::colmod, 0x55)) | // 16 bits a pixel
           async::seq(dcs::command(dcs::madctl, 0x00)) | // top to bottom, RGB
           async::seq(dcs::command(dcs::invon)) |
           async::seq(dcs::command(dcs::display_on));
  }
};

/// @}
} // namespace erworks::hal::device
