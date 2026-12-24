#pragma once

/// @defgroup st7789 ST7789 TFT
/// ST7789 TFT controller on 4-wire SPI (mode 0 or 3; modules without CS run in
/// mode 3), RGB565, portrait: the 240x320 and 240x240 IPS modules.
///
/// @code
/// using lcd = hal::device::st7789<hal::spi<mcu::spi3>, cs, dc, rst, hal::clock, 240, 240>;
/// lcd::init();                                       // about 300 ms
/// lcd::fill({0, 0, 240, 240}, hal::rgb565::from(0, 0, 64), 10 * ms);
/// lcd::text(10, 10, "hello", white, black, 3);
/// @endcode
///
/// The controller's RAM is 240x320; a 240x240 glass shows its first 240 rows
/// in this orientation (XOff/YOff 0). Turned upside down (MADCTL MX/MY) it
/// shows the last 240: YOff 80. Pins as for the ILI9488; commands, window,
/// fill, blit and text are the MIPI DCS part (detail/mipi_dcs.hpp), a
/// hal::pixel_display of hal::rgb565.
#include <hal/device/detail/mipi_dcs.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup st7789
/// @{

/// An ST7789 panel; fill(), blit() and text() are inherited.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
/// @tparam Dc the data/command pin.
/// @tparam Rst the reset pin.
/// @tparam Clock times the waits in init().
/// @tparam W the glass's width.
/// @tparam H its height.
/// @tparam XOff the glass's first column in the controller's RAM.
/// @tparam YOff its first row.
template <spi_bus Spi, auto Cs, auto Dc, auto Rst, monotonic_clock Clock, std::uint16_t W = 240,
          std::uint16_t H = 320, std::uint16_t XOff = 0, std::uint16_t YOff = 0>
struct st7789 : detail::mipi_dcs<Spi, Cs, Dc, rgb565, W, H, XOff, YOff> {
  using dcs = detail::mipi_dcs<Spi, Cs, Dc, rgb565, W, H, XOff, YOff>;
  static_assert(W + XOff <= 240 and H + YOff <= 320, "st7789: RAM is 240x320");

  /// Hardware reset, software reset, sleep out, 16-bit pixels, portrait RGB,
  /// inversion on (the IPS modules' glass is inverted), display on.
  static auto init() -> result<> {
    using namespace mp_units::si::unit_symbols;
    Cs.write(true);
    Rst.write(true);
    Clock{}.delay(1 * ms);
    Rst.write(false);
    Clock{}.delay(1 * ms); // 10 us minimum
    Rst.write(true);
    Clock{}.delay(120 * ms);
    if (auto r = dcs::command(dcs::swreset); not r) {
      return r;
    }
    Clock{}.delay(150 * ms);
    if (auto r = dcs::command(dcs::sleep_out); not r) {
      return r;
    }
    Clock{}.delay(120 * ms);
    if (auto r = dcs::command(dcs::colmod, {0x55}); not r) { // 16 bits a pixel
      return r;
    }
    if (auto r = dcs::command(dcs::madctl, {0x00}); not r) { // top to bottom, RGB
      return r;
    }
    if (auto r = dcs::command(dcs::invon); not r) {
      return r;
    }
    return dcs::command(dcs::display_on);
  }

  /// hal::pixel_display: init(); its waits are delays, not bus timeouts.
  static auto init(milliseconds) -> result<> { return init(); }
};

/// @}
} // namespace erworks::hal::device
