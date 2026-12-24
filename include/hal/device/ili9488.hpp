#pragma once

/// @defgroup ili9488 ILI9488 TFT
/// ILI9488 480x320 TFT controller on 4-wire SPI (mode 0, write up to about
/// 20 MHz), e.g. the DIS03501R module. Landscape, 18-bit colour: on SPI the
/// ILI9488 takes 3 bytes a pixel (RGB565 is parallel-bus only). A frame is
/// 460 KB, so there is no frame buffer: fill() and text() draw straight to
/// the panel.
///
/// @code
/// using lcd = hal::device::ili9488<hal::spi<mcu::spi2>, cs, dc, rst, hal::clock>;
/// lcd::init();                                       // about 250 ms
/// lcd::fill(0, 0, lcd::width, lcd::height, lcd::black);
/// lcd::text(10, 10, "hello", lcd::white, lcd::black, 3);
/// @endcode
///
/// Pins: Cs, Dc (low: command, high: data) and Rst are anything with
/// write(bool), outputs set up by the application, as is the backlight.
/// Commands, window, fill, blit and text are the MIPI DCS part
/// (detail/mipi_dcs.hpp); a hal::pixel_display of hal::rgb888.
#include <hal/device/detail/mipi_dcs.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup ili9488
/// @{

/// 8 bits a channel; the panel keeps the top 6.
using rgb = hal::rgb888;

/// An ILI9488 panel; fill(), blit() and text() are inherited.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
/// @tparam Dc the data/command pin.
/// @tparam Rst the reset pin.
/// @tparam Clock times the waits in init().
template <spi_bus Spi, auto Cs, auto Dc, auto Rst, monotonic_clock Clock>
struct ili9488 : detail::mipi_dcs<Spi, Cs, Dc, rgb888, 480, 320> {
  using dcs = detail::mipi_dcs<Spi, Cs, Dc, rgb888, 480, 320>;

  static constexpr rgb black{0, 0, 0};
  static constexpr rgb white{255, 255, 255};
  static constexpr rgb red{255, 0, 0};
  static constexpr rgb green{0, 255, 0};
  static constexpr rgb blue{0, 0, 255};
  static constexpr rgb yellow{255, 255, 0};
  static constexpr rgb cyan{0, 255, 255};
  static constexpr rgb magenta{255, 0, 255};

  /// Hardware reset, sleep out, 18-bit pixels, landscape, display on.
  /// shortcut: power, VCOM and gamma left at their reset values (the panel
  /// shows fine on them); add the vendor's sequence if colours look off.
  static auto init() -> result<> {
    using namespace mp_units::si::unit_symbols;
    Cs.write(true);
    Rst.write(true);
    Clock{}.delay(1 * ms);
    Rst.write(false);
    Clock{}.delay(1 * ms); // 10 us minimum
    Rst.write(true);
    Clock{}.delay(120 * ms);
    if (auto r = dcs::command(dcs::sleep_out); not r) {
      return r;
    }
    Clock{}.delay(120 * ms);
    if (auto r = dcs::command(dcs::colmod, {0x66}); not r) { // 18 bits a pixel
      return r;
    }
    // MV (row/column exchange: landscape), BGR (the panel's colour order).
    if (auto r = dcs::command(dcs::madctl, {0x28}); not r) {
      return r;
    }
    return dcs::command(dcs::display_on);
  }

  /// hal::pixel_display: init(); its waits are delays, not bus timeouts.
  static auto init(milliseconds) -> result<> { return init(); }
};

/// @}
} // namespace erworks::hal::device
