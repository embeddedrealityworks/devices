#pragma once

/// @defgroup ili9488 ILI9488 TFT
/// ILI9488 480x320 TFT controller on 4-wire SPI (mode 0, write up to about
/// 20 MHz), e.g. the DIS03501R module. Landscape, 18-bit colour: on SPI the
/// ILI9488 takes 3 bytes a pixel (RGB565 is parallel-bus only). A frame is
/// 460 KB, so there is no frame buffer: fill() and text() draw straight to
/// the panel.
///
/// @code
/// using lcd = hal::device::ili9488<bus, cs, dc, rst>;  // bus: a hal::spi
/// lcd::init() |                                      // about 250 ms
///   async::seq(lcd::fill(0, 0, lcd::width, lcd::height, lcd::black)) |
///   async::seq(lcd::text(10, 10, "hello", lcd::white, lcd::black, 3));
/// @endcode
///
/// Pins: Cs, Dc (low: command, high: data) and Rst are hal::gpio outputs set up
/// by the application, as is the backlight. Commands, window, fill, blit and
/// text are the MIPI DCS part (detail/mipi_dcs.hpp); a hal::pixel_display of
/// hal::rgb888.
#include <hal/device/detail/mipi_dcs.hpp>
#include <hal/display.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/sequence.hpp>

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
template <spi_driver Spi, auto Cs, auto Dc, auto Rst>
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
  static auto init() -> async::sender auto {
    using namespace units;
    return dcs::template hardware_reset<Rst>() |
           async::seq(dcs::command(dcs::sleep_out)) |
           async::seq(delay(120 * ms)) |
           async::seq(dcs::command(dcs::colmod, 0x66)) | // 18 bits a pixel
           // MV (row/column exchange: landscape), BGR (the panel's colour
           // order).
           async::seq(dcs::command(dcs::madctl, 0x28)) |
           async::seq(dcs::command(dcs::display_on));
  }
};

/// @}
} // namespace erworks::hal::device
