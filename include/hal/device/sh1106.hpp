#pragma once

/// @defgroup sh1106 SH1106 OLED
/// SH1106 132x64 OLED controller on I2C, as sold on "1.3 inch" 128x64
/// modules: the SSD1306's commands and frame (ssd1306.hpp), but page
/// addressing only and a 132-column RAM with the glass on columns 2 to 129.
/// So show() sends the frame as eight page transfers, each after its page
/// and column commands. No charge pump command: the SH1106's DC-DC is on
/// from reset.
///
/// @code
/// using oled = hal::device::sh1106<hal::i2c<mcu::i2c1>>;  // address 0x3C
/// oled::init();
/// oled::frame f{};  f.text(0, 0, "hello");  oled::show(f);
/// oled::fill({0, 0, 10, 10}, {true}, 10 * ms); oled::flush(100 * ms); // hal::pixel_display
/// @endcode
#include <hal/device/ssd1306.hpp>

#include <algorithm>
#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup sh1106
/// @{

/// An SH1106; fill(), blit() and flush() are inherited.
/// @tparam I2c the bus.
/// @tparam Address the device address.
template <i2c_bus I2c, std::uint8_t Address = 0x3C>
struct sh1106 : ssd1306_detail::canvas_display<sh1106<I2c, Address>> {
  static constexpr std::uint16_t width  = ssd1306_detail::frame::width;
  static constexpr std::uint16_t height = ssd1306_detail::frame::height;
  static constexpr unsigned      column = 2; ///< the glass's first RAM column

  using frame = ssd1306_detail::frame;

  static constexpr auto regs = ssd1306_detail::group<ssd1306_detail::bus<I2c, Address>>{};

  /// Settings from groov field values, as ssd1306::write.
  static auto write(auto &&...fields) -> result<> {
    return detail::sync(groov::write(regs(static_cast<decltype(fields) &&>(fields)...)));
  }

  /// The power-on sequence the module makers give (SSD1306's values where
  /// the two agree). Leaves the screen blank: show() a frame next.
  static auto init() -> result<> {
    using namespace groov::literals;
    for (auto r : {write("display.on"_f = false),
                   write("clock.divide"_f = 0, "clock.frequency"_f = 8),
                   write("multiplex.ratio"_f = height - 1), write("display_offset.rows"_f = 0),
                   write("start_line.line"_f = 0), write("segment_remap.flip"_f = true),
                   write("com_scan.flip"_f = true),
                   write("com_pins.fixed"_f = 0b0010, "com_pins.alternative"_f = true,
                         "com_pins.remap"_f = false),
                   write("contrast.level"_f = 0x7F),
                   write("precharge.phase1"_f = 2, "precharge.phase2"_f = 2),
                   write("vcomh.level"_f = 3), write("entire.on"_f = false),
                   write("invert.on"_f = false), write("display.on"_f = true)}) {
      if (not r) {
        return r;
      }
    }
    return {};
  }

  /// hal::pixel_display: init(); the commands have their own timeout.
  static auto init(milliseconds) -> result<> { return init(); }

  /// The whole frame, page by page.
  static auto show(frame const &f) -> result<> {
    using namespace mp_units::si::unit_symbols;
    return send(f, 50 * ms);
  }

  /// show() with a timeout for each page transfer; flush() sends canvas so.
  static auto send(frame const &f, milliseconds t) -> result<> {
    using namespace groov::literals;
    for (unsigned page = 0; page < height / 8; ++page) {
      if (auto r = write("page.index"_f = page); not r) {
        return r;
      }
      if (auto r = write("column_low.nibble"_f = column & 0xFU); not r) {
        return r;
      }
      if (auto r = write("column_high.nibble"_f = column >> 4U); not r) {
        return r;
      }
      std::array<std::uint8_t, 1 + width> data{0x40}; // control byte: display data
      auto const from = f.bytes.begin() + 1 + page * width;
      std::copy(from, from + width, data.begin() + 1);
      if (auto r = I2c{}.write(Address, data, t); not r) {
        return r;
      }
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::device
