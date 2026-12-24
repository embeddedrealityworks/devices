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
/// using oled = hal::device::sh1106<bus>; // address 0x3C, bus: a hal::i2c
/// static oled::frame f{};
/// f.text(0, 0, "hello");
/// oled::init() | async::seq(oled::show(f));
/// // hal::pixel_display
/// oled::fill({0, 0, 10, 10}, {true}) | async::seq(oled::flush());
/// @endcode
#include <hal/device/detail/bus.hpp>
#include <hal/device/ssd1306.hpp>
#include <hal/i2c.hpp>

#include <async/concepts.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <groov/groov.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace erworks::hal::device {
/// @addtogroup sh1106
/// @{

/// An SH1106; fill(), blit() and flush() are inherited.
/// @tparam I2c the bus.
/// @tparam Address the device address.
template <i2c_driver I2c, std::uint8_t Address = 0x3C>
struct sh1106 : ssd1306_detail::canvas_display<sh1106<I2c, Address>> {
  static constexpr std::uint16_t width  = ssd1306_detail::frame::width;
  static constexpr std::uint16_t height = ssd1306_detail::frame::height;
  static constexpr unsigned      column = 2; ///< the glass's first RAM column

  using frame = ssd1306_detail::frame;

  static constexpr auto regs =
    ssd1306_detail::group<ssd1306_detail::bus<I2c, Address>>{};

  /// Settings from groov field values, as ssd1306::write.
  static auto write(auto &&...fields) -> async::sender auto {
    return groov::write(regs(std::forward<decltype(fields)>(fields)...));
  }

  /// The power-on sequence the module makers give (SSD1306's values where
  /// the two agree). Leaves the screen blank: show() a frame next.
  static auto init() -> async::sender auto {
    using namespace groov::literals;
    return write("display.on"_f = false) |
           async::seq(write("clock.divide"_f = 0, "clock.frequency"_f = 8)) |
           async::seq(write("multiplex.ratio"_f = height - 1)) |
           async::seq(write("display_offset.rows"_f = 0)) |
           async::seq(write("start_line.line"_f = 0)) |
           async::seq(write("segment_remap.flip"_f = true)) |
           async::seq(write("com_scan.flip"_f = true)) |
           async::seq(write("com_pins.fixed"_f       = 0b0010,
                            "com_pins.alternative"_f = true,
                            "com_pins.remap"_f       = false)) |
           async::seq(write("contrast.level"_f = 0x7F)) |
           async::seq(
             write("precharge.phase1"_f = 2, "precharge.phase2"_f = 2)) |
           async::seq(write("vcomh.level"_f = 3)) |
           async::seq(write("entire.on"_f = false)) |
           async::seq(write("invert.on"_f = false)) |
           async::seq(write("display.on"_f = true));
  }

  /// The whole frame, page by page. f must stay unchanged until it completes.
  static auto show(frame const &f) -> async::sender auto {
    return repeat_while(
      0U,
      [](unsigned page) {
        return page < height / 8;
      },
      [&f](unsigned &page) {
        return show_page(f, page++);
      });
  }

private:
  static auto show_page(frame const &f, unsigned page) -> async::sender auto {
    using namespace groov::literals;
    std::array<std::byte, 1 + width> data{
      std::byte{0x40}}; // control byte: display data
    std::ranges::copy(
      std::as_bytes(std::span{f.bytes}).subspan(1 + page * width, width),
      data.begin() + 1);
    return write("page.index"_f = page) |
           async::seq(write("column_low.nibble"_f = column & 0xFU)) |
           async::seq(write("column_high.nibble"_f = column >> 4U)) |
           async::seq(detail::i2c_write<I2c>(Address, data));
  }
};

/// @}
} // namespace erworks::hal::device
