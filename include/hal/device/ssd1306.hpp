#pragma once

/// @defgroup ssd1306 SSD1306 OLED
/// SSD1306 128x64 OLED controller on I2C. Its commands are a groov group, so
/// settings are groov writes:
///
/// @code
/// using oled = hal::device::ssd1306<hal::i2c<mcu::i2c1>>;  // address 0x3C
/// oled::init();
/// oled::frame f{};  f.set(10, 20);  f.text(0, 0, "hello");  oled::show(f);
/// async::start_detached(oled::async_show(f));   // a bus with interrupts
/// groov::sync_write(oled::regs("invert.on"_f = true));     // or oled::write(...)
/// @endcode
///
/// The SSD1306 is not register-addressed: it takes command bytes, some with
/// parameter bytes. The group's register address is the opcode; with
/// embedded set, the value is ORed into the opcode (display on: 0xAE | 1),
/// otherwise the opcode is followed by the value's bytes, low byte first.
/// Pixels are not registers: show() sends a frame buffer as display data.
#include <hal/device/detail/groov_bus.hpp>
#include <hal/device/font5x7.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/time.hpp>

#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <async/variant_sender.hpp>
#include <groov/groov.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::device {
/// @addtogroup ssd1306
/// @{

namespace ssd1306_detail {
  using namespace mp_units::si::unit_symbols;

  inline constexpr std::uint16_t embedded = 0x100; ///< value ORed into opcode

  /// An I2C transfer carries one command and its parameters, after control
  /// byte 0x00 (Co = 0, D/C# = 0: commands follow).
  template <typename I2c, std::uint8_t Address>
  struct bus {
    /// shortcut: a fixed timeout per command; pass one in if a driver needs
    /// another.
    static constexpr milliseconds timeout = 10 * ms;

    template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
    static auto write(std::uint16_t addr, decltype(Mask) value)
      -> async::sender auto {
      return async::just_result_of([=] {
               auto const v = value | IdValue;
               if (addr & embedded) {
                 std::array<std::uint8_t, 2> const tx{
                   0x00, static_cast<std::uint8_t>((addr & 0xFFU) | v)};
                 return I2c{}.write(Address, tx, timeout);
               }
               std::array<std::uint8_t, 2 + sizeof(Mask)> tx{
                 0x00, static_cast<std::uint8_t>(addr)};
               for (std::size_t i = 0; i < sizeof(Mask); ++i) {
                 tx[2 + i] = static_cast<std::uint8_t>(v >> (8 * i));
               }
               return I2c{}.write(Address, tx, timeout);
             }) |
             async::let_value(
               [](result<> r) { return detail::from_result(r); });
    }

    /// Write-only over I2C: no reads.
    template <stdx::ct_string, auto Mask>
    static auto read(std::uint16_t) -> async::sender auto {
      return async::just(decltype(Mask){});
    }
  };

  using u8   = std::uint8_t;
  using u16  = std::uint16_t;
  using repl = groov::w::replace;

  template <stdx::ct_string Name, std::uint16_t Opcode, typename... Fields>
  using cmd8 = groov::reg<Name, u8, Opcode, repl, Fields...>;

  template <stdx::ct_string Name, std::uint16_t Opcode, typename... Fields>
  using cmd16 = groov::reg<Name, u16, Opcode, repl, Fields...>;

  template <stdx::ct_string Name, std::uint16_t Opcode, typename... Fields>
  using flag = groov::reg<Name, u8, embedded | Opcode, repl, Fields...>;

  /// Datasheet section 9 (command table), the commands init and show use.
  template <typename Bus>
  using group = groov::group<
    "ssd1306", Bus,
    flag<"display", 0xAE, groov::field<"on", bool, 0, 0>>,
    flag<"entire", 0xA4, groov::field<"on", bool, 0, 0>>, ///< ignore RAM
    flag<"invert", 0xA6, groov::field<"on", bool, 0, 0>>,
    flag<"segment_remap", 0xA0, groov::field<"flip", bool, 0, 0>>,
    flag<"com_scan", 0xC0, groov::field<"flip", bool, 3, 3>>,
    flag<"start_line", 0x40, groov::field<"line", u8, 5, 0>>,
    cmd8<"contrast", 0x81, groov::field<"level", u8, 7, 0>>,
    cmd8<"charge_pump", 0x8D, groov::field<"on", bool, 2, 2>,
         groov::field<"fixed", u8, 7, 3>>, ///< 0b00010: 0x14 on, 0x10 off
    cmd8<"multiplex", 0xA8, groov::field<"ratio", u8, 5, 0>>, ///< rows - 1
    cmd8<"display_offset", 0xD3, groov::field<"rows", u8, 5, 0>>,
    cmd8<"clock", 0xD5, groov::field<"divide", u8, 3, 0>,
         groov::field<"frequency", u8, 7, 4>>,
    cmd8<"precharge", 0xD9, groov::field<"phase1", u8, 3, 0>,
         groov::field<"phase2", u8, 7, 4>>,
    cmd8<"com_pins", 0xDA, groov::field<"fixed", u8, 3, 0>, ///< 0b0010
         groov::field<"alternative", bool, 4, 4>,
         groov::field<"remap", bool, 5, 5>>,
    cmd8<"vcomh", 0xDB, groov::field<"level", u8, 6, 4>>,
    cmd8<"addressing", 0x20, groov::field<"mode", u8, 1, 0>>, ///< 0 horizontal
    cmd16<"columns", 0x21, groov::field<"start", u8, 7, 0>,
          groov::field<"end", u8, 15, 8>>,
    cmd16<"pages", 0x22, groov::field<"start", u8, 7, 0>,
          groov::field<"end", u8, 15, 8>>,
    // Page addressing (SSD1306 mode 2, the SH1106's only mode).
    flag<"page", 0xB0, groov::field<"index", u8, 2, 0>>,
    flag<"column_low", 0x00, groov::field<"nibble", u8, 3, 0>>,
    flag<"column_high", 0x10, groov::field<"nibble", u8, 3, 0>>>;

  /// @ingroup ssd1306
  /// A 128x64 frame buffer: one bit per pixel, bytes are 8-row columns of a
  /// page. Byte 0 is the control byte for display data (0x40), so show()
  /// sends it in one transfer.
  struct frame {
    static constexpr unsigned width  = 128;
    static constexpr unsigned height = 64;

    std::array<std::uint8_t, 1 + (width * height / 8)> bytes{0x40};

    void set(unsigned x, unsigned y, bool on = true) {
      if (x >= width or y >= height) {
        return;
      }
      auto &b   = bytes[1 + x + (y / 8) * width];
      auto  bit = static_cast<std::uint8_t>(1U << (y % 8));
      b         = on ? static_cast<std::uint8_t>(b | bit)
                     : static_cast<std::uint8_t>(b & ~bit);
    }

    /// 5x7 text from (x, y), the top left; lit pixels only, so it draws over
    /// what is there. Returns the x after the last character.
    auto text(unsigned x, unsigned y, std::string_view s) -> unsigned {
      for (char const c : s) {
        auto const &columns = font5x7::glyph(c);
        for (unsigned i = 0; i < font5x7::width; ++i) {
          for (unsigned row = 0; row < font5x7::height; ++row) {
            if ((columns[i] >> row) & 1U) {
              set(x + i, y + row);
            }
          }
        }
        x += font5x7::advance;
      }
      return x;
    }
  };

  /// @ingroup ssd1306
  /// hal::pixel_display for a panel with a frame in the MCU: fill and blit
  /// draw into canvas, flush sends it with Panel::send(frame, t).
  template <typename Panel>
  struct canvas_display {
    using pixel = mono;
    static constexpr std::uint16_t width  = frame::width;
    static constexpr std::uint16_t height = frame::height;

    static inline frame canvas{}; ///< what flush() sends

    static auto fill(rect r, pixel c, milliseconds) -> result<> {
      int const y1 = std::min<int>(r.y + r.height, height), x1 = std::min<int>(r.x + r.width, width);
      for (int y = std::max<int>(r.y, 0); y < y1; ++y) {
        for (int x = std::max<int>(r.x, 0); x < x1; ++x) {
          canvas.set(static_cast<unsigned>(x), static_cast<unsigned>(y), c.on);
        }
      }
      return {};
    }

    static auto blit(rect r, std::span<pixel const> px, milliseconds) -> result<> {
      if (px.size() != std::size_t{r.width} * r.height) {
        return std::unexpected(Error::bus);
      }
      for (unsigned i = 0; i < px.size(); ++i) {
        int const x = r.x + static_cast<int>(i % r.width), y = r.y + static_cast<int>(i / r.width);
        if (x >= 0 and y >= 0) {
          canvas.set(static_cast<unsigned>(x), static_cast<unsigned>(y), px[i].on);
        }
      }
      return {};
    }

    static auto flush(milliseconds t) -> result<> { return Panel::send(canvas, t); }
  };

} // namespace ssd1306_detail

/// An SSD1306; fill(), blit() and flush() are inherited.
/// @tparam I2c the bus.
/// @tparam Address the device address.
template <i2c_bus I2c, std::uint8_t Address = 0x3C>
struct ssd1306 : ssd1306_detail::canvas_display<ssd1306<I2c, Address>> {
  static constexpr std::uint16_t width  = ssd1306_detail::frame::width;
  static constexpr std::uint16_t height = ssd1306_detail::frame::height;

  static constexpr auto regs =
    ssd1306_detail::group<ssd1306_detail::bus<I2c, Address>>{};

  using frame = ssd1306_detail::frame; ///< set(x, y), text(x, y, "..."), show(f)

  /// Settings from groov field values, e.g. write("invert.on"_f = true).
  static auto write(auto &&...fields) -> result<> {
    return detail::sync(
      groov::write(regs(static_cast<decltype(fields) &&>(fields)...)));
  }

  /// The datasheet's power-on sequence (application note, 128x64, internal
  /// charge pump). Leaves the screen blank: show() a frame next.
  static auto init() -> result<> {
    using namespace groov::literals;
    for (auto r :
         {write("display.on"_f = false),
          write("clock.divide"_f = 0, "clock.frequency"_f = 8),
          write("multiplex.ratio"_f = height - 1),
          write("display_offset.rows"_f = 0), write("start_line.line"_f = 0),
          write("charge_pump.on"_f = true, "charge_pump.fixed"_f = 0b00010),
          write("addressing.mode"_f = 0),
          write("segment_remap.flip"_f = true), write("com_scan.flip"_f = true),
          write("com_pins.fixed"_f = 0b0010, "com_pins.alternative"_f = true,
                "com_pins.remap"_f = false),
          write("contrast.level"_f = 0x7F),
          write("precharge.phase1"_f = 1, "precharge.phase2"_f = 15),
          write("vcomh.level"_f = 4), write("entire.on"_f = false),
          write("invert.on"_f = false), write("display.on"_f = true)}) {
      if (not r) {
        return r;
      }
    }
    return {};
  }

  /// hal::pixel_display: init(); the commands have their own timeout.
  static auto init(milliseconds) -> result<> { return init(); }

  /// The whole frame, at 100 kHz about 95 ms, at 400 kHz about 25 ms.
  static auto show(frame const &f) -> result<> {
    using namespace mp_units::si::unit_symbols;
    return send(f, 200 * ms);
  }

  /// show() with a timeout for the frame transfer; flush() sends canvas so.
  static auto send(frame const &f, milliseconds t) -> result<> {
    if (auto r = whole_screen(); not r) {
      return r;
    }
    return I2c{}.write(Address, f.bytes, t);
  }

  /// show() as a sender: the frame goes out from the bus interrupts, and f
  /// must stay unchanged until it completes. The two short window commands
  /// before it are still polled.
  static auto async_show(frame const &f)
    requires irq_i2c_bus<I2c>
  {
    auto const r = whole_screen();
    return async::make_variant_sender(
      r.has_value(), [&f] { return I2c{}.async_write(Address, f.bytes); },
      [e = r.error_or(Error::bus)] { return async::just_error(e); });
  }

private:
  static auto whole_screen() -> result<> {
    using namespace groov::literals;
    if (auto r = write("columns.start"_f = 0, "columns.end"_f = width - 1);
        not r) {
      return r;
    }
    return write("pages.start"_f = 0, "pages.end"_f = height / 8 - 1);
  }
};

/// @}
} // namespace erworks::hal::device
