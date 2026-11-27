#pragma once

// ILI9488 480x320 TFT controller on 4-wire SPI (mode 0, write up to about
// 20 MHz), e.g. the DIS03501R module. Landscape, 18-bit colour: on SPI the
// ILI9488 takes 3 bytes a pixel (RGB565 is parallel-bus only). A frame is
// 460 KB, so there is no frame buffer: fill() and text() draw straight to
// the panel.
//
//   using lcd = hal::device::ili9488<hal::spi<mcu::spi2>, cs, dc, rst, hal::clock>;
//   lcd::init();                                       // about 250 ms
//   lcd::fill(0, 0, lcd::width, lcd::height, lcd::black);
//   lcd::text(10, 10, "hello", lcd::white, lcd::black, 3);
//
// Pins: Cs, Dc (low: command, high: data) and Rst are anything with
// write(bool), outputs set up by the application, as is the backlight.
// Commands are plain byte sequences, not a groov group: the ILI9488 has
// write-only commands and a pixel stream, nothing to read-modify-write.
// shortcut: blocking SPI writes; switch to DMA (M12) when redraw speed matters.
#include <hal/device/font5x7.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <array>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string_view>

namespace erworks::hal::device {

// 8 bits a channel; the panel keeps the top 6.
struct rgb {
  std::uint8_t r, g, b;
};

template <spi_bus Spi, auto Cs, auto Dc, auto Rst, monotonic_clock Clock>
struct ili9488 {
  static constexpr unsigned width  = 480;
  static constexpr unsigned height = 320;

  static constexpr rgb black{0, 0, 0};
  static constexpr rgb white{255, 255, 255};
  static constexpr rgb red{255, 0, 0};
  static constexpr rgb green{0, 255, 0};
  static constexpr rgb blue{0, 0, 255};
  static constexpr rgb yellow{255, 255, 0};
  static constexpr rgb cyan{0, 255, 255};
  static constexpr rgb magenta{255, 0, 255};

  // Hardware reset, sleep out, 18-bit pixels, landscape, display on.
  // shortcut: power, VCOM and gamma left at their reset values (the panel
  // shows fine on them); add the vendor's sequence if colours look off.
  static auto init() -> result<> {
    using namespace mp_units::si::unit_symbols;
    Cs.write(true);
    Rst.write(true);
    Clock{}.delay(1 * ms);
    Rst.write(false);
    Clock{}.delay(1 * ms); // 10 us minimum
    Rst.write(true);
    Clock{}.delay(120 * ms);
    if (auto r = command(sleep_out); not r) {
      return r;
    }
    Clock{}.delay(120 * ms);
    if (auto r = command(colmod, {0x66}); not r) { // 18 bits a pixel
      return r;
    }
    // MV (row/column exchange: landscape), BGR (the panel's colour order).
    if (auto r = command(madctl, {0x28}); not r) {
      return r;
    }
    return command(display_on);
  }

  // A w x h rectangle at (x, y) in one colour; clipped to the screen.
  static auto fill(unsigned x, unsigned y, unsigned w, unsigned h, rgb c)
    -> result<> {
    if (x >= width or y >= height or w == 0 or h == 0) {
      return {};
    }
    w = w < width - x ? w : width - x;
    h = h < height - y ? h : height - y;
    return draw(x, y, w, h, [c](unsigned, unsigned) { return c; });
  }

  // 5x7 text from (x, y), the top left, scale pixels a font pixel, on its
  // background (each character cell is drawn whole, 6x8 font pixels).
  // Returns the x after the last character; text past the right edge is
  // left out.
  static auto text(unsigned x, unsigned y, std::string_view s, rgb fg, rgb bg,
                   unsigned scale = 1) -> result<unsigned> {
    unsigned const cw = font5x7::advance * scale;
    unsigned const ch = (font5x7::height + 1) * scale;
    if (y + ch > height) {
      return x;
    }
    for (char const c : s) {
      if (x + cw > width) {
        break;
      }
      auto const &columns = font5x7::glyph(c);
      auto const  r = draw(x, y, cw, ch, [&](unsigned px, unsigned py) {
        unsigned const col = px / scale;
        unsigned const row = py / scale;
        bool const     on  = col < font5x7::width and
                        row < font5x7::height and ((columns[col] >> row) & 1U);
        return on ? fg : bg;
      });
      if (not r) {
        return std::unexpected(r.error());
      }
      x += cw;
    }
    return x;
  }

private:
  static constexpr std::uint8_t sleep_out  = 0x11;
  static constexpr std::uint8_t display_on = 0x29;
  static constexpr std::uint8_t caset      = 0x2A;
  static constexpr std::uint8_t raset      = 0x2B;
  static constexpr std::uint8_t ramwr      = 0x2C;
  static constexpr std::uint8_t madctl     = 0x36;
  static constexpr std::uint8_t colmod     = 0x3A;

  // shortcut: a fixed timeout per SPI write; a 192-byte chunk takes about
  // 0.2 ms at 10 MHz.
  static constexpr milliseconds timeout =
    10 * mp_units::si::milli<mp_units::si::second>;

  static constexpr unsigned chunk = 64; // pixels a write

  // DC low for the opcode, high for its parameters; CS stays low after.
  static auto send(std::uint8_t op, std::span<std::uint8_t const> params)
    -> result<> {
    Dc.write(false);
    std::array<std::uint8_t, 1> const cmd{op};
    if (auto r = Spi{}.write(cmd, timeout); not r) {
      return r;
    }
    Dc.write(true);
    return params.empty() ? result<>{} : Spi{}.write(params, timeout);
  }

  static auto command(std::uint8_t op,
                      std::initializer_list<std::uint8_t> params = {})
    -> result<> {
    Cs.write(false);
    auto const r = send(op, {params.begin(), params.size()});
    Cs.write(true);
    return r;
  }

  static auto pair(unsigned a, unsigned b) -> std::array<std::uint8_t, 4> {
    return {static_cast<std::uint8_t>(a >> 8U), static_cast<std::uint8_t>(a),
            static_cast<std::uint8_t>(b >> 8U), static_cast<std::uint8_t>(b)};
  }

  // The window, then pixel(px, py) for each pixel, row by row, in chunks.
  static auto draw(unsigned x, unsigned y, unsigned w, unsigned h,
                   auto pixel) -> result<> {
    Cs.write(false);
    auto const r = [&] -> result<> {
      if (auto e = send(caset, pair(x, x + w - 1)); not e) {
        return e;
      }
      if (auto e = send(raset, pair(y, y + h - 1)); not e) {
        return e;
      }
      if (auto e = send(ramwr, {}); not e) {
        return e;
      }
      std::array<std::uint8_t, chunk * 3> buf{};
      unsigned                            n = 0;
      for (unsigned py = 0; py < h; ++py) {
        for (unsigned px = 0; px < w; ++px) {
          auto const c = pixel(px, py);
          buf[n++]     = c.r;
          buf[n++]     = c.g;
          buf[n++]     = c.b;
          if (n == buf.size()) {
            if (auto e = Spi{}.write(buf, timeout); not e) {
              return e;
            }
            n = 0;
          }
        }
      }
      return n == 0 ? result<>{}
                    : Spi{}.write(std::span{buf}.first(n), timeout);
    }();
    Cs.write(true);
    return r;
  }
};

} // namespace erworks::hal::device
