#pragma once

/// @defgroup mipi_dcs MIPI DCS panels
/// MIPI DCS panels on 4-wire SPI (ILI9488, ST7789, ILI9341...): commands with
/// DC low for the opcode and high for its parameters, a CASET/RASET window,
/// RAMWR and the pixels. Everything but the panel's init sequence: a driver
/// derives from mipi_dcs and adds init().
///
/// Pixels go out as the panel's interface format: rgb888 as 3 bytes (18-bit
/// mode, the panel keeps the top 6 bits), rgb565 as 2 bytes, high first.
/// shortcut: blocking SPI writes in 64-pixel chunks; switch to DMA (M12)
/// when redraw speed matters.
#include <hal/device/font5x7.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string_view>

namespace erworks::hal::device::detail {

/// The bytes of one pixel on the wire.
constexpr auto dcs_bytes(rgb888 c) -> std::array<std::uint8_t, 3> { return {c.r, c.g, c.b}; }
constexpr auto dcs_bytes(rgb565 c) -> std::array<std::uint8_t, 2> {
  return {static_cast<std::uint8_t>(c.v >> 8U), static_cast<std::uint8_t>(c.v)};
}

/// @ingroup mipi_dcs
/// The part the TFT drivers share: window, fill, blit, text and commands.
/// @tparam Pixel hal::rgb888 or hal::rgb565.
template <spi_bus Spi, auto Cs, auto Dc, typename Pixel, std::uint16_t W, std::uint16_t H,
          std::uint16_t XOff = 0, std::uint16_t YOff = 0>
struct mipi_dcs {
  using pixel = Pixel;
  static constexpr std::uint16_t width  = W;
  static constexpr std::uint16_t height = H;

  /// hal::pixel_display: one colour over r, clipped to the screen.
  static auto fill(rect r, pixel c, milliseconds t) -> result<> {
    auto const v = clip(r);
    if (v.width == 0) {
      return {};
    }
    return draw(v.x, v.y, v.width, v.height, [c](unsigned, unsigned) { return c; }, t);
  }

  /// hal::pixel_display: r's pixels row by row from px (r.width x r.height of
  /// them, else Error::bus), clipped to the screen.
  static auto blit(rect r, std::span<pixel const> px, milliseconds t) -> result<> {
    if (px.size() != std::size_t{r.width} * r.height) {
      return std::unexpected(Error::bus);
    }
    auto const v = clip(r);
    if (v.width == 0) {
      return {};
    }
    auto const dx = static_cast<unsigned>(v.x - r.x), dy = static_cast<unsigned>(v.y - r.y);
    return draw(v.x, v.y, v.width, v.height,
                [&](unsigned x, unsigned y) { return px[(y + dy) * r.width + x + dx]; }, t);
  }

  /// hal::pixel_display: drawn at once, nothing to send.
  static auto flush(milliseconds) -> result<> { return {}; }

  /// A w x h rectangle at (x, y) in one colour; clipped to the screen.
  static auto fill(unsigned x, unsigned y, unsigned w, unsigned h, pixel c) -> result<> {
    if (x >= width or y >= height) {
      return {};
    }
    return fill(rect{static_cast<std::int16_t>(x), static_cast<std::int16_t>(y),
                     static_cast<std::uint16_t>(std::min(w, 0xFFFFU)),
                     static_cast<std::uint16_t>(std::min(h, 0xFFFFU))},
                c, timeout);
  }

  /// 5x7 text from (x, y), the top left, scale pixels a font pixel, on its
  /// background (each character cell is drawn whole, 6x8 font pixels).
  /// Returns the x after the last character; text past the right edge is
  /// left out.
  static auto text(unsigned x, unsigned y, std::string_view s, pixel fg, pixel bg,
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
      auto const  r       = draw(
        x, y, cw, ch,
        [&](unsigned px, unsigned py) {
          unsigned const col = px / scale;
          unsigned const row = py / scale;
          bool const on = col < font5x7::width and row < font5x7::height and ((columns[col] >> row) & 1U);
          return on ? fg : bg;
        },
        timeout);
      if (not r) {
        return std::unexpected(r.error());
      }
      x += cw;
    }
    return x;
  }

  static constexpr std::uint8_t swreset    = 0x01;
  static constexpr std::uint8_t sleep_out  = 0x11;
  static constexpr std::uint8_t invon      = 0x21;
  static constexpr std::uint8_t display_on = 0x29;
  static constexpr std::uint8_t caset      = 0x2A;
  static constexpr std::uint8_t raset      = 0x2B;
  static constexpr std::uint8_t ramwr      = 0x2C;
  static constexpr std::uint8_t madctl     = 0x36;
  static constexpr std::uint8_t colmod     = 0x3A;

  /// shortcut: a fixed timeout per SPI write for the calls without one; a
  /// 192-byte chunk takes about 0.2 ms at 10 MHz.
  static constexpr milliseconds timeout = 10 * mp_units::si::milli<mp_units::si::second>;

  static constexpr unsigned chunk = 64; ///< pixels a write

  /// DC low for the opcode, high for its parameters; CS stays low after.
  static auto send(std::uint8_t op, std::span<std::uint8_t const> params) -> result<> {
    Dc.write(false);
    std::array<std::uint8_t, 1> const cmd{op};
    if (auto r = Spi{}.write(cmd, timeout); not r) {
      return r;
    }
    Dc.write(true);
    return params.empty() ? result<>{} : Spi{}.write(params, timeout);
  }

  /// One command and its parameters, CS around them.
  static auto command(std::uint8_t op, std::initializer_list<std::uint8_t> params = {}) -> result<> {
    Cs.write(false);
    auto const r = send(op, {params.begin(), params.size()});
    Cs.write(true);
    return r;
  }

private:
  static auto pair(unsigned a, unsigned b) -> std::array<std::uint8_t, 4> {
    return {static_cast<std::uint8_t>(a >> 8U), static_cast<std::uint8_t>(a),
            static_cast<std::uint8_t>(b >> 8U), static_cast<std::uint8_t>(b)};
  }

  /// r cut to the screen; width 0 when nothing is left.
  static constexpr auto clip(rect r) -> rect {
    int const x0 = std::max<int>(r.x, 0), y0 = std::max<int>(r.y, 0);
    int const x1 = std::min<int>(r.x + r.width, width), y1 = std::min<int>(r.y + r.height, height);
    if (x1 <= x0 or y1 <= y0) {
      return {};
    }
    return {static_cast<std::int16_t>(x0), static_cast<std::int16_t>(y0),
            static_cast<std::uint16_t>(x1 - x0), static_cast<std::uint16_t>(y1 - y0)};
  }

  /// The window (plus the panel's RAM offset), then pixel(px, py) for each
  /// pixel, row by row, in chunks.
  static auto draw(unsigned x, unsigned y, unsigned w, unsigned h, auto pixel_at, milliseconds t)
    -> result<> {
    Cs.write(false);
    auto const r = [&] -> result<> {
      if (auto e = send(caset, pair(x + XOff, x + XOff + w - 1)); not e) {
        return e;
      }
      if (auto e = send(raset, pair(y + YOff, y + YOff + h - 1)); not e) {
        return e;
      }
      if (auto e = send(ramwr, {}); not e) {
        return e;
      }
      constexpr auto n_bytes = dcs_bytes(pixel{}).size();
      std::array<std::uint8_t, chunk * n_bytes> buf{};
      unsigned                                  n = 0;
      for (unsigned py = 0; py < h; ++py) {
        for (unsigned px = 0; px < w; ++px) {
          for (auto const b : dcs_bytes(pixel_at(px, py))) {
            buf[n++] = b;
          }
          if (n == buf.size()) {
            if (auto e = Spi{}.write(buf, t); not e) {
              return e;
            }
            n = 0;
          }
        }
      }
      return n == 0 ? result<>{} : Spi{}.write(std::span{buf}.first(n), t);
    }();
    Cs.write(true);
    return r;
  }
};

} // namespace erworks::hal::device::detail
