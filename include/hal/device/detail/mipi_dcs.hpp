#pragma once

/// @defgroup mipi_dcs MIPI DCS panels
/// MIPI DCS panels on 4-wire SPI (ILI9488, ST7789, ILI9341...): commands with
/// DC low for the opcode and high for its parameters, a CASET/RASET window,
/// RAMWR and the pixels. Everything but the panel's init sequence: a driver
/// derives from mipi_dcs and adds init().
///
/// Pixels go out as the panel's interface format: rgb888 as 3 bytes (18-bit
/// mode, the panel keeps the top 6 bits), rgb565 as 2 bytes, high first.
/// Pixels are sent in chunks of 64; while one is on the bus the next is
/// encoded.
#include <fonts/font.hpp>
#include <fonts/font_5x7.hpp>
#include <hal/device/detail/bus.hpp>
#include <hal/device/stored_font.hpp>
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>
#include <async/variant_sender.hpp>
#include <async/when_all.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <utility>

namespace erworks::hal::device::detail {

/// The bytes of one pixel on the wire.
constexpr auto dcs_bytes(rgb888 c) -> std::array<std::byte, 3> {
  return to_bytes(c.r, c.g, c.b);
}

constexpr auto dcs_bytes(rgb565 c) -> std::array<std::byte, 2> {
  return to_bytes(c.v >> 8U, c.v);
}

/// @ingroup mipi_dcs
/// The part the TFT drivers share: window, fill, blit, text and commands.
/// @tparam Pixel hal::rgb888 or hal::rgb565.
template <spi_driver Spi,
          auto       Cs,
          auto       Dc,
          typename Pixel,
          std::uint16_t W,
          std::uint16_t H,
          std::uint16_t XOff = 0,
          std::uint16_t YOff = 0>
struct mipi_dcs {
  using pixel                           = Pixel;
  static constexpr std::uint16_t width  = W;
  static constexpr std::uint16_t height = H;

  /// hal::pixel_display: one colour over r, clipped to the screen.
  static auto fill(rect r, pixel c) -> async::sender auto {
    return draw(clip(r), [c](unsigned, unsigned) {
      return c;
    });
  }

  /// hal::pixel_display: r's pixels row by row from px (r.width x r.height of
  /// them, else Error::bus), clipped to the screen. px must live until it
  /// completes.
  static auto blit(rect r, std::span<pixel const> px) -> async::sender auto {
    auto const v  = clip(r);
    auto const dx = static_cast<unsigned>(v.x - r.x),
               dy = static_cast<unsigned>(v.y - r.y);
    return check(px.size() == std::size_t{r.width} * r.height, Error::bus) |
           async::seq(draw(v, [=, w = r.width](unsigned x, unsigned y) {
             return px[(y + dy) * w + x + dx];
           }));
  }

  /// hal::pixel_display: drawn at once, nothing to send.
  static auto flush() -> async::sender auto {
    return async::just();
  }

  /// A w x h rectangle at (x, y) in one colour; clipped to the screen.
  static auto fill(unsigned x, unsigned y, unsigned w, unsigned h, pixel c)
    -> async::sender auto {
    constexpr unsigned max = 0x7FFF; // off any screen
    return fill(rect{static_cast<std::int16_t>(std::min(x, max)),
                     static_cast<std::int16_t>(std::min(y, max)),
                     static_cast<std::uint16_t>(std::min(w, max)),
                     static_cast<std::uint16_t>(std::min(h, max))},
                c);
  }

  /// UTF-8 text from (x, y), the top left, scale pixels a font pixel, on its
  /// background (each character cell is drawn whole). Completes with the x
  /// after the last character; text past the right edge is left out. s must
  /// live until then.
  /// @param font from the fonts subproject.
  static auto text(unsigned         x,
                   unsigned         y,
                   std::string_view s,
                   pixel            fg,
                   pixel            bg,
                   unsigned         scale = 1,
                   fonts::font font = fonts::font_5x7) -> async::sender auto {
    return for_each_char(
      cursor{}, x, y, s, scale, font, [=](cursor &, char32_t c, rect cell) {
        return draw_glyph(cell, font, font.glyph(c), scale, fg, bg);
      });
  }

  /// The same with a font in a memory, read a character at a time.
  template <typename Memory, std::size_t GlyphBytes>
  static auto text(unsigned                        x,
                   unsigned                        y,
                   std::string_view                s,
                   pixel                           fg,
                   pixel                           bg,
                   unsigned                        scale,
                   stored_font<Memory, GlyphBytes> font) -> async::sender auto {
    struct state : cursor {
      std::array<std::array<std::uint8_t, GlyphBytes>, 2> glyphs;

      unsigned now   = 0;     ///< The glyph to draw.
      bool     ahead = false; ///< It is read already.
    };

    auto const read = [font](std::span<std::uint8_t> glyph, char32_t c) {
      return sealed(bus<Memory>.read(
        font.address + static_cast<std::uint32_t>(font.shape.offset(c)),
        std::as_writable_bytes(glyph.first(font.shape.glyph_bytes()))));
    };
    return check(font.shape.glyph_bytes() <= GlyphBytes, Error::denied) |
           async::seq(for_each_char(
             state{}, x, y, s, scale, font.shape,
             [=](state &t, char32_t c, rect cell) {
               std::span const glyph  = t.glyphs[t.now];
               std::span const other  = t.glyphs[t.now ^ 1U];
               bool const      had    = t.ahead;
               t.ahead                = font.own_bus and not t.left.empty();
               t.now                 ^= t.ahead ? 1U : 0U;
               return async::make_optional_sender(not had,
                                                  [=] {
                                                    return read(glyph, c);
                                                  }) |
                      async::seq(async::when_all(
                        draw_glyph(cell, font.shape, glyph.data(), scale, fg,
                                   bg),
                        async::make_optional_sender(
                          t.ahead, [=, left = t.left] {
                            auto rest = left;
                            return read(other, fonts::next_char(rest));
                          })));
             }));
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

  static constexpr unsigned chunk = 64; ///< pixels a write

  /// One command and its parameter bytes, CS around them.
  static auto command(std::uint8_t op, auto... params) -> async::sender auto {
    return with_chip_select(Cs, send(op, to_bytes(params...)));
  }

  /// Reset held until the panel's supply is up (at power-on this runs within
  /// milliseconds, and a panel reset too early stays white), then the wait
  /// until the panel takes commands. CS idles high.
  template <auto Rst>
  static auto hardware_reset() -> async::sender auto {
    using namespace units;
    return set_pin<Cs>(Level::high) | async::seq(set_pin<Rst>(Level::low)) |
           async::seq(delay(100 * ms)) | // the panel itself needs 10 us
           async::seq(set_pin<Rst>(Level::high)) | async::seq(delay(120 * ms));
  }

private:
  /// The text still to draw and where.
  struct cursor {
    std::string_view left{};
    unsigned         x = 0;
  };

  /// step(state, character, its cell) for each character of s that fits before
  /// the right edge; completes with the x after the last one.
  template <typename State>
  static auto for_each_char(State            state,
                            unsigned         x,
                            unsigned         y,
                            std::string_view s,
                            unsigned         scale,
                            fonts::font      shape,
                            auto             step) -> async::sender auto {
    unsigned const cw   = shape.width * scale;
    unsigned const ch   = shape.height * scale;
    unsigned const room = y + ch > height or x > width ? 0 : (width - x) / cw;
    state.left          = fonts::first_chars(s, room);
    state.x             = x;
    unsigned const end =
      x + static_cast<unsigned>(fonts::length(state.left)) * cw;
    return repeat_while(
             state,
             [](State const &c) {
               return not c.left.empty();
             },
             [=](State &c) {
               rect const cell{static_cast<std::int16_t>(c.x),
                               static_cast<std::int16_t>(y),
                               static_cast<std::uint16_t>(cw),
                               static_cast<std::uint16_t>(ch)};
               c.x += cw;
               return step(c, fonts::next_char(c.left), cell);
             }) |
           async::then([end] {
             return end;
           });
  }

  static auto draw_glyph(rect                cell,
                         fonts::font         font,
                         std::uint8_t const *glyph,
                         unsigned            scale,
                         pixel               fg,
                         pixel               bg) -> async::sender auto {
    return draw(cell, [=](unsigned px, unsigned py) {
      return font.lit(glyph, px / scale, py / scale) ? fg : bg;
    });
  }

  /// DC low for the opcode, high for its parameters; CS is the caller's.
  template <std::size_t N>
  static auto send(std::uint8_t op, std::array<std::byte, N> const &params)
    -> async::sender auto {
    return async::just(to_bytes(op), params) |
           async::let_value([](auto const &cmd, auto const &data) {
             return set_pin<Dc>(Level::low) | async::seq(bus<Spi>.write(cmd)) |
                    async::seq(set_pin<Dc>(Level::high)) |
                    async::seq(async::make_optional_sender(N != 0, [&data] {
                      return bus<Spi>.write(data);
                    }));
           });
  }

  /// A window's first and last column or row.
  static auto range(unsigned first, unsigned size) -> std::array<std::byte, 4> {
    unsigned const last = first + size - 1;
    return to_bytes(first >> 8U, first, last >> 8U, last);
  }

  /// r cut to the screen; width 0 when nothing is left.
  static constexpr auto clip(rect r) -> rect {
    int const x0 = std::max<int>(r.x, 0), y0 = std::max<int>(r.y, 0);
    int const x1 = std::min<int>(r.x + r.width, width),
              y1 = std::min<int>(r.y + r.height, height);
    if (x1 <= x0 or y1 <= y0) {
      return {};
    }
    return {static_cast<std::int16_t>(x0), static_cast<std::int16_t>(y0),
            static_cast<std::uint16_t>(x1 - x0),
            static_cast<std::uint16_t>(y1 - y0)};
  }

  /// The pixels still to send, the chunk on the bus and the next one.
  template <typename PixelAt>
  struct painting {
    static constexpr std::size_t pixel_bytes = dcs_bytes(pixel{}).size();

    using buffer_t = std::array<std::byte, chunk * pixel_bytes>;

    PixelAt                 pixel_at;
    unsigned                w, h;
    unsigned                x = 0, y = 0;
    std::array<buffer_t, 2> buffers{};
    std::size_t             ready = 0;     ///< The next chunk's bytes, 0: none.
    unsigned                next  = 0;     ///< Its buffer.
    bool                    sent  = false; ///< Set when a chunk is out.
    bool late = false; ///< The last chunk was out before the next was ready.

    [[nodiscard]] auto more() const -> bool {
      return ready != 0 or y < h;
    }

    /// Fills the next chunk's buffer.
    void encode() {
      auto       &buffer = buffers[next];
      std::size_t n      = 0;
      for (; y < h and n < buffer.size(); n += pixel_bytes) {
        std::ranges::copy(dcs_bytes(pixel_at(x, y)),
                          buffer.begin() + static_cast<std::ptrdiff_t>(n));
        if (++x == w) {
          x = 0;
          ++y;
        }
      }
      ready = n;
    }

    /// Sends the next chunk and encodes the one after it meanwhile. When the
    /// encoding ends last, the next step runs inside this one's start: after
    /// that, one chunk goes out alone, so that the stack unwinds.
    auto send_next() -> async::sender auto {
      if (ready == 0) {
        encode();
      }
      auto const out   = std::span<std::byte const>{buffers[next]}.first(ready);
      bool const alone = std::exchange(late, false);
      next  ^= 1U;
      ready  = 0;
      sent   = false;
      return async::when_all(bus<Spi>.write(out) | async::then([this] {
                               std::atomic_ref{sent}.store(
                                 true); // in the bus's interrupt
                             }),
                             async::just_result_of([this, alone] {
                               if (not alone) {
                                 encode();
                                 late = std::atomic_ref{sent}.load();
                               }
                             }));
    }
  };

  /// The window (plus the panel's RAM offset), then pixel_at(x, y) for each of
  /// its pixels, row by row. Nothing for an empty window.
  template <typename PixelAt>
  static auto draw(rect r, PixelAt pixel_at) -> async::sender auto {
    using state = painting<PixelAt>;
    return async::make_optional_sender(r.width != 0, [&] {
      return with_chip_select(
        Cs, send(caset, range(static_cast<unsigned>(r.x) + XOff, r.width)) |
              async::seq(send(
                raset, range(static_cast<unsigned>(r.y) + YOff, r.height))) |
              async::seq(send(ramwr, std::array<std::byte, 0>{})) |
              async::seq(repeat_while(
                state{pixel_at, r.width, r.height},
                [](state const &p) {
                  return p.more();
                },
                [](state &p) {
                  return p.send_next();
                })));
    });
  }
};

} // namespace erworks::hal::device::detail
