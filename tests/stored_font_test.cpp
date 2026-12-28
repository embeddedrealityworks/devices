// Text with a font in a memory: the panel gets the same bytes as with the font
// in the program, and a failed read ends the text with its error.
#include "mocks.hpp"

#include <fonts/aileron_digits_32.hpp>
#include <fonts/spleen_6x12.hpp>
#include <hal/device/detail/mipi_dcs.hpp>
#include <hal/device/stored_font.hpp>
#include <hal/display.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace hal   = erworks::hal;
namespace fonts = erworks::fonts;

namespace {
std::vector<std::uint8_t> stored;
int                       reads_left = 0;

struct memory {
  static constexpr std::uint32_t size         = 0x10000;
  static constexpr std::uint32_t program_size = 1;

  static auto block_at(std::uint32_t addr) -> hal::flash_block {
    return {addr, 1};
  }

  static auto erase(std::uint32_t) -> async::sender auto {
    return async::just();
  }

  static auto program(std::uint32_t, std::span<std::byte const>)
    -> async::sender auto {
    return async::just();
  }

  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return hal::delay(1 * mock::ms) | async::let_value([=] {
             return hal::result_of([=]() -> hal::result<> {
               if (reads_left-- == 0 or addr + out.size() > stored.size()) {
                 return std::unexpected(hal::Error::nack);
               }
               std::ranges::copy(
                 std::as_bytes(std::span{stored}).subspan(addr, out.size()),
                 out.begin());
               return {};
             });
           });
  }
};

using lcd = hal::device::detail::mipi_dcs<mock::spi,
                                          mock::pin<'L', 'H'>{},
                                          mock::pin<'c', 'd'>{},
                                          hal::rgb565,
                                          100,
                                          40>;

constexpr hal::rgb565 white{0xFFFF};
constexpr hal::rgb565 black{0x0000};

constexpr std::uint32_t at = 77;

template <std::size_t N>
void store(std::uint8_t const (&bitmap)[N]) {
  stored.assign(at, 0xAA);
  stored.insert(stored.end(), bitmap, bitmap + N);
  reads_left = 1000;
  mock::reset();
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "the same bytes as from the program, cut at the edge"_test = [] {
    constexpr std::string_view s = "\u00E4\u00B0\u00FF ~\u20ACabcdefghijklmn";
    store(fonts::detail::spleen_6x12_bitmap);
    auto const x =
      mock::wait(lcd::text(3, 1, s, white, black, 1, fonts::spleen_6x12));
    auto const want = mock::wire;
    mock::reset();
    constexpr hal::device::stored_font<memory> font{
      {6, 12, true},
      at
    };
    auto const y = mock::wait(lcd::text(3, 1, s, white, black, 1, font));
    expect(x.has_value() and y.has_value() and *x == *y and *x == 99U);
    expect(mock::wire == want and want.size() > 16U * 12 * 6 * 4);
    expect(1000 - reads_left == 16_i); // one a character

    // Read ahead: the same, and sooner.
    auto const taken = [&](auto f) {
      reads_left       = 1000;
      auto const start = mock::clock::time;
      mock::reset();
      auto const r = mock::wait(lcd::text(3, 1, s, white, black, 1, f));
      expect(r.has_value() and mock::wire == want);
      expect(1000 - reads_left == 16_i);
      return (mock::clock::time - start).numerical_value_in(mock::ms);
    };
    auto ahead      = font;
    ahead.own_bus   = true;
    auto const slow = taken(font), fast = taken(ahead);
    expect(fast + 15U <= slow) << fast << slow; // all reads but the first
  };

  "a font with only some characters"_test = [] {
    store(fonts::detail::aileron_digits_32_bitmap);
    static_cast<void>(mock::wait(
      lcd::text(0, 0, "-7x\u00B0", white, black, 1, fonts::aileron_digits_32)));
    auto const want = mock::wire;
    mock::reset();
    constexpr hal::device::stored_font<memory> font{
      {22, 32, false, nullptr, fonts::aileron_digits_32.only},
      at
    };
    expect(mock::wait(lcd::text(0, 0, "-7x\u00B0", white, black, 1, font))
             .has_value());
    expect(mock::wire == want);
  };

  "a font larger than its room is refused"_test = [] {
    store(fonts::detail::spleen_6x12_bitmap);
    constexpr hal::device::stored_font<memory, 11> font{
      {6, 12, true},
      at
    };
    auto const r = mock::wait(lcd::text(0, 0, "a", white, black, 1, font));
    expect(not r and r.error() == hal::Error::denied and mock::wire.empty());
  };

  "a failed read ends the text"_test = [] {
    store(fonts::detail::spleen_6x12_bitmap);
    reads_left = 1;
    constexpr hal::device::stored_font<memory> font{
      {6, 12, true},
      at
    };
    auto const r = mock::wait(lcd::text(0, 0, "abc", white, black, 1, font));
    expect(not r and r.error() == hal::Error::nack);
    expect(mock::wire.ends_with("H") and
           std::ranges::count(mock::wire, 'L') == 1_i); // 'a' only

    // Read ahead: 'b' fails while 'a' is drawn, and chip select goes up.
    auto ahead    = font;
    ahead.own_bus = true;
    reads_left    = 1;
    mock::reset();
    auto const q = mock::wait(lcd::text(0, 0, "abc", white, black, 1, ahead));
    expect(not q and q.error() == hal::Error::nack);
    expect(mock::wire.ends_with("H") and
           std::ranges::count(mock::wire, 'L') == 1_i);
  };
}
