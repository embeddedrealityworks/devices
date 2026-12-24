// WS2812 on a mock SPI bus: each data bit as 1000 or 1110, G R B order,
// the latch zeros, the length check.
#include "mocks.hpp"

#include <hal/device/ws2812.hpp>

#include <boost/ut.hpp>

#include <array>
#include <string>

namespace hal = erworks::hal;
using namespace hal::units;
using mock::wire;

namespace {
using strip = hal::device::ws2812<mock::spi, 2>;
static_assert(hal::led_strip<strip>);
const std::string zeros(2 * strip::latch, '0');
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "one LED: G, R, B, two data bits a byte, then the latch"_test = [] {
    mock::reset();
    std::array<hal::rgb888, 1> const led{{{.r = 0x80, .g = 0xFF, .b = 0x01}}};
    expect(mock::wait(strip{}.write(led)).has_value());
    // G 0xFF: 1110 x 8 = EE EE EE EE; R 0x80: E8 88 88 88; B 0x01: 88 88 88 8E.
    expect(wire == "EEEEEEEE"
                   "E8888888"
                   "8888888E" +
                     zeros)
      << wire;
  };

  "no LEDs is a latch only; more than N is refused"_test = [] {
    mock::reset();
    expect(mock::wait(strip{}.write({})).has_value());
    expect(wire == zeros);
    mock::reset();
    std::array<hal::rgb888, 3> const three{};
    auto const                       r = mock::wait(strip{}.write(three));
    expect(not r and r.error() == hal::Error::bus);
    expect(wire.empty());
  };
}
