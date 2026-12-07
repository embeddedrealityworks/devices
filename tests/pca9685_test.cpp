// The PCA9685 on a mock I2C bus: the prescaler, the init writes, channel
// registers and the full-on / full-off bits.
#include "mocks.hpp"

#include <hal/device/pca9685.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;
using bytes = std::vector<std::uint8_t>;

namespace {
using servo = hal::device::pca9685<mock::i2c, mock::clock, 50 * Hz>;
using leds  = hal::device::pca9685<mock::i2c, mock::clock, 1'000 * Hz, 0x41>;
static_assert(servo::prescale == 121); // datasheet example: 50 Hz -> 121 (0x79)
static_assert(leds::prescale == 5);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: sleep + AI, prescale, wake, totem pole"_test = [] {
    mock::reset();
    expect(servo::init(10 * ms).has_value());
    expect(mock::to == 0x40);
    expect(mock::sent == std::vector<bytes>{{0x00, 0x30}, {0xFE, 121}, {0x00, 0x20}, {0x01, 0x04}});
  };

  "duty: ON 0, OFF counts, at LED0 + 4 x channel"_test = [] {
    mock::reset();
    expect(leds::duty(1, 250, 10 * ms).has_value()); // 1024 counts
    expect(mock::to == 0x41);
    expect(mock::sent == std::vector<bytes>{{0x0A, 0x00, 0x00, 0x00, 0x04}});
  };

  "duty: 0 is full off, 1000 (and over) full on"_test = [] {
    mock::reset();
    expect(servo::duty(15, 0, 10 * ms).has_value());
    expect(servo::duty(0, 1200, 10 * ms).has_value());
    expect(mock::sent[0] == bytes{0x42, 0x00, 0x00, 0x00, 0x10});
    expect(mock::sent[1] == bytes{0x06, 0x00, 0x10, 0x00, 0x00});
    expect(not servo::duty(16, 500, 10 * ms).has_value());
  };
}
