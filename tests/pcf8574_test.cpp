// The PCF8574 on a mock I2C bus: the port bytes as they are, no register.
#include "mocks.hpp"

#include <hal/device/pcf8574.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using bytes   = std::vector<std::uint8_t>;

auto main() -> int {
  using namespace boost::ut;
  using port  = hal::device::pcf8574<mock::i2c>;
  using porta = hal::device::pcf8574<mock::i2c, 0x3F>;

  "write: one state, or several in one transfer"_test = [] {
    mock::reset();
    expect(mock::wait(port::write(0xFE)).has_value());
    expect(mock::to == 0x20);
    expect(mock::wait(porta::write(0x01, 0x80, 0xFF)).has_value());
    expect(mock::to == 0x3F);
    expect(mock::sent == std::vector<bytes>{
                           {0xFE},
                           {0x01, 0x80, 0xFF}
    });
  };

  "read: the pins, nothing written"_test = [] {
    mock::reset();
    mock::replies = {{0xA5}};
    auto const r  = mock::wait(port::read());
    expect(r.has_value() and *r == 0xA5);
    expect(mock::sent.empty());
  };

  "nobody there"_test = [] {
    mock::reset();
    mock::outcome = std::unexpected(hal::Error::nack);
    expect(mock::wait(port::write(0)).error() == hal::Error::nack);
    expect(mock::wait(port::read()).error() == hal::Error::nack);
  };
}
