// The DS18B20 on a scripted 1-Wire bus: the command bytes, the conversion
// wait, the scratchpad CRC and the 1/16 °C scaling.
#include <hal/device/ds18b20.hpp>

#include "mocks.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
std::vector<std::uint8_t> sent; // bytes written, a reset as 0x100
std::vector<int>          wire_log;
unsigned                  busy_bits = 0; // read_bit() 0s while converting
std::deque<std::uint8_t>  pad;           // the scratchpad, read back
bool                      present  = true;
unsigned                  bit_n    = 0;
std::uint8_t              byte_out = 0;

struct bus : hal::onewire_base {
  static auto reset(hal::milliseconds) -> hal::result<> {
    wire_log.push_back(0x100);
    return present ? hal::result<>{} : std::unexpected(hal::Error::absent);
  }

  static void write_bit(bool b) {
    byte_out = static_cast<std::uint8_t>(byte_out | (b ? 1U : 0U) << bit_n);
    if (++bit_n == 8) {
      wire_log.push_back(byte_out);
      bit_n = byte_out = 0;
    }
  }

  static auto read_bit() -> bool {
    if (busy_bits > 0) {
      --busy_bits;
      return false;
    }
    if (pad.empty() or wire_log.back() != 0xBE) {
      return true; // idle line, and the end of the conversion
    }
    bool const b = (pad.front() >> bit_n & 1U) != 0;
    if (++bit_n == 8) {
      pad.pop_front();
      bit_n = 0;
    }
    return b;
  }
};

using probe = hal::device::ds18b20<bus>;
static_assert(hal::temperature_sensor<probe>);

void scratchpad(std::int16_t raw) {
  std::array<std::uint8_t, 9> p{static_cast<std::uint8_t>(raw),
                                static_cast<std::uint8_t>(raw >> 8),
                                0x4B,
                                0x46,
                                0x7F,
                                0xFF,
                                0x0C,
                                0x10,
                                0};
  p[8] = hal::onewire_base::crc8(std::span{p}.first(8));
  pad.assign(p.begin(), p.end());
  wire_log.clear();
  present   = true;
  busy_bits = 5;
  bit_n     = 0;
}

auto mc(hal::result<hal::millicelsius> r) {
  return r->numerical_value_in(r->unit);
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "skip ROM, convert, wait, read scratchpad"_test = [] {
    scratchpad(0x0191); // 25.0625 °C, the datasheet's example
    expect(mc(mock::wait(probe::temperature())) == 25062_i);
    expect(wire_log == std::vector<int>{0x100, 0xCC, 0x44, 0x100, 0xCC, 0xBE});
    expect(busy_bits == 0_u);
  };

  "negative: -10.125 °C"_test = [] {
    scratchpad(static_cast<std::int16_t>(0xFF5E));
    expect(mc(mock::wait(probe::temperature())) == -10125_i);
  };

  "a bad CRC, an empty bus, a stuck conversion"_test = [] {
    scratchpad(0x0191);
    pad[3] ^= 1;
    expect(mock::wait(probe::temperature()).error() == hal::Error::bus);
    scratchpad(0x0191);
    pad.assign(9, 0xFF); // nobody drives the line
    expect(mock::wait(probe::temperature()).error() == hal::Error::bus);
    scratchpad(0x0191);
    present = false;
    expect(mock::wait(probe::temperature()).error() == hal::Error::absent);
    scratchpad(0x0191);
    busy_bits = ~0U;
    expect(mock::wait(probe::temperature(), 50 * ms).error() ==
           hal::Error::timeout);
  };
}
