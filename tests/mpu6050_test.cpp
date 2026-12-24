// The MPU-6050 on a register-file I2C: WHO_AM_I, the setup writes, and the
// big-endian bursts with their scaling.
#include "mocks.hpp"

#include <hal/device/mpu6050.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <vector>

namespace hal = erworks::hal;
using namespace mp_units::si::unit_symbols;

namespace {
std::map<std::uint8_t, std::uint8_t>     regs;
std::vector<std::array<std::uint8_t, 2>> writes;

using mock_i2c = mock::i2c_to<[](std::uint8_t                  addr,
                                 std::span<std::uint8_t const> tx,
                                 std::span<std::uint8_t> rx) -> hal::result<> {
  if (addr != 0x68) {
    return std::unexpected(hal::Error::nack);
  }
  if (tx.size() == 2) {
    writes.push_back({tx[0], tx[1]});
  }
  auto r = tx[0];
  for (auto &b : rx) {
    b = regs[r++];
  }
  return {};
}>;
using imu      = hal::device::mpu6050<mock_i2c>;
static_assert(hal::accelerometer<imu> and hal::gyroscope<imu> and
              hal::temperature_sensor<imu>);

void put(std::uint8_t r, std::int16_t v) {
  regs[r]     = static_cast<std::uint8_t>(static_cast<std::uint16_t>(v) >> 8U);
  regs[r + 1] = static_cast<std::uint8_t>(v);
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: WHO_AM_I, then wake, filter, ranges"_test = [] {
    regs.clear();
    writes.clear();
    regs[0x75] = 0x68;
    expect(mock::wait(imu::init()).has_value());
    expect(writes == std::vector<std::array<std::uint8_t, 2>>{
                       {0x6B, 0x01},
                       {0x1A, 0x03},
                       {0x1B,    0},
                       {0x1C,    0}
    });
    regs[0x75] = 0x70; // an MPU-6500
    writes.clear();
    expect(mock::wait(imu::init()).error() == hal::Error::bus and
           writes.empty());
  };

  "acceleration: 16384 counts a g"_test = [] {
    put(0x3B, 16384);
    put(0x3D, -8192);
    put(0x3F, 0);
    auto const a = mock::wait(imu::acceleration());
    auto       v = [](auto q) {
      return q.numerical_value_in(q.unit);
    };
    expect(v(a->x) == 9806_i and v(a->y) == -4903_i and v(a->z) == 0_i);
  };

  "angular rate: 131 counts a degree per second"_test = [] {
    put(0x43, 131);
    put(0x45, -32768);
    put(0x47, 1);
    auto const g = mock::wait(imu::angular_rate());
    auto       v = [](auto q) {
      return q.numerical_value_in(q.unit);
    };
    expect(v(g->x) == 1000_i and v(g->y) == -250'137_i and v(g->z) == 7_i);
  };

  "temperature: count / 340 + 36.53"_test = [] {
    put(0x41, -3400); // 26.53 °C
    expect(mock::wait(imu::temperature())
             ->numerical_value_in(
               mp_units::si::milli<mp_units::si::degree_Celsius>) == 26530_i);
  };
}
