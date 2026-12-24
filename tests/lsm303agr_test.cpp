// The LSM303AGR on a mock I2C bus: WHO_AM_I checks, the control register
// writes, and the sample bursts with their scaling.
#include "mocks.hpp"

#include <hal/device/lsm303agr.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace hal = erworks::hal;

namespace {
// Register file per (address, register); reads after a burst address
// continue upwards.
std::map<std::pair<std::uint8_t, std::uint8_t>, std::uint8_t> regs;
std::vector<std::string>                                      writes;

using mock_i2c = mock::i2c_to<[](std::uint8_t                  addr,
                                 std::span<std::uint8_t const> tx,
                                 std::span<std::uint8_t> rx) -> hal::result<> {
  if (addr != 0x19 and addr != 0x1E) {
    return std::unexpected(hal::Error::nack);
  }
  if (tx.size() == 2) {
    regs[{addr, tx[0]}] = tx[1];
    writes.push_back(std::to_string(addr) + ":" + std::to_string(tx[0]) + "=" +
                     std::to_string(tx[1]));
  }
  auto reg = static_cast<std::uint8_t>(tx[0] & 0x7FU);
  for (auto &b : rx) {
    b = regs[{addr, reg++}];
  }
  return {};
}>;

using imu = hal::device::lsm303agr<mock_i2c>;

void ids() {
  regs.clear();
  writes.clear();
  regs[{0x19, 0x0F}] = 0x33;
  regs[{0x1E, 0x4F}] = 0x40;
}
} // namespace

auto main() -> int {
  using namespace boost::ut;
  using namespace erworks::hal::units;

  "init: both WHO_AM_I, then CTRL1/CTRL4 and CFG_A/CFG_C"_test = [] {
    ids();
    expect(mock::wait(imu::init()).has_value());
    // 0x57: 100 Hz, three axes; 0x88: BDU, HR; 0x80: temperature
    // compensation, 10 Hz, continuous; 0x10: BDU.
    expect(writes == std::vector<std::string>{"25:32=87", "25:35=136",
                                              "30:96=128", "30:98=16"});
  };

  "init: a wrong WHO_AM_I is another chip"_test = [] {
    ids();
    regs[{0x1E, 0x4F}] = 0x3D; // an LSM303DLHC-era magnetometer
    auto const r       = mock::wait(imu::init());
    expect(not r and r.error() == hal::Error::bus);
    expect(writes.empty());
  };

  "accel: a burst from OUT_X_L_A, 12 bits in mg"_test = [] {
    ids();
    // X 1000 mg, Y -16 mg, Z 0, left-justified by 4 bits.
    std::array<std::uint8_t, 6> const out{0x80, 0x3E, 0x00, 0xFF, 0x00, 0x00};
    for (std::uint8_t i = 0; i < 6; ++i) {
      regs[{0x19, static_cast<std::uint8_t>(0x28 + i)}] = out[i];
    }
    auto const a = mock::wait(imu::accel());
    expect(a.has_value() and a->x == 1000 and a->y == -16 and a->z == 0);
    static_assert(hal::accelerometer<imu> and hal::magnetometer<imu>);
    auto const s = mock::wait(imu::acceleration());
    auto       v = [](auto q) {
      return q.numerical_value_in(q.unit);
    };
    expect(s.has_value() and v(s->x) == 9806 and v(s->y) == -156 and
           v(s->z) == 0); // mg x 9.80665
  };

  "mag: a burst from OUTX_L_REG_M, raw counts"_test = [] {
    ids();
    std::array<std::uint8_t, 6> const out{0x01, 0x00, 0xFE, 0xFF, 0x34, 0x12};
    for (std::uint8_t i = 0; i < 6; ++i) {
      regs[{0x1E, static_cast<std::uint8_t>(0x68 + i)}] = out[i];
    }
    auto const m = mock::wait(imu::mag());
    expect(m.has_value() and m->x == 1 and m->y == -2 and m->z == 0x1234);
    auto const f = mock::wait(imu::magnetic_field());
    auto       v = [](auto q) {
      return q.numerical_value_in(q.unit);
    };
    expect(f.has_value() and v(f->x) == 150 and v(f->y) == -300 and
           v(f->z) == 699'000); // 150 nT a count
  };
}
