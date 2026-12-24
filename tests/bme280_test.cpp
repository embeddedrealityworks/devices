// The BME280 on a register-file I2C: id check, trimming parse, the mode
// writes, and the compensation against Bosch's worked example and its
// floating-point humidity formula.
#include "mocks.hpp"

#include <hal/device/bme280.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cmath>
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
  if (addr != 0x76) {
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
using air      = hal::device::bme280<mock_i2c>;
static_assert(hal::temperature_sensor<air> and hal::pressure_sensor<air> and
              hal::humidity_sensor<air>);

// Bosch's example trimming (BMP280 datasheet 3.12) and typical humidity values.
constexpr hal::device::bme280_calibration example{
  27504, 26435,  -1000, 36477, -10685, 3024, 2855, 140, -7,
  15500, -14600, 6000,  75,    362,    0,    313,  -50, 30};

void load(hal::device::bme280_calibration const &c) {
  regs.clear();
  writes.clear();
  regs[0xD0] = 0x60;
  auto put16 = [](std::uint8_t r, int v) {
    regs[r]     = static_cast<std::uint8_t>(v);
    regs[r + 1] = static_cast<std::uint8_t>(static_cast<unsigned>(v) >> 8U);
  };
  int const words[] = {c.t1, c.t2, c.t3, c.p1, c.p2, c.p3,
                       c.p4, c.p5, c.p6, c.p7, c.p8, c.p9};
  for (unsigned i = 0; i < 12; ++i) {
    put16(static_cast<std::uint8_t>(0x88 + 2 * i), words[i]);
  }
  regs[0xA1] = c.h1;
  put16(0xE1, c.h2);
  regs[0xE3] = c.h3;
  regs[0xE4] = static_cast<std::uint8_t>(c.h4 >> 4);
  regs[0xE5] = static_cast<std::uint8_t>((c.h4 & 0xF) | (c.h5 & 0xF) << 4);
  regs[0xE6] = static_cast<std::uint8_t>(c.h5 >> 4);
  regs[0xE7] = static_cast<std::uint8_t>(c.h6);
}

void sample(std::int32_t p, std::int32_t t, std::int32_t h) {
  std::uint8_t const b[] = {std::uint8_t(p >> 12), std::uint8_t(p >> 4),
                            std::uint8_t(p << 4),  std::uint8_t(t >> 12),
                            std::uint8_t(t >> 4),  std::uint8_t(t << 4),
                            std::uint8_t(h >> 8),  std::uint8_t(h)};
  for (unsigned i = 0; i < 8; ++i) {
    regs[static_cast<std::uint8_t>(0xF7 + i)] = b[i];
  }
}

// Bosch's double-precision humidity (BME280 datasheet 8.1), in permille.
auto humidity_ref(hal::device::bme280_calibration const &c,
                  double                                 fine,
                  double                                 adc) -> double {
  double h = fine - 76800.0;
  h        = (adc - (c.h4 * 64.0 + c.h5 / 16384.0 * h)) *
             (c.h2 / 65536.0 *
              (1.0 + c.h6 / 67108864.0 * h * (1.0 + c.h3 / 67108864.0 * h)));
  h        = h * (1.0 - c.h1 * h / 524288.0);
  return std::clamp(h, 0.0, 100.0) * 10.0;
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: id, trimming, ctrl_hum before ctrl_meas"_test = [] {
    load(example);
    expect(mock::wait(air::init()).has_value());
    auto const &c = air::cal;
    expect(c.t1 == 27504 and c.t3 == -1000 and c.p9 == 6000 and c.h1 == 75 and
           c.h2 == 362);
    expect(c.h4 == 313_i and c.h5 == -50_i and
           c.h6 == 30_i); // the shared nibbles
    expect(writes == std::vector<std::array<std::uint8_t, 2>>{
                       {0xF2, 0x01},
                       {0xF5, 0x40},
                       {0xF4, 0x27}
    });
  };

  "init: another chip id"_test = [] {
    load(example);
    regs[0xD0] = 0x58; // a BMP280
    expect(mock::wait(air::init()).error() == hal::Error::bus);
    expect(writes.empty());
  };

  "temperature and pressure: Bosch's example"_test = [] {
    load(example);
    expect(mock::wait(air::init()).has_value());
    sample(415'148, 519'888, 0);
    expect(mock::wait(air::temperature())
             ->numerical_value_in(
               mp_units::si::milli<mp_units::si::degree_Celsius>) == 25080_i);
    expect(mock::wait(air::pressure())->numerical_value_in(Pa) == 100'653_u);
  };

  "humidity: within 0.1 % of the float formula"_test = [] {
    load(example);
    expect(mock::wait(air::init()).has_value());
    for (std::int32_t adc_h : {0, 20000, 27000, 30000, 36000, 60000}) {
      sample(415'148, 519'888, adc_h);
      double const ref = humidity_ref(example, air::cal.t_fine(519'888), adc_h);
      double const got = *mock::wait(air::humidity());
      expect(std::abs(got - ref) <= 1.0) << adc_h << got << ref;
    }
  };

  "a bus error"_test = [] {
    expect(not mock::wait(hal::device::bme280<mock_i2c, 0x77>::temperature()));
  };
}
