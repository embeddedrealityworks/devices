#pragma once

/// @defgroup bme280 BME280 temperature, pressure, humidity
/// Bosch BME280 temperature, pressure and humidity on I2C (0x76, or 0x77
/// with SDO high). init() checks the chip id, reads the factory trimming
/// and starts normal mode: x1 oversampling on all three, a sample every
/// 125 ms, no IIR filter. Each read is one 8-byte burst through Bosch's
/// integer compensation (datasheet 4.2.3, 8.2).
///
/// @code
/// using air = hal::device::bme280<hal::i2c<mcu::i2c1>>;
/// air::init(10 * ms);
/// auto t = air::temperature(10 * ms);     // millicelsius, also pressure(), humidity()
/// @endcode
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/sensor.hpp>

#include <mp-units/systems/si.h>

#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup bme280
/// @{

/// BME280 factory trimming (dig_T1... dig_H6).
struct bme280_calibration {
  std::uint16_t t1;
  std::int16_t  t2, t3;
  std::uint16_t p1;
  std::int16_t  p2, p3, p4, p5, p6, p7, p8, p9;
  std::uint8_t  h1;
  std::int16_t  h2;
  std::uint8_t  h3;
  std::int16_t  h4, h5;
  std::int8_t   h6;

  /// From registers 0x88..0xA1 (a) and 0xE1..0xE7 (b).
  static constexpr auto parse(std::array<std::uint8_t, 26> const &a, std::array<std::uint8_t, 7> const &b)
    -> bme280_calibration {
    auto u = [&](unsigned i) { return static_cast<std::uint16_t>(a[i] | a[i + 1] << 8U); };
    auto s = [&](unsigned i) { return static_cast<std::int16_t>(u(i)); };
    return {u(0), s(2), s(4), u(6), s(8), s(10), s(12), s(14), s(16), s(18), s(20), s(22), a[25],
            static_cast<std::int16_t>(b[0] | b[1] << 8U), b[2],
            // H4, H5: 12-bit signed, sharing E5's nibbles
            static_cast<std::int16_t>(static_cast<std::int8_t>(b[3]) * 16 | (b[4] & 0xF)),
            static_cast<std::int16_t>(static_cast<std::int8_t>(b[5]) * 16 | b[4] >> 4U),
            static_cast<std::int8_t>(b[6])};
  }

  /// t_fine from a raw temperature.
  [[nodiscard]] constexpr auto t_fine(std::int32_t adc) const -> std::int32_t {
    std::int32_t const v1 = (((adc >> 3) - (std::int32_t{t1} << 1)) * t2) >> 11;
    std::int32_t const d  = (adc >> 4) - std::int32_t{t1};
    std::int32_t const v2 = (((d * d) >> 12) * t3) >> 14;
    return v1 + v2;
  }
  /// Temperature in 0.01 °C.
  static constexpr auto centicelsius(std::int32_t fine) -> std::int32_t { return (fine * 5 + 128) >> 8; }
  /// Pressure in Pa / 256 (Q24.8); 0 for a zero divisor.
  [[nodiscard]] constexpr auto pressure_q8(std::int32_t adc, std::int32_t fine) const -> std::uint32_t {
    std::int64_t v1 = std::int64_t{fine} - 128000;
    std::int64_t v2 = v1 * v1 * p6;
    v2 += (v1 * p5) * (std::int64_t{1} << 17);
    v2 += std::int64_t{p4} * (std::int64_t{1} << 35);
    v1 = ((v1 * v1 * p3) >> 8) + (v1 * p2) * (std::int64_t{1} << 12);
    v1 = (((std::int64_t{1} << 47) + v1) * p1) >> 33;
    if (v1 == 0) {
      return 0;
    }
    std::int64_t p = 1'048'576 - adc;
    p              = ((p * (std::int64_t{1} << 31)) - v2) * 3125 / v1;
    v1             = (std::int64_t{p9} * (p >> 13) * (p >> 13)) >> 25;
    v2             = (std::int64_t{p8} * p) >> 19;
    return static_cast<std::uint32_t>(((p + v1 + v2) >> 8) + (std::int64_t{p7} << 4));
  }
  /// Relative humidity in % / 1024 (Q22.10).
  [[nodiscard]] constexpr auto humidity_q10(std::int32_t adc, std::int32_t fine) const -> std::uint32_t {
    std::int32_t v = fine - 76800;
    v = ((((adc << 14) - (std::int32_t{h4} << 20) - (std::int32_t{h5} * v)) + 16384) >> 15) *
        (((((((v * h6) >> 10) * (((v * std::int32_t{h3}) >> 11) + 32768)) >> 10) + 2097152) * h2 + 8192) >> 14);
    v -= ((((v >> 15) * (v >> 15)) >> 7) * std::int32_t{h1}) >> 4;
    v = v < 0 ? 0 : v > 419'430'400 ? 419'430'400 : v;
    return static_cast<std::uint32_t>(v >> 12);
  }
};

/// A BME280: a temperature_sensor, pressure_sensor and humidity_sensor.
/// @tparam I2c the bus.
/// @tparam Address 0x76 (SDO low) or 0x77.
template <i2c_bus I2c, std::uint8_t Address = 0x76>
struct bme280 {
  /// The trimming init() read.
  static inline bme280_calibration cal{};

  /// Checks the chip id (0x60, else Error::bus), reads the trimming, starts
  /// normal mode.
  static auto init(milliseconds t) -> result<> {
    auto const id = I2c{}.read_reg(Address, 0xD0, t);
    if (not id) {
      return std::unexpected(id.error());
    }
    if (*id != 0x60) {
      return std::unexpected(Error::bus);
    }
    std::array<std::uint8_t, 26> a{};
    std::array<std::uint8_t, 7>  b{};
    if (auto r = burst(0x88, a, t); not r) {
      return r;
    }
    if (auto r = burst(0xE1, b, t); not r) {
      return r;
    }
    cal = bme280_calibration::parse(a, b);
    // ctrl_hum lands only with the ctrl_meas write after it.
    for (auto [reg, v] : {std::array<std::uint8_t, 2>{0xF2, 0x01}, {0xF5, 0x40}, {0xF4, 0x27}}) {
      if (auto r = I2c{}.write_reg(Address, reg, v, t); not r) {
        return r;
      }
    }
    return {};
  }

  /// The temperature.
  static auto temperature(milliseconds t) -> result<millicelsius> {
    return sample(t).transform([](raw const &s) {
      return mp_units::delta<mp_units::si::milli<mp_units::si::degree_Celsius>>(
        bme280_calibration::centicelsius(cal.t_fine(s.t)) * 10);
    });
  }
  /// The pressure.
  static auto pressure(milliseconds t) -> result<pascals> {
    return sample(t).transform(
      [](raw const &s) { return (cal.pressure_q8(s.p, cal.t_fine(s.t)) >> 8U) * mp_units::si::pascal; });
  }
  /// The relative humidity.
  static auto humidity(milliseconds t) -> result<permille_rh> {
    return sample(t).transform([](raw const &s) {
      return static_cast<permille_rh>(cal.humidity_q10(s.h, cal.t_fine(s.t)) * 10U / 1024U);
    });
  }

private:
  struct raw {
    std::int32_t p, t, h;
  };
  static auto burst(std::uint8_t reg, std::span<std::uint8_t> rx, milliseconds t) -> result<> {
    std::array<std::uint8_t, 1> const tx{reg};
    return I2c{}.write_read(Address, tx, rx, t);
  }
  static auto sample(milliseconds t) -> result<raw> {
    std::array<std::uint8_t, 8> b{};
    if (auto r = burst(0xF7, b, t); not r) {
      return std::unexpected(r.error());
    }
    auto u20 = [&](unsigned i) { return static_cast<std::int32_t>(b[i] << 12U | b[i + 1] << 4U | b[i + 2] >> 4U); };
    return raw{u20(0), u20(3), static_cast<std::int32_t>(b[6] << 8U | b[7])};
  }
};

/// @}
} // namespace erworks::hal::device
