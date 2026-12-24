#pragma once

/// @defgroup bme280 BME280 temperature, pressure, humidity
/// Bosch BME280 temperature, pressure and humidity on I2C (0x76, or 0x77
/// with SDO high). init() checks the chip id, reads the factory trimming
/// and starts normal mode: x1 oversampling on all three, a sample every
/// 125 ms, no IIR filter. Each read is one 8-byte burst through Bosch's
/// integer compensation (datasheet 4.2.3, 8.2).
///
/// @code
/// // bus: a hal::i2c, such as stm32hal's i2c_controller
/// using air = hal::device::bme280<bus>;
/// air::init() | async::seq(air::temperature()) |
///   async::then([](hal::millicelsius t) {});
/// // also pressure(), humidity()
/// @endcode
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/sensor.hpp>

#include <mp-units/systems/si.h>

#include <async/concepts.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

#include <array>
#include <cstddef>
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
  static constexpr auto parse(std::array<std::byte, 26> const &a,
                              std::array<std::byte, 7> const  &raw_b)
    -> bme280_calibration {
    auto b = [&](unsigned i) {
      return std::to_integer<std::uint8_t>(raw_b[i]);
    };
    auto u = [&](unsigned i) {
      return static_cast<std::uint16_t>(std::to_integer<unsigned>(a[i]) |
                                        std::to_integer<unsigned>(a[i + 1])
                                          << 8U);
    };
    auto s = [&](unsigned i) {
      return static_cast<std::int16_t>(u(i));
    };
    return {u(0), s(2), s(4), u(6), s(8), s(10), s(12), s(14), s(16), s(18),
            s(20), s(22), std::to_integer<std::uint8_t>(a[25]),
            static_cast<std::int16_t>(b(0) | b(1) << 8U), b(2),
            // H4, H5: 12-bit signed, sharing E5's nibbles
            static_cast<std::int16_t>(static_cast<std::int8_t>(b(3)) * 16 |
                                      (b(4) & 0xF)),
            static_cast<std::int16_t>(static_cast<std::int8_t>(b(5)) * 16 |
                                      b(4) >> 4U),
            static_cast<std::int8_t>(b(6))};
  }

  /// t_fine from a raw temperature.
  [[nodiscard]] constexpr auto t_fine(std::int32_t adc) const -> std::int32_t {
    std::int32_t const v1 = (((adc >> 3) - (std::int32_t{t1} << 1)) * t2) >> 11;
    std::int32_t const d  = (adc >> 4) - std::int32_t{t1};
    std::int32_t const v2 = (((d * d) >> 12) * t3) >> 14;
    return v1 + v2;
  }

  /// Temperature in 0.01 °C.
  static constexpr auto centicelsius(std::int32_t fine) -> std::int32_t {
    return (fine * 5 + 128) >> 8;
  }

  /// Pressure in Pa / 256 (Q24.8); 0 for a zero divisor.
  [[nodiscard]] constexpr auto pressure_q8(std::int32_t adc,
                                           std::int32_t fine) const
    -> std::uint32_t {
    std::int64_t v1  = std::int64_t{fine} - 128'000;
    std::int64_t v2  = v1 * v1 * p6;
    v2              += (v1 * p5) * (std::int64_t{1} << 17);
    v2              += std::int64_t{p4} * (std::int64_t{1} << 35);
    v1 = ((v1 * v1 * p3) >> 8) + (v1 * p2) * (std::int64_t{1} << 12);
    v1 = (((std::int64_t{1} << 47) + v1) * p1) >> 33;
    if (v1 == 0) {
      return 0;
    }
    std::int64_t p = 1'048'576 - adc;
    p              = ((p * (std::int64_t{1} << 31)) - v2) * 3125 / v1;
    v1             = (std::int64_t{p9} * (p >> 13) * (p >> 13)) >> 25;
    v2             = (std::int64_t{p8} * p) >> 19;
    return static_cast<std::uint32_t>(((p + v1 + v2) >> 8) +
                                      (std::int64_t{p7} << 4));
  }

  /// Relative humidity in % / 1024 (Q22.10).
  [[nodiscard]] constexpr auto humidity_q10(std::int32_t adc,
                                            std::int32_t fine) const
    -> std::uint32_t {
    std::int32_t v = fine - 76800;
    v =
      ((((adc << 14) - (std::int32_t{h4} << 20) - (std::int32_t{h5} * v)) +
        16384) >>
       15) *
      (((((((v * h6) >> 10) * (((v * std::int32_t{h3}) >> 11) + 32768)) >> 10) +
         2'097'152) *
          h2 +
        8192) >>
       14);
    v -= ((((v >> 15) * (v >> 15)) >> 7) * std::int32_t{h1}) >> 4;
    v  = v < 0 ? 0 : v > 419'430'400 ? 419'430'400 : v;
    return static_cast<std::uint32_t>(v >> 12);
  }
};

/// A BME280: a temperature_sensor, pressure_sensor and humidity_sensor.
/// @tparam I2c the bus.
/// @tparam Address 0x76 (SDO low) or 0x77.
template <i2c_driver I2c, std::uint8_t Address = 0x76>
struct bme280 {
  /// The trimming init() read.
  static inline bme280_calibration cal{};

  /// Checks the chip id (0x60, else Error::bus), reads the trimming, starts
  /// normal mode.
  static auto init() -> async::sender auto {
    // ctrl_hum lands only with the ctrl_meas write after it.
    constexpr std::array<std::array<std::uint8_t, 2>, 3> normal_mode{
      {{ctrl_hum, 0x01}, {config, 0x40}, {ctrl_meas, 0x27}}
    };
    return detail::i2c_expect<I2c>(Address, id, chip_id) |
           async::seq(read_calibration()) |
           async::seq(detail::i2c_write_registers<I2c>(Address, normal_mode));
  }

  /// The temperature: completes with millicelsius.
  static auto temperature() -> async::sender auto {
    return sample() | async::then([](raw const &s) -> millicelsius {
             return mp_units::delta<
               mp_units::si::milli<mp_units::si::degree_Celsius>>(
               bme280_calibration::centicelsius(cal.t_fine(s.t)) * 10);
           });
  }

  /// The pressure: completes with pascals.
  static auto pressure() -> async::sender auto {
    return sample() | async::then([](raw const &s) -> pascals {
             return (cal.pressure_q8(s.p, cal.t_fine(s.t)) >> 8U) *
                    mp_units::si::pascal;
           });
  }

  /// The relative humidity: completes with permille_rh.
  static auto humidity() -> async::sender auto {
    return sample() | async::then([](raw const &s) {
             return static_cast<permille_rh>(
               cal.humidity_q10(s.h, cal.t_fine(s.t)) * 10U / 1024U);
           });
  }

private:
  static constexpr std::uint8_t id = 0xD0, chip_id = 0x60, calibration_a = 0x88,
                                calibration_b = 0xE1, ctrl_hum = 0xF2,
                                ctrl_meas = 0xF4, config = 0xF5, samples = 0xF7;

  struct raw {
    std::int32_t p, t, h;
  };

  static auto read_calibration() -> async::sender auto {
    return detail::i2c_read<I2c, 26>(Address, calibration_a) |
           async::let_value([](auto const &a) {
             return detail::i2c_read<I2c, 7>(Address, calibration_b) |
                    async::then([&a](auto const &b) {
                      cal = bme280_calibration::parse(a, b);
                    });
           });
  }

  static auto sample() -> async::sender auto {
    return detail::i2c_read<I2c, 8>(Address, samples) |
           async::then([](auto const &b) {
             auto at = [&](unsigned i) {
               return std::to_integer<std::uint32_t>(b[i]);
             };
             auto u20 = [&](unsigned i) {
               return static_cast<std::int32_t>(at(i) << 12U | at(i + 1) << 4U |
                                                at(i + 2) >> 4U);
             };
             return raw{u20(0), u20(3),
                        static_cast<std::int32_t>(at(6) << 8U | at(7))};
           });
  }
};

/// @}
} // namespace erworks::hal::device
