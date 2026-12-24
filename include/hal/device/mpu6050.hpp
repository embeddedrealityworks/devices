#pragma once

/// @defgroup mpu6050 MPU-6050 accelerometer, gyroscope
/// InvenSense MPU-6050 accelerometer and gyroscope on I2C (0x68, or 0x69
/// with AD0 high). init() checks WHO_AM_I, wakes it on the X gyro's PLL and
/// sets +-2 g, +-250 °/s and the 44 Hz low-pass filter. Each read is one
/// big-endian burst from ACCEL_XOUT_H (0x3B).
///
/// @code
/// using imu = hal::device::mpu6050<bus>; // bus: a hal::i2c
/// imu::init();
/// // completes with mm/s² on three axes; also angular_rate(), temperature()
/// imu::acceleration();
/// @endcode
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/sensor.hpp>

#include <mp-units/systems/si.h>

#include <async/concepts.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup mpu6050
/// @{

/// An MPU-6050: an accelerometer, gyroscope and temperature_sensor.
/// @tparam I2c the bus.
/// @tparam Address 0x68 (AD0 low) or 0x69.
template <i2c_driver I2c, std::uint8_t Address = 0x68>
struct mpu6050 {
  /// WHO_AM_I (0x68 whatever AD0, else Error::bus), then PWR_MGMT_1 (awake,
  /// PLL), CONFIG (DLPF 3), GYRO_CONFIG and ACCEL_CONFIG (smallest ranges).
  static auto init() -> async::sender auto {
    constexpr std::array<std::array<std::uint8_t, 2>, 4> settings{
      {{0x6B, 0x01}, {0x1A, 0x03}, {0x1B, 0x00}, {0x1C, 0x00}}
    };
    return detail::i2c_expect<I2c>(Address, 0x75, 0x68, Error::bus, 0x7E) |
           async::seq(detail::i2c_write_registers<I2c>(Address, settings));
  }

  /// Acceleration, gravity included: 16384 counts a g.
  static auto acceleration() -> async::sender auto {
    return words<3>(0x3B) | async::then([](auto const &w) {
             auto mm = [](std::int32_t c) {
               return static_cast<std::int32_t>(std::int64_t{c} * 980'665 /
                                                1'638'400) *
                      (mp_units::si::milli<mp_units::si::metre> /
                       (mp_units::si::second * mp_units::si::second));
             };
             return vec3<mm_per_s2>{mm(w[0]), mm(w[1]), mm(w[2])};
           });
  }

  /// Angular rate: 131 counts a °/s.
  static auto angular_rate() -> async::sender auto {
    return words<3>(0x43) | async::then([](auto const &w) {
             auto md = [](std::int32_t c) {
               return c * 1000 / 131 *
                      (mp_units::si::milli<mp_units::si::degree> /
                       mp_units::si::second);
             };
             return vec3<mdeg_per_s>{md(w[0]), md(w[1]), md(w[2])};
           });
  }

  /// The die temperature: count / 340 + 36.53 °C.
  static auto temperature() -> async::sender auto {
    return words<1>(0x41) | async::then([](auto const &w) -> millicelsius {
             return mp_units::delta<
               mp_units::si::milli<mp_units::si::degree_Celsius>>(
               w[0] * 1000 / 340 + 36530);
           });
  }

private:
  template <unsigned N>
  static auto words(std::uint8_t reg) -> async::sender auto {
    return detail::i2c_read<I2c, std::size_t{2} * N>(Address, reg) |
           async::then([](auto const &rx) {
             std::array<std::int32_t, N> w{};
             for (unsigned i = 0; i < N; ++i) {
               w[i] = static_cast<std::int16_t>(detail::u8(rx[2 * i]) << 8U |
                                                detail::u8(rx[2 * i + 1]));
             }
             return w;
           });
  }
};

/// @}
} // namespace erworks::hal::device
