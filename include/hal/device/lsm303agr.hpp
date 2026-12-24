#pragma once

/// @defgroup lsm303agr LSM303AGR accelerometer, magnetometer
/// LSM303AGR accelerometer and magnetometer on I2C (STM32F3-Discovery
/// MB1035E): the accelerometer at 0x19, the magnetometer at 0x1E. Their
/// control registers are groov groups; the samples are one six-byte burst.
///
/// @code
/// using imu = hal::device::lsm303agr<bus>; // bus: a hal::i2c
/// imu::init();  // checks WHO_AM_I, 100 Hz, continuous
/// imu::accel(); // completes with mg, +-2 g
/// imu::mag();   // completes with counts of 1.5 mgauss
/// imu::acceleration();   // hal::accelerometer
/// imu::magnetic_field(); // hal::magnetometer
/// @endcode
#include <hal/device/detail/bus.hpp>
#include <hal/device/detail/groov_bus.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/sensor.hpp>

#include <async/concepts.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>
#include <groov/groov.hpp>

#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup lsm303agr
/// @{

namespace lsm303agr_detail {
  using u8 = std::uint8_t;

  template <typename Bus>
  using accel =
    groov::group<"lsm303agr_a",
                 Bus,
                 // ODR 5 (100 Hz), low power off, the three axes on.
                 groov::reg<"ctrl1",
                            u8,
                            0x20,
                            groov::w::replace,
                            groov::field<"odr", u8, 7, 4>,
                            groov::field<"lpen", bool, 3, 3>,
                            groov::field<"axes", u8, 2, 0>>,
                 // Block update (no half-old samples), +-2 g, 12-bit high
                 // resolution.
                 groov::reg<"ctrl4",
                            u8,
                            0x23,
                            groov::w::replace,
                            groov::field<"bdu", bool, 7, 7>,
                            groov::field<"ble", bool, 6, 6>,
                            groov::field<"fs", u8, 5, 4>,
                            groov::field<"hr", bool, 3, 3>,
                            groov::field<"st", u8, 2, 1>,
                            groov::field<"spi3w", bool, 0, 0>>>;

  template <typename Bus>
  using mag = groov::group<"lsm303agr_m",
                           Bus,
                           // Temperature compensation, 10 Hz, continuous mode.
                           groov::reg<"cfg_a",
                                      u8,
                                      0x60,
                                      groov::w::replace,
                                      groov::field<"comp_temp", bool, 7, 7>,
                                      groov::field<"reboot", bool, 6, 6>,
                                      groov::field<"soft_rst", bool, 5, 5>,
                                      groov::field<"lp", bool, 4, 4>,
                                      groov::field<"odr", u8, 3, 2>,
                                      groov::field<"md", u8, 1, 0>>,
                           groov::reg<"cfg_c",
                                      u8,
                                      0x62,
                                      groov::w::replace,
                                      groov::field<"int_on_pin", bool, 6, 6>,
                                      groov::field<"i2c_dis", bool, 5, 5>,
                                      groov::field<"bdu", bool, 4, 4>,
                                      groov::field<"ble", bool, 3, 3>,
                                      groov::field<"self_test", bool, 1, 1>,
                                      groov::field<"drdy_on_pin", bool, 0, 0>>>;
} // namespace lsm303agr_detail

/// An LSM303AGR: a hal::accelerometer and hal::magnetometer.
/// @tparam I2c the bus.
template <i2c_driver I2c>
struct lsm303agr {
  static constexpr std::uint8_t accel_address = 0x19;
  static constexpr std::uint8_t mag_address   = 0x1E;

  static constexpr auto accel_regs =
    lsm303agr_detail::accel<detail::i2c_regs<I2c, accel_address>>{};
  static constexpr auto mag_regs =
    lsm303agr_detail::mag<detail::i2c_regs<I2c, mag_address>>{};

  /// Both parts answer with their WHO_AM_I (else Error::bus: another chip);
  /// then 100 Hz accelerometer, 10 Hz magnetometer, both continuous.
  static auto init() -> async::sender auto {
    using namespace groov::literals;
    return detail::i2c_expect<I2c>(accel_address, 0x0F, 0x33) |
           async::seq(detail::i2c_expect<I2c>(mag_address, 0x4F, 0x40)) |
           async::seq(groov::write(accel_regs(
             "ctrl1.odr"_f = 5, "ctrl1.lpen"_f = false, "ctrl1.axes"_f = 7))) |
           async::seq(groov::write(accel_regs(
             "ctrl4.bdu"_f = true, "ctrl4.ble"_f = false, "ctrl4.fs"_f = 0,
             "ctrl4.hr"_f = true, "ctrl4.st"_f = 0, "ctrl4.spi3w"_f = false))) |
           async::seq(groov::write(
             mag_regs("cfg_a.comp_temp"_f = true, "cfg_a.reboot"_f = false,
                      "cfg_a.soft_rst"_f = false, "cfg_a.lp"_f = false,
                      "cfg_a.odr"_f = 0, "cfg_a.md"_f = 0))) |
           async::seq(groov::write(mag_regs(
             "cfg_c.int_on_pin"_f = false, "cfg_c.i2c_dis"_f = false,
             "cfg_c.bdu"_f = true, "cfg_c.ble"_f = false,
             "cfg_c.self_test"_f = false, "cfg_c.drdy_on_pin"_f = false)));
  }

  /// Completes with the acceleration in mg (high resolution: 12 bits
  /// left-justified, 1 mg a count at +-2 g).
  static auto accel() -> async::sender auto {
    // OUT_X_L_A, bit 7 for address auto-increment.
    return burst(accel_address, 0x28 | 0x80) | async::then([](xyz const &r) {
             auto const mg = [](std::int16_t v) {
               return static_cast<std::int16_t>(v >> 4);
             };
             return xyz{mg(r.x), mg(r.y), mg(r.z)};
           });
  }

  /// Completes with the magnetic field in counts of 1.5 mgauss.
  static auto mag() -> async::sender auto {
    return burst(mag_address, 0x68); // OUTX_L_REG_M; increments by itself
  }

  /// Acceleration in mm/s²: a hal::accelerometer.
  static auto acceleration() -> async::sender auto {
    return accel() | async::then([](xyz const &a) {
             auto mm = [](std::int32_t mg) {
               return mg * 980'665 / 100'000 *
                      (mp_units::si::milli<mp_units::si::metre> /
                       (mp_units::si::second * mp_units::si::second));
             };
             return vec3<mm_per_s2>{mm(a.x), mm(a.y), mm(a.z)};
           });
  }

  /// The magnetic field in nT (150 a count): a hal::magnetometer.
  static auto magnetic_field() -> async::sender auto {
    return mag() | async::then([](xyz const &m) {
             auto nt = [](std::int32_t c) {
               return c * 150 * mp_units::si::nano<mp_units::si::tesla>;
             };
             return vec3<nanotesla>{nt(m.x), nt(m.y), nt(m.z)};
           });
  }

private:
  static auto burst(std::uint8_t address, std::uint8_t first) -> async::sender
    auto {
    return detail::i2c_read<I2c, 6>(address, first) |
           async::then([](auto const &b) {
             return detail::to_xyz(b);
           });
  }
};

/// @}
} // namespace erworks::hal::device
