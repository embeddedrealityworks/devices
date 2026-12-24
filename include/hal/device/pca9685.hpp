#pragma once

/// @defgroup pca9685 PCA9685 PWM
/// PCA9685 16-channel 12-bit PWM on I2C (address 0x40 + A5..A0), internal
/// 25 MHz oscillator: LEDs, servos.
///
/// @code
/// using pwm = hal::device::pca9685<bus, 50 * Hz>; // servos, bus: a hal::i2c
/// // channel 0 high 7.5 % (1.5 ms)
/// pwm::init() | async::seq(pwm::duty(0, 75));
/// @endcode
///
/// Not a hal::pwm_output: that concept's init() and duty() return nothing
/// and finish at once; the same names here return senders, for the bus
/// transfers and their errors. Channels are 0 to 15 (LED0 to LED15), duty in
/// permille: 0 and 1000 use the full-off and full-on bits (no glitch pulse),
/// the rest 4096 x permille / 1000 counts high from 0.
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/sender.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>

#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup pca9685
/// @{

/// A PCA9685.
/// @tparam I2c the bus.
/// @tparam Frequency the PWM frequency of all channels.
/// @tparam Address the device address.
template <i2c_driver I2c, hertz Frequency, std::uint8_t Address = 0x40>
struct pca9685 {
  /// PRE_SCALE = round(25 MHz / (4096 x f)) - 1, 3 to 255 (1526 Hz to 24 Hz).
  static constexpr std::uint32_t prescale =
    (25'000'000U + 2048U * hz<Frequency>) / (4096U * hz<Frequency>) -1;
  static_assert(prescale >= 3 and prescale <= 255,
                "pca9685: frequency 24 to 1526 Hz");

  /// Asleep to set the prescaler, auto-increment, awake after 500 us,
  /// totem-pole outputs.
  static auto init() -> async::sender auto {
    using namespace units;
    constexpr std::array<std::array<std::uint8_t, 2>, 3> settings{
      {{mode1, sleep | ai},
       {pre_scale, static_cast<std::uint8_t>(prescale)},
       {mode1, ai}}
    };
    return detail::i2c_write_registers<I2c>(Address, settings) |
           async::seq(delay(1 * ms)) | // the oscillator: 500 us
           async::seq(
             detail::i2c_write<I2c>(Address, detail::to_bytes(mode2, outdrv)));
  }

  /// Channel 0 to 15 high for permille / 1000 of the period (over 1000 is
  /// 1000); another channel is Error::bus.
  static auto duty(unsigned channel, std::uint16_t permille) -> async::sender
    auto {
    return check(channel <= 15, Error::bus) |
           async::let_value([channel, permille] {
             auto const p = permille > 1000 ? 1000U : unsigned{permille};
             std::uint16_t const on = p == 1000 ? full : 0;
             std::uint16_t const off =
               p == 0      ? full
               : p == 1000 ? 0
                           : static_cast<std::uint16_t>(4096U * p / 1000U);
             return detail::i2c_write<I2c>(
               Address, detail::to_bytes(led0 + 4 * channel, on, on >> 8U, off,
                                         off >> 8U));
           });
  }

private:
  static constexpr std::uint8_t  mode1 = 0x00, mode2 = 0x01, led0 = 0x06,
                                 pre_scale = 0xFE;
  static constexpr std::uint8_t  sleep = 0x10, ai = 0x20, outdrv = 0x04;
  static constexpr std::uint16_t full = 0x1000; ///< ON_H / OFF_H bit 4
};

/// @}
} // namespace erworks::hal::device
