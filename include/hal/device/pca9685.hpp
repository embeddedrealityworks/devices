#pragma once

/// @defgroup pca9685 PCA9685 PWM
/// PCA9685 16-channel 12-bit PWM on I2C (address 0x40 + A5..A0), internal
/// 25 MHz oscillator: LEDs, servos.
///
/// @code
/// using pwm = hal::device::pca9685<hal::i2c<mcu::i2c1>, hal::clock, 50 * Hz>;  // servos
/// pwm::init(10 * ms);
/// pwm::duty(0, 75, 10 * ms);                        // channel 0 high 7.5 % (1.5 ms)
/// @endcode
///
/// Not a hal::pwm_output: that concept's init() and duty() return nothing and
/// take no timeout, and a bus chip has errors to report; the same names here
/// take a timeout and return hal::result<>. Channels are 0 to 15 (LED0 to
/// LED15), duty in permille: 0 and 1000 use the full-off and full-on bits
/// (no glitch pulse), the rest 4096 x permille / 1000 counts high from 0.
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup pca9685
/// @{

/// A PCA9685.
/// @tparam I2c the bus.
/// @tparam Clock times the oscillator's start.
/// @tparam Frequency the PWM frequency of all channels.
/// @tparam Address the device address.
template <i2c_bus I2c, monotonic_clock Clock, hertz_t Frequency, std::uint8_t Address = 0x40>
struct pca9685 {
  /// PRE_SCALE = round(25 MHz / (4096 x f)) - 1, 3 to 255 (1526 Hz to 24 Hz).
  static constexpr std::uint32_t prescale =
    (25'000'000U + 2048U * hz<Frequency>) / (4096U * hz<Frequency>) - 1;
  static_assert(prescale >= 3 and prescale <= 255, "pca9685: frequency 24 to 1526 Hz");

  /// Asleep to set the prescaler, auto-increment, awake after 500 us,
  /// totem-pole outputs.
  static auto init(milliseconds t) -> result<> {
    using namespace mp_units::si::unit_symbols;
    for (auto const &[reg, v] : {std::array<std::uint8_t, 2>{mode1, sleep | ai},
                                 std::array<std::uint8_t, 2>{pre_scale, static_cast<std::uint8_t>(prescale)},
                                 std::array<std::uint8_t, 2>{mode1, ai}}) {
      if (auto r = I2c{}.write(Address, std::array{reg, v}, t); not r) {
        return r;
      }
    }
    Clock{}.delay(1 * ms); // the oscillator: 500 us
    return I2c{}.write(Address, std::array<std::uint8_t, 2>{mode2, outdrv}, t);
  }

  /// Channel 0 to 15 high for permille / 1000 of the period (over 1000 is
  /// 1000); another channel is Error::bus.
  static auto duty(unsigned channel, std::uint16_t permille, milliseconds t) -> result<> {
    if (channel > 15) {
      return std::unexpected(Error::bus);
    }
    auto const p = permille > 1000 ? 1000U : unsigned{permille};
    std::uint16_t const on  = p == 1000 ? full : 0;
    std::uint16_t const off = p == 0 ? full : p == 1000 ? 0 : static_cast<std::uint16_t>(4096U * p / 1000U);
    std::array<std::uint8_t, 5> const tx{static_cast<std::uint8_t>(led0 + 4 * channel),
                                         static_cast<std::uint8_t>(on), static_cast<std::uint8_t>(on >> 8U),
                                         static_cast<std::uint8_t>(off), static_cast<std::uint8_t>(off >> 8U)};
    return I2c{}.write(Address, tx, t);
  }

private:
  static constexpr std::uint8_t mode1 = 0x00, mode2 = 0x01, led0 = 0x06, pre_scale = 0xFE;
  static constexpr std::uint8_t sleep = 0x10, ai = 0x20, outdrv = 0x04;
  static constexpr std::uint16_t full = 0x1000; ///< ON_H / OFF_H bit 4
};

/// @}
} // namespace erworks::hal::device
