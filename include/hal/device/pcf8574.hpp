#pragma once

/// @defgroup pcf8574 PCF8574 I/O expander
/// PCF8574 and PCF8574A: 8 pins on I2C, up to 100 kHz, without registers.
///
/// @code
/// using port = hal::device::pcf8574<bus>; // at 0x20, bus: a hal::i2c
/// // P0 low (a LED to VCC), P7 an input
/// port::write(0xFE) | async::seq(port::read()) |
///   async::then([](std::uint8_t pins) { pressed = (pins & 0x80) == 0; });
/// @endcode
///
/// A pin has no direction: 0 drives it low, 1 lets a weak pull-up (100 uA) hold
/// it high, and an input is a pin at 1 that something else pulls low. All are 1
/// after power on.
#include <hal/device/detail/bus.hpp>
#include <hal/i2c.hpp>
#include <hal/sender.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/let_value.hpp>
#include <async/then.hpp>

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup pcf8574
/// @{

/// A PCF8574.
/// @tparam I2c the bus.
/// @tparam Address 0x20 + A2..A0, with a PCF8574A 0x38 + A2..A0.
template <i2c_driver I2c, std::uint8_t Address = 0x20>
struct pcf8574 {
  static_assert((Address & 0xF8U) == 0x20 or (Address & 0xF8U) == 0x38,
                "pcf8574: address 0x20 to 0x27, PCF8574A 0x38 to 0x3F");

  /// Sets all pins, bit 0 is P0. With more than one value, the pins take each
  /// in turn, a byte on the bus apart (90 us at 100 kHz).
  static auto write(std::convertible_to<std::uint8_t> auto... pins)
    -> async::sender auto
  requires(sizeof...(pins) > 0)
  {
    return detail::i2c_write<I2c>(Address, detail::to_bytes(pins...));
  }

  /// Completes with the levels on the pins, a std::uint8_t.
  static auto read() -> async::sender auto {
    return sealed(async::just(std::array<std::byte, 1>{}) | async::let_value(
                                                              [](auto &rx) {
                                                                return detail::bus<I2c>.read(Address, rx) |
                           async::then([&rx] {
                             return detail::u8(rx.front());
                           });
                                                              }));
  }
};

/// @}
} // namespace erworks::hal::device
