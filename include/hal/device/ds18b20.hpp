#pragma once

/// @defgroup ds18b20 DS18B20 temperature
/// Maxim DS18B20 temperature sensor, alone on a 1-Wire bus (skip ROM),
/// powered from VDD: 12 bits, 1/16 °C, up to 750 ms a conversion.
/// The wait for it leaves the CPU free; the bus itself is bit-banged, so each
/// command holds the CPU for about 2 ms.
///
/// @code
/// using probe = hal::device::ds18b20<my_onewire>;
/// // completes with millicelsius
/// probe::temperature() | hal::timeout_after(1000 * ms);
/// @endcode
///
/// shortcut: no parasite power (needs a strong pull-up during conversion)
/// and one device per bus (no ROM search); add both when a board needs them.
#include <hal/error.hpp>
#include <hal/onewire.hpp>
#include <hal/sender.hpp>
#include <hal/sensor.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <mp-units/systems/si.h>

#include <async/concepts.hpp>
#include <async/just_result_of.hpp>
#include <async/sequence.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <expected>
#include <functional>

namespace erworks::hal::device {
/// @addtogroup ds18b20
/// @{

/// A DS18B20: a temperature_sensor.
/// @tparam Bus the 1-Wire bus.
template <onewire_bus Bus>
struct ds18b20 {
  static constexpr std::uint8_t skip_rom = 0xCC, convert = 0x44,
                                read_scratchpad = 0xBE;

  /// A device answers the reset.
  /// @return a sender; fails with Error::absent without a presence pulse.
  static auto init() -> async::sender auto {
    return result_of([] {
      return Bus{}.reset(reset_timeout);
    });
  }

  /// Converts and reads the temperature.
  /// @return a sender that completes with millicelsius, or fails with
  /// Error::absent, or Error::bus for a scratchpad that fails its CRC. Without
  /// a timeout it waits for ever for a chip that is lost while it converts.
  static auto temperature() -> async::sender auto {
    using namespace units;
    return result_of([] {
             return command(convert);
           }) |
           // The bus reads 0 while converting.
           async::seq(poll_until(async::just_result_of([] {
                                   return Bus{}.read_bit();
                                 }),
                                 std::identity{}, 10 * ms)) |
           async::seq(result_of([] {
             return command(read_scratchpad).and_then(scratchpad);
           }));
  }

private:
  static constexpr milliseconds reset_timeout =
    10 * mp_units::si::milli<mp_units::si::second>;

  static auto command(std::uint8_t c) -> result<> {
    return Bus{}.reset(reset_timeout).transform([c] {
      Bus{}.write_byte(skip_rom);
      Bus{}.write_byte(c);
    });
  }

  static auto scratchpad() -> result<millicelsius> {
    std::array<std::uint8_t, 9> pad{};
    std::ranges::generate(pad, [] {
      return Bus{}.read_byte();
    });
    if (onewire_base::crc8(pad) != 0) { // also all-ones: nobody answered
      return std::unexpected(Error::bus);
    }
    auto const raw = static_cast<std::int16_t>(pad[0] | pad[1] << 8U);
    return mp_units::delta<mp_units::si::milli<mp_units::si::degree_Celsius>>(
      raw * 125 / 2);
  }
};

/// @}
} // namespace erworks::hal::device
