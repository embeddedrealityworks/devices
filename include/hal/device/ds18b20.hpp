#pragma once

/// @defgroup ds18b20 DS18B20 temperature
/// Maxim DS18B20 temperature sensor, alone on a 1-Wire bus (skip ROM),
/// powered from VDD: 12 bits, 1/16 °C, up to 750 ms a conversion, which
/// temperature() waits out by polling the bus.
///
/// @code
/// using probe = hal::device::ds18b20<my_onewire, hal::clock>;
/// auto t = probe::temperature(1000 * ms);   // millicelsius
/// @endcode
///
/// shortcut: no parasite power (needs a strong pull-up during conversion)
/// and one device per bus (no ROM search); add both when a board needs them.
#include <hal/error.hpp>
#include <hal/onewire.hpp>
#include <hal/sensor.hpp>
#include <hal/time.hpp>

#include <mp-units/systems/si.h>

#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup ds18b20
/// @{

/// A DS18B20: a temperature_sensor.
/// @tparam Bus the 1-Wire bus.
/// @tparam Clock times the conversion.
template <onewire_bus Bus, monotonic_clock Clock>
struct ds18b20 {
  static constexpr std::uint8_t skip_rom = 0xCC, convert = 0x44, read_scratchpad = 0xBE;

  /// A device answers the reset.
  /// @return nothing; Error::absent with no presence pulse.
  static auto init(milliseconds t) -> result<> { return Bus{}.reset(t); }

  /// Converts and reads the temperature.
  /// @param t for the whole conversion: 750 ms or more.
  /// @return millicelsius; Error::absent; Error::timeout; Error::bus for a
  /// scratchpad that fails its CRC.
  static auto temperature(milliseconds t) -> result<millicelsius> {
    auto const expired = Clock{}.deadline(t);
    if (auto r = command(convert, t); not r) {
      return std::unexpected(r.error());
    }
    while (not Bus{}.read_bit()) { // reads 0 while converting
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    if (auto r = command(read_scratchpad, t); not r) {
      return std::unexpected(r.error());
    }
    std::array<std::uint8_t, 9> pad{};
    for (auto &b : pad) {
      b = Bus{}.read_byte();
    }
    if (onewire_base::crc8(pad) != 0) { // also all-ones: nobody answered
      return std::unexpected(Error::bus);
    }
    auto const raw = static_cast<std::int16_t>(pad[0] | pad[1] << 8U);
    return mp_units::delta<mp_units::si::milli<mp_units::si::degree_Celsius>>(raw * 125 / 2);
  }

private:
  static auto command(std::uint8_t c, milliseconds t) -> result<> {
    if (auto r = Bus{}.reset(t); not r) {
      return r;
    }
    Bus{}.write_byte(skip_rom);
    Bus{}.write_byte(c);
    return {};
  }
};

/// @}
} // namespace erworks::hal::device
