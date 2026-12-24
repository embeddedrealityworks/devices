#pragma once

// Register buses for groov over hal's buses, for the usual sensor framings
// (I2C: register address then data; ST SPI: address byte with a read bit, then
// data).
#include <hal/device/detail/bus.hpp>
#include <hal/i2c.hpp>
#include <hal/spi.hpp>

#include <async/concepts.hpp>
#include <async/then.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::hal::device {

// Three axes, signed counts (the sensors' drivers give the scale).
struct xyz {
  std::int16_t x, y, z;
};

} // namespace erworks::hal::device

namespace erworks::hal::device::detail {

// 8-bit registers on I2C at Address: the groov register address is the
// device's.
template <i2c_driver I2c, std::uint8_t Address>
struct i2c_regs {
  template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
  static auto write(std::uint16_t reg, decltype(Mask) value) -> async::sender
    auto {
    return i2c_write<I2c>(Address, to_bytes(reg, value | IdValue));
  }

  template <stdx::ct_string, auto Mask>
  static auto read(std::uint16_t reg) -> async::sender auto {
    return bus<I2c>.read_register(Address, static_cast<std::byte>(reg)) |
           async::then([](std::byte v) {
             return static_cast<decltype(Mask)>(v);
           });
  }
};

// ST sensors on 4-wire SPI: CS low, the address byte (bit 7 set to read),
// the data, CS high. Bit 6 asks for address auto-increment on bursts.
template <spi_driver Spi, auto Cs>
struct st_spi_regs {
  static constexpr std::uint8_t read_bit = 0x80, increment_bit = 0x40;

  template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
  static auto write(std::uint16_t reg, decltype(Mask) value) -> async::sender
    auto {
    return spi_frame<Spi, Cs>(to_bytes(reg, value | IdValue));
  }

  template <stdx::ct_string, auto Mask>
  static auto read(std::uint16_t reg) -> async::sender auto {
    return spi_read<Spi, Cs, 1>(to_bytes(reg | read_bit)) |
           async::then([](auto const &v) {
             return static_cast<decltype(Mask)>(v[0]);
           });
  }

  // Completes with the N bytes from register reg on.
  template <std::size_t N>
  static auto burst(std::uint8_t reg) -> async::sender auto {
    return spi_read<Spi, Cs, N>(to_bytes(reg | read_bit | increment_bit));
  }
};

// Six bytes, little endian X, Y, Z.
inline auto to_xyz(std::array<std::byte, 6> const &b) -> xyz {
  auto const axis = [&](unsigned i) {
    return static_cast<std::int16_t>(u8(b[i]) | u8(b[i + 1]) << 8U);
  };
  return {axis(0), axis(2), axis(4)};
}

} // namespace erworks::hal::device::detail
