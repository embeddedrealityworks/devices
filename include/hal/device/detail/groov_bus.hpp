#pragma once

// Glue for device groov buses over a blocking hal bus: a bus result as a
// sender, a groov write back as a result, and register buses for the usual
// sensor framings (I2C: register address then data; ST SPI: address byte with
// a read bit, then data).
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <async/let_error.hpp>
#include <async/sync_wait.hpp>
#include <async/then.hpp>
#include <async/variant_sender.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstdint>
#include <span>

namespace erworks::hal::device {

// Three axes, signed counts (the sensors' drivers give the scale).
struct xyz {
  std::int16_t x, y, z;
};

} // namespace erworks::hal::device

namespace erworks::hal::device::detail {

// The value channel on success, the bus error on the error channel.
inline auto from_result(result<> r) {
  return async::make_variant_sender(
    r.has_value(), [] { return async::just(); },
    [e = r.error_or(Error::bus)] { return async::just_error(e); });
}

// A groov write as a result: the bus error, if any.
auto sync(async::sender auto &&s) -> result<> {
  auto r = static_cast<decltype(s) &&>(s) |
           async::then([] { return result<>{}; }) |
           async::let_error([](Error e) {
             return async::just(result<>{std::unexpected(e)});
           }) |
           async::sync_wait();
  return r ? stdx::get<0>(*r) : std::unexpected(Error::bus);
}

// A one-byte read result: the value or the bus error.
template <typename T>
auto from_value(result<std::uint8_t> r) {
  return async::make_variant_sender(
    r.has_value(), [v = static_cast<T>(r.value_or(0))] { return async::just(v); },
    [e = r.error_or(Error::bus)] { return async::just_error(e); });
}

// shortcut: a fixed timeout per register access; a byte or two at 100 kHz
// takes well under a millisecond.
inline constexpr milliseconds reg_timeout =
  10 * mp_units::si::milli<mp_units::si::second>;

// 8-bit registers on I2C at Address: the groov register address is the
// device's.
template <typename I2c, std::uint8_t Address>
struct i2c_regs {
  template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
  static auto write(std::uint16_t reg, decltype(Mask) value)
    -> async::sender auto {
    return async::just_result_of([=] {
             return I2c{}.write_reg(Address, static_cast<std::uint8_t>(reg),
                                    static_cast<std::uint8_t>(value | IdValue),
                                    reg_timeout);
           }) |
           async::let_value([](result<> r) { return from_result(r); });
  }

  template <stdx::ct_string, auto Mask>
  static auto read(std::uint16_t reg) -> async::sender auto {
    return async::just_result_of([=] {
             return I2c{}.read_reg(Address, static_cast<std::uint8_t>(reg),
                                   reg_timeout);
           }) |
           async::let_value([](result<std::uint8_t> r) {
             return from_value<decltype(Mask)>(r);
           });
  }
};

// ST sensors on 4-wire SPI: CS low, the address byte (bit 7 set to read),
// the data, CS high. Bit 6 asks for address auto-increment on bursts.
template <typename Spi, auto Cs>
struct st_spi_regs {
  static constexpr std::uint8_t read_bit = 0x80, increment_bit = 0x40;

  static auto transfer(std::uint8_t first, std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t> rx) -> result<> {
    std::array<std::uint8_t, 1> const a{first};
    Cs.write(false);
    auto r = Spi{}.write(a, reg_timeout);
    if (r) {
      r = Spi{}.transfer(tx, rx, reg_timeout);
    }
    Cs.write(true);
    return r;
  }

  template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
  static auto write(std::uint16_t reg, decltype(Mask) value)
    -> async::sender auto {
    return async::just_result_of([=] {
             std::array<std::uint8_t, 1> const v{
               static_cast<std::uint8_t>(value | IdValue)};
             return transfer(static_cast<std::uint8_t>(reg), v, {});
           }) |
           async::let_value([](result<> r) { return from_result(r); });
  }

  template <stdx::ct_string, auto Mask>
  static auto read(std::uint16_t reg) -> async::sender auto {
    return async::just_result_of([=] -> result<std::uint8_t> {
             std::array<std::uint8_t, 1> v{};
             if (auto r = transfer(static_cast<std::uint8_t>(reg | read_bit),
                                   {}, v);
                 not r) {
               return std::unexpected(r.error());
             }
             return v[0];
           }) |
           async::let_value([](result<std::uint8_t> r) {
             return from_value<decltype(Mask)>(r);
           });
  }
};

// Six bytes, little endian X, Y, Z.
inline auto to_xyz(std::array<std::uint8_t, 6> const &b) -> xyz {
  auto const axis = [&](unsigned i) {
    return static_cast<std::int16_t>(b[i] | (b[i + 1] << 8U));
  };
  return {axis(0), axis(2), axis(4)};
}

} // namespace erworks::hal::device::detail
