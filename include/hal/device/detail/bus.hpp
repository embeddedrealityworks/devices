#pragma once

// What the drivers share on top of hal's buses: one object per bus type, frames
// that own their bytes, and loops over senders.
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/i2c.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <async/repeat.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>
#include <async/variant_sender.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace erworks::hal::device::detail {

// The helpers that move bytes are sealed: a driver chains many of them, and the
// compiler then builds each only once.

// The bus all drivers on Bus share: a sender refers to it while it runs.
template <typename Bus>
inline Bus bus{};

// The low byte of each value.
constexpr auto to_bytes(auto... values)
  -> std::array<std::byte, sizeof...(values)> {
  return {static_cast<std::byte>(values)...};
}

constexpr auto u8(std::byte b) -> std::uint8_t {
  return std::to_integer<std::uint8_t>(b);
}

// Drives a pin when started.
template <auto Pin>
auto set_pin(Level level) -> async::sender auto {
  return async::just_result_of([level] {
    Pin.write(level);
  });
}

// Repeats read without a pause until done(its value), for waits well under a
// millisecond; hal::poll_until pauses.
auto poll_tightly(async::sender auto read, auto done) -> async::sender auto {
  return sealed(std::move(read) | async::repeat_until([done](auto const &...v) {
                  return done(v...);
                }) |
                async::then([](auto const &...) {}));
}

// Runs step(item) for each item, in order. step returns a sender.
template <typename T, std::size_t N>
auto for_each(std::array<T, N> const &items, auto step) -> async::sender auto {
  struct state {
    std::array<T, N> items;
    std::size_t      next;
  };

  return repeat_while(
    state{items, 0},
    [](state const &s) {
      return s.next < N;
    },
    [step](state &s) {
      return step(s.items[s.next++]);
    });
}

// I2C: writes the bytes.
template <typename I2c, std::size_t N>
auto i2c_write(std::uint8_t address, std::array<std::byte, N> const &bytes)
  -> async::sender auto {
  return sealed(async::just(bytes) |
                async::let_value([address](auto const &tx) {
                  return bus<I2c>.write(address, tx);
                }));
}

// I2C: completes with the N bytes from register reg on.
template <typename I2c, std::size_t N>
auto i2c_read(std::uint8_t address, std::uint8_t reg) -> async::sender auto {
  return sealed(async::just(to_bytes(reg), std::array<std::byte, N>{}) |
                async::let_value([address](auto const &tx, auto &rx) {
                  return bus<I2c>.write_read(address, tx, rx) |
                         async::then([&rx] {
                           return rx;
                         });
                }));
}

// I2C: completes if register reg reads expected (mask: the bits that count),
// else fails with error.
template <typename I2c>
auto i2c_expect(std::uint8_t address,
                std::uint8_t reg,
                std::uint8_t expected,
                Error        error = Error::bus,
                std::uint8_t mask  = 0xFF) -> async::sender auto {
  return sealed(bus<I2c>.read_register(address, std::byte{reg}) |
                async::let_value([=](std::byte id) {
                  return check((u8(id) & mask) == expected, error);
                }));
}

// I2C: writes {register, value} pairs in order.
template <typename I2c, std::size_t N>
auto i2c_write_registers(
  std::uint8_t address, std::array<std::array<std::uint8_t, 2>, N> const &pairs)
  -> async::sender auto {
  return for_each(pairs, [address](auto const &pair) {
    return bus<I2c>.write_register(address, std::byte{pair[0]},
                                   std::byte{pair[1]});
  });
}

// SPI: with Cs low, the head bytes, then data out, then data in. out and in
// must live until it completes; head is kept.
template <typename Spi, auto Cs, std::size_t N>
auto spi_frame(std::array<std::byte, N> const &head,
               std::span<std::byte const>      out = {},
               std::span<std::byte>            in  = {}) -> async::sender auto {
  return sealed(
    async::just(head) | async::let_value([out, in](auto const &h) {
      return with_chip_select(
        Cs,
        bus<Spi>.write(h) |
          async::seq(async::make_optional_sender(not out.empty(),
                                                 [out] {
                                                   return bus<Spi>.write(out);
                                                 })) |
          async::seq(async::make_optional_sender(not in.empty(), [in] {
            return bus<Spi>.read(in);
          })));
    }));
}

// SPI: with Cs low, the head bytes, then completes with the N bytes read.
template <typename Spi, auto Cs, std::size_t N, std::size_t H>
auto spi_read(std::array<std::byte, H> const &head) -> async::sender auto {
  return sealed(async::just(std::array<std::byte, N>{}) |
                async::let_value([head](auto &in) {
                  return spi_frame<Spi, Cs>(head, {}, in) | async::then([&in] {
                           return in;
                         });
                }));
}

// SPI: with Cs low, sends tx and completes with the bytes that came back
// meanwhile.
template <typename Spi, auto Cs, std::size_t N>
auto spi_exchange(std::array<std::byte, N> const &tx) -> async::sender auto {
  return sealed(async::just(tx, std::array<std::byte, N>{}) |
                async::let_value([](auto const &out, auto &in) {
                  return with_chip_select(Cs, bus<Spi>.transfer(out, in)) |
                         async::then([&in] {
                           return in;
                         });
                }));
}

} // namespace erworks::hal::device::detail
