#pragma once
// Mock buses for the device tests: an SPI and pins that log the wire as
// text, an I2C that records each transfer and answers reads from a script, and
// a clock that wait() moves. Every transfer takes a tick, so a driver that let
// go of a buffer too early fails here.
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/i2c.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/connect.hpp>
#include <async/env.hpp>
#include <async/schedulers/timer_manager.hpp>
#include <async/start.hpp>
#include <async/sync_wait.hpp>
#include <stdx/tuple.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace mock {
namespace hal = erworks::hal;
using namespace hal::units;

struct clock : hal::clock_base {
  static inline hal::milliseconds time{};

  [[nodiscard]] static auto now() -> hal::milliseconds {
    return time;
  }
};

using timer = hal::tick_timer<clock>;
} // namespace mock

template <>
inline auto async::injected_timer_manager<> =
  async::generic_timer_manager<mock::timer>{};

namespace mock {
// result<T> for what S completes with.
template <typename S>
using result_for = decltype([] {
  using values =
    std::remove_cvref_t<decltype(*async::sync_wait(std::declval<S>()))>;
  if constexpr (stdx::tuple_size_v<values> == 0) {
    return hal::result<>{};
  } else {
    return hal::result<
      std::remove_cvref_t<decltype(stdx::get<0>(std::declval<values>()))>>{};
  }
}());

template <typename R>
struct receiver {
  using is_receiver = void;
  std::optional<R> *out;

  void set_value(auto &&...v) const {
    out->emplace(std::forward<decltype(v)>(v)...);
  }

  void set_error(hal::Error e) const {
    out->emplace(std::unexpected(e));
  }

  void set_stopped() const {
    std::abort();
  } // nothing here stops a driver, only its timeout
};

// Runs s, moving the clock, until it completes. One that never does aborts the
// test: give it a timeout.
template <async::sender S>
auto wait(S s) -> result_for<S> {
  std::optional<result_for<S>> out;
  auto op = async::connect(std::move(s), receiver<result_for<S>>{&out});
  async::start(op);
  for (int n = 0; not out; ++n) {
    if (n == 1'000'000) {
      std::fputs("mock::wait: the sender never completes\n", stderr);
      std::abort();
    }
    clock::time += 1 * ms;
    timer::tick(async::injected_timer_manager<>);
  }
  return *out;
}

auto wait(async::sender auto s, hal::milliseconds timeout) {
  return wait(std::move(s) | hal::timeout_after(timeout));
}

inline auto as_u8(std::span<std::byte const> b)
  -> std::span<std::uint8_t const> {
  return {reinterpret_cast<std::uint8_t const *>(b.data()), b.size()};
}

inline auto as_u8(std::span<std::byte> b) -> std::span<std::uint8_t> {
  return {reinterpret_cast<std::uint8_t *>(b.data()), b.size()};
}

// A bus whose transfers are calls of Transfer, a tick after they start:
// (tx, rx) for SPI, (address, tx, rx) for I2C, returning a result<>.
template <auto Transfer>
struct spi_to : hal::spi {
  static auto transfer_impl(std::span<std::byte const> tx,
                            std::span<std::byte> rx) -> async::sender auto {
    return hal::delay(0 * ms) | async::let_value([=] {
             return hal::result_of([=] {
               return Transfer(as_u8(tx), as_u8(rx));
             });
           });
  }
};

template <auto Transfer>
struct i2c_to : hal::i2c {
  static auto transfer_impl(std::uint8_t               address,
                            std::span<std::byte const> tx,
                            std::span<std::byte> rx) -> async::sender auto {
    return hal::delay(0 * ms) | async::let_value([=] {
             return hal::result_of([=] {
               return Transfer(address, as_u8(tx), as_u8(rx));
             });
           });
  }
};

// A pin that calls Write with true for high.
template <auto Write>
struct pin_to : hal::gpio {
  static inline hal::Level level = hal::Level::high;

  static void write_impl(hal::Level l) {
    Write((level = l) == hal::Level::high);
  }

  [[nodiscard]] static auto driven_impl() -> hal::Level {
    return level;
  }
};

// SPI bytes as two hex digits; pins as the letters they are given.
inline std::string wire;
inline unsigned    writes_left = ~0U; // fail the SPI write after this many
inline void (*on_write)(std::span<std::uint8_t const>) = nullptr; // sees each

inline void put_hex(std::uint8_t b) {
  constexpr char digits[]  = "0123456789ABCDEF";
  wire                    += digits[b >> 4U];
  wire                    += digits[b & 0xFU];
}

using spi = spi_to<[](std::span<std::uint8_t const> tx,
                      std::span<std::uint8_t>) -> hal::result<> {
  if (writes_left-- == 0) {
    return std::unexpected(hal::Error::timeout);
  }
  std::ranges::for_each(tx, put_hex);
  if (on_write != nullptr) {
    on_write(tx);
  }
  return {};
}>;

template <char Low, char High>
using pin = pin_to<[](bool high) {
  wire += high ? High : Low;
}>;

// I2C: each write's bytes, the address; reads take the next scripted reply.
inline std::vector<std::vector<std::uint8_t>> sent;
inline std::uint8_t                           to = 0;
inline std::deque<std::vector<std::uint8_t>>  replies;
inline hal::result<>                          outcome{};

using i2c = i2c_to<[](std::uint8_t                  address,
                      std::span<std::uint8_t const> tx,
                      std::span<std::uint8_t>       rx) {
  to = address;
  if (not tx.empty()) {
    sent.emplace_back(tx.begin(), tx.end());
  }
  if (not rx.empty() and not replies.empty()) {
    auto const &r = replies.front();
    std::ranges::copy_n(
      r.begin(), static_cast<std::ptrdiff_t>(std::min(r.size(), rx.size())),
      rx.begin());
    replies.pop_front();
  }
  return outcome;
}>;

inline void reset() {
  wire.clear();
  writes_left = ~0U;
  on_write    = nullptr;
  sent.clear();
  replies.clear();
  outcome = {};
}
} // namespace mock
