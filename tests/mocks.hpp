#pragma once
// Mock buses for the device tests: an SPI and pins that log the wire as
// text, a clock where time passes as it is read, and an I2C that records
// each transfer and answers reads from a script.
#include <hal/error.hpp>
#include <hal/i2c.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <cstdint>
#include <deque>
#include <span>
#include <string>
#include <vector>

namespace mock {
namespace hal = erworks::hal;
using namespace hal::units;

// SPI bytes as two hex digits; pins as the letters they are given.
inline std::string   wire;
inline unsigned      writes_left = ~0U; // fail the SPI write after this many
inline std::uint32_t now_ms      = 0;

inline void put_hex(std::uint8_t b) {
  constexpr char digits[] = "0123456789ABCDEF";
  wire += digits[b >> 4U];
  wire += digits[b & 0xFU];
}

struct spi : hal::spi_base {
  static auto transfer(std::span<std::uint8_t const> tx, std::span<std::uint8_t>, hal::milliseconds)
    -> hal::result<> {
    if (writes_left-- == 0) {
      return std::unexpected(hal::Error::timeout);
    }
    for (auto const b : tx) {
      put_hex(b);
    }
    return {};
  }
};

template <char Low, char High>
struct pin {
  void write(bool high) const { wire += high ? High : Low; }
};

struct clock : hal::clock_base {
  [[nodiscard]] auto now() const -> hal::milliseconds { return now_ms++ * ms; }
};

// I2C: each write's bytes, the address; reads take the next scripted reply.
inline std::vector<std::vector<std::uint8_t>> sent;
inline std::uint8_t                           to = 0;
inline std::deque<std::vector<std::uint8_t>>  replies;
inline hal::result<>                          outcome{};

struct i2c : hal::i2c_base {
  static auto transfer(std::uint8_t addr, std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx,
                       hal::milliseconds) -> hal::result<> {
    to = addr;
    if (not tx.empty()) {
      sent.emplace_back(tx.begin(), tx.end());
    }
    if (not rx.empty() and not replies.empty()) {
      auto const r = replies.front();
      replies.pop_front();
      for (std::size_t i = 0; i < rx.size() and i < r.size(); ++i) {
        rx[i] = r[i];
      }
    }
    return outcome;
  }
};

inline void reset() {
  wire.clear();
  writes_left = ~0U;
  sent.clear();
  replies.clear();
  outcome = {};
}
} // namespace mock
