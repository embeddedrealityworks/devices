// The 24Cxx against a simulated chip: page writes that wrap inside their
// page, ACK polling while a write cycle runs, the address split between the
// address bytes and the device address, erase as 0xFF.
#include "mocks.hpp"

#include <hal/device/at24cxx.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
struct chip {
  std::vector<std::uint8_t> mem;
  std::size_t               addr_bytes = 1;
  std::uint32_t             page = 8, window = 256;
  std::uint32_t             ptr  = 0;
  int                       busy = 0, writes = 0, polls = 0;
  bool                      stuck = false; // the next write never finishes
  std::vector<std::uint8_t> devs;          // device address of each write

  auto transfer(std::uint8_t                  dev,
                std::span<std::uint8_t const> tx,
                std::span<std::uint8_t>       rx) -> hal::result<> {
    if ((dev & 0xF8U) != 0x50U) {
      return std::unexpected(hal::Error::nack);
    }
    if (busy > 0) {
      --busy;
      ++polls;
      return std::unexpected(hal::Error::nack);
    }
    if (tx.empty()) {
      return {}; // probe
    }
    auto const hi = static_cast<std::uint32_t>(dev & 0x07U) * window;
    ptr = hi + (addr_bytes == 2 ? std::uint32_t{tx[0]} << 8U | tx[1] : tx[0]);
    auto const data = tx.subspan(addr_bytes);
    if (rx.empty()) {
      ++writes;
      devs.push_back(dev);
      auto const base = ptr / page * page;
      for (std::size_t i = 0; i < data.size(); ++i) {
        mem[base + (ptr - base + i) % page] = data[i]; // wraps in the page
      }
      busy = stuck ? 1 << 30 : 3; // stuck: the write cycle never ends
    }
    for (auto &b : rx) {
      b   = mem[ptr];
      ptr = (ptr + 1) % mem.size();
    }
    return {};
  }
};

inline chip the;

using bus = mock::i2c_to<[](std::uint8_t                  a,
                            std::span<std::uint8_t const> tx,
                            std::span<std::uint8_t>       rx) {
  return the.transfer(a, tx, rx);
}>;

void fresh(std::uint32_t bytes, std::uint32_t page) {
  the            = chip{};
  the.mem        = std::vector<std::uint8_t>(bytes, 0x00);
  the.page       = page;
  the.addr_bytes = bytes > 2048 ? 2 : 1;
  the.window     = bytes > 2048 ? 0x10000U : 0x100U;
}

auto pattern(std::size_t n, std::uint8_t from) -> std::vector<std::byte> {
  std::vector<std::byte> v(n);
  for (std::size_t i = 0; i < n; ++i) {
    v[i] = std::byte(from + i);
  }
  return v;
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "24C02: a write split at its 8-byte pages, read back"_test = [] {
    using e = hal::device::at24cxx<bus, 256, 8>;
    static_assert(hal::flash_memory<e>);
    fresh(256, 8);
    auto const v = pattern(20, 1);
    expect(mock::wait(e::program(5, v)).has_value());
    expect(the.writes == 4_i); // 3 + 8 + 8 + 1
    expect(the.polls > 0_i);
    std::vector<std::byte> back(20);
    expect(mock::wait(e::read(5, back)).has_value());
    expect(back == v);
    expect(the.mem[4] == 0 and the.mem[25] == 0);
  };

  "24C16: the address above a byte goes in the device address"_test = [] {
    using e = hal::device::at24cxx<bus, 2048, 16>;
    fresh(2048, 16);
    auto const v = pattern(16, 0x40);
    expect(mock::wait(e::program(0x3F8, v)).has_value());
    expect(the.devs == std::vector<std::uint8_t>{0x53, 0x54});
    expect(the.mem[0x3F8] == 0x40 and the.mem[0x407] == 0x4F);
    std::vector<std::byte> back(16);
    expect(mock::wait(e::read(0x3F8, back)).has_value());
    expect(back == v);
  };

  "24C256: two address bytes"_test = [] {
    using e = hal::device::at24cxx<bus, 32 * 1024, 64>;
    fresh(32 * 1024, 64);
    auto const v = pattern(4, 9);
    expect(mock::wait(e::program(0x7ABC, v)).has_value());
    expect(the.devs == std::vector<std::uint8_t>{0x50});
    expect(the.mem[0x7ABC] == 9 and the.mem[0x7ABF] == 12);
  };

  "erase is 0xFF over its page only"_test = [] {
    using e = hal::device::at24cxx<bus, 256, 8>;
    fresh(256, 8);
    expect(e::block_at(13) == hal::flash_block{8, 8});
    expect(mock::wait(e::erase(13)).has_value());
    expect(std::ranges::all_of(the.mem.begin() + 8, the.mem.begin() + 16,
                               [](auto b) {
                                 return b == 0xFF;
                               }));
    expect(the.mem[7] == 0 and the.mem[16] == 0);
  };

  "past the end is denied, a chip that never finishes times out"_test = [] {
    using e = hal::device::at24cxx<bus, 256, 8>;
    fresh(256, 8);
    auto const v = pattern(2, 0);
    expect(mock::wait(e::program(255, v)).error() == hal::Error::denied);
    expect(mock::wait(e::erase(256)).error() == hal::Error::denied);
    std::vector<std::byte> back(2);
    expect(mock::wait(e::read(255, back)).error() == hal::Error::denied);
    the.stuck = true;
    expect(mock::wait(e::program(0, v), 100 * ms).error() ==
           hal::Error::timeout);
  };
}
