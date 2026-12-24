// The MCP2515 against a model of the chip on SPI: its registers and the
// instructions the driver uses; RTS acks the frame at once and, in
// loopback, puts it in RXB0.
#include <hal/device/mcp2515.hpp>

#include "mocks.hpp"

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
namespace dev = erworks::hal::device;
using namespace hal::units;

namespace {
struct chip_model {
  std::array<std::uint8_t, 128> regs{};
  bool                          present = true, acked = true, loopback = false;
  std::vector<std::uint8_t>     ops; // first byte of each frame

  void run(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx) {
    std::vector<std::uint8_t> in(tx.begin(), tx.end()),
      out(std::max(tx.size(), rx.size()), 0xFF);
    in.resize(out.size(), 0xFF);
    if (not present) {
      std::fill(out.begin(), out.end(), 0);
    } else {
      ops.push_back(in[0]);
      exec(in, out);
    }
    std::copy_n(out.begin(), rx.size(), rx.begin());
  }

  void exec(std::vector<std::uint8_t> const &in,
            std::vector<std::uint8_t>       &out) {
    auto const a = in.size() > 1 ? in[1] : 0;
    switch (in[0]) {
    case 0xC0:
      regs       = {};
      regs[0x0E] = 0x80;
      break;
    case 0x03:
      for (std::size_t i = 2; i < in.size(); ++i) {
        out[i] = regs[(a + i - 2) & 0x7F];
      }
      break;
    case 0x02:
      for (std::size_t i = 2; i < in.size(); ++i) {
        regs[(a + i - 2) & 0x7F] = in[i];
      }
      break;
    case 0x05:
      regs[a] = static_cast<std::uint8_t>((regs[a] & ~in[2]) | (in[2] & in[3]));
      if (a == 0x0F) {
        regs[0x0E] =
          static_cast<std::uint8_t>((regs[0x0E] & 0x1F) | (regs[0x0F] & 0xE0));
      }
      break;
    case 0xA0:
      out[1] = regs[0x2C] & 3U;
      break;
    case 0x40:
      for (std::size_t i = 1; i < in.size(); ++i) {
        regs[0x31 + i - 1] = in[i];
      }
      break;
    case 0x81:
      regs[0x30] |= 0x08;
      if (acked) {
        regs[0x30] &= ~0x08;
        if (loopback) {
          std::copy_n(regs.begin() + 0x31, 13, regs.begin() + 0x61);
          regs[0x2C] |= 1;
        }
      }
      break;
    case 0x90:
    case 0x94: {
      auto const base = in[0] == 0x90 ? 0x61 : 0x71;
      for (std::size_t i = 1; i < out.size(); ++i) {
        out[i] = regs[base + i - 1];
      }
      regs[0x2C] &= in[0] == 0x90 ? ~1 : ~2;
      break;
    }
    default:
      break;
    }
  }
};

chip_model chip;

using spi = mock::spi_to<[](std::span<std::uint8_t const> tx,
                            std::span<std::uint8_t>       rx) -> hal::result<> {
  chip.run(tx, rx);
  return {};
}>;
constexpr mock::pin<'L', 'H'> cs{};

using can = dev::mcp2515<spi, cs, 8'000'000, {.bitrate = 500'000 * Hz}>;
using loop16 =
  dev::mcp2515<spi,
               cs,
               16'000'000,
               {.bitrate = 500'000 * Hz, .mode = hal::CanMode::loopback}>;
static_assert(hal::can_bus<can>);

constexpr hal::can_frame std_frame{
  .id = 0x123, .dlc = 2, .data = {0xAB, 0xCD}
};
constexpr hal::can_frame ext_frame{
  .id       = 0x1ABC'DEF5,
  .extended = true,
  .dlc      = 8,
  .data     = {1, 2, 3, 4, 5, 6, 7, 8}
};
constexpr hal::can_frame rtr_frame{.id = 0x7FF, .remote = true, .dlc = 4};

auto round_trip(hal::can_frame f) {
  auto const                   id = can::encode(f);
  std::array<std::uint8_t, 13> b{
    id[0], id[1], id[2], id[3],
    static_cast<std::uint8_t>(f.dlc | (f.remote and f.extended ? 0x40 : 0))};
  if (f.remote and not f.extended) {
    b[1] |= 0x10; // a received standard RTR has SRR set
  }
  std::copy_n(f.data.begin(), f.remote ? 0 : f.dlc, b.begin() + 5);
  return can::decode(b);
}
} // namespace

// Bit timing: 8 MHz, 500 kbit/s: 8 quanta, BRP 0, 75 % sample point.
static_assert(can::timing.tq == 8 and
              can::timing.cnf() ==
                std::array<std::uint8_t, 3>{0x00, 0x8A, 0x01});
static_assert(loop16::timing.tq == 16 and
              loop16::timing.cnf() ==
                std::array<std::uint8_t, 3>{0x00, 0xA5, 0x03});
static_assert(dev::mcp2515_timing::of(8'000'000, 125'000).tq == 16);

auto main() -> int {
  using namespace boost::ut;

  "init: reset, CNF3..CNF1, receive any, normal mode"_test = [] {
    chip = {};
    mock::wire.clear();
    expect(mock::wait(can::init()).has_value());
    expect(chip.regs[0x28] == 0x01 and chip.regs[0x29] == 0x8A and
           chip.regs[0x2A] == 0x00);
    expect(chip.regs[0x60] == 0x64 and chip.regs[0x70] == 0x60);
    expect((chip.regs[0x0E] >> 5) == 0);
    expect(chip.ops.front() == 0xC0);
    expect(mock::wire.find("HH") ==
           std::string::npos); // CS always back down between frames
  };

  "init: no chip times out"_test = [] {
    chip         = {};
    chip.present = false;
    expect(mock::wait(can::init()).error() == hal::Error::timeout);
  };

  "ids: standard, extended and remote survive the buffer layout"_test = [] {
    expect(round_trip(std_frame) == std_frame);
    expect(round_trip(ext_frame) == ext_frame);
    expect(round_trip(rtr_frame) == rtr_frame);
    expect(can::encode(ext_frame) ==
           std::array<std::uint8_t, 4>{0xD5, 0xE8, 0xDE, 0xF5});
  };

  "loopback: send, then the same frame comes back"_test = [] {
    chip          = {};
    chip.loopback = true;
    expect(mock::wait(loop16::init()).has_value());
    expect((chip.regs[0x0E] >> 5) == 2);
    expect(mock::wait(loop16::send(ext_frame)).has_value());
    auto const f = mock::wait(loop16::receive());
    expect(f.has_value() and *f == ext_frame);
    expect(mock::wait(loop16::receive(), 10 * ms).error() ==
           hal::Error::timeout);
  };

  "send: no ACK times out and aborts the request"_test = [] {
    chip       = {};
    chip.acked = false;
    expect(mock::wait(can::init()).has_value());
    expect(mock::wait(can::send(std_frame), 10 * ms).error() ==
           hal::Error::timeout);
    expect((chip.regs[0x30] & 0x08) == 0);
    hal::can_frame bad = std_frame;
    bad.dlc            = 9;
    expect(mock::wait(can::send(bad)).error() == hal::Error::denied);
  };
}
