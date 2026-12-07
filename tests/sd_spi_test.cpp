// The SD-over-SPI driver against a simulated card: init of an SDHC card
// (block addresses) and a v1 SDSC card (byte addresses, CMD16), capacity
// from both CSD layouts, block read and write with tokens and busy, and no
// card at all.
#include "mocks.hpp"

#include <hal/device/sd_spi.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
struct card {
  bool                                  present = true, v2 = true, hc = true;
  bool                                  selected = false, app = false;
  int                                   acmd41_busy = 2, busy = 0;
  std::deque<std::uint8_t>              out;
  std::vector<std::uint8_t>             cmd, data;
  bool                                  receiving = false;
  std::uint32_t                         write_arg = 0;
  std::vector<std::uint32_t>            args17, args24;
  std::vector<std::uint8_t>             cmds;
  std::map<std::uint32_t, std::vector<std::uint8_t>> blocks; // by command argument

  static constexpr std::array<std::uint8_t, 16> csd_v2{0x40, 0x0E, 0x00, 0x32, 0x5B, 0x59, 0x00, 0x00,
                                                       0x3B, 0x37, 0x7F, 0x80, 0x0A, 0x40, 0x00, 0x01};
  // v1: READ_BL_LEN 9, C_SIZE 4095, C_SIZE_MULT 7: 4096 * 512 blocks (1 GB)
  static constexpr std::array<std::uint8_t, 16> csd_v1{0x00, 0x26, 0x00, 0x32, 0x5F, 0x59, 0x83, 0xFF,
                                                       0xC0, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x01};

  void reply(std::initializer_list<std::uint8_t> b) {
    out.push_back(0xFF); // one byte of NCR
    out.insert(out.end(), b);
  }
  void execute() {
    auto const c   = static_cast<std::uint8_t>(cmd[0] & 0x3FU);
    auto const arg = std::uint32_t{cmd[1]} << 24U | std::uint32_t{cmd[2]} << 16U |
                     std::uint32_t{cmd[3]} << 8U | cmd[4];
    cmds.push_back(c);
    bool const was_app = std::exchange(app, false);
    if (c == 0) {
      reply({0x01});
    } else if (c == 8) {
      if (v2) {
        reply({0x01, 0x00, 0x00, 0x01, 0xAA});
      } else {
        reply({0x05});
      }
    } else if (c == 55) {
      app = true;
      reply({static_cast<std::uint8_t>(acmd41_busy > 0 ? 0x01 : 0x00)});
    } else if (c == 41 and was_app) {
      reply({static_cast<std::uint8_t>(acmd41_busy-- > 0 ? 0x01 : 0x00)});
    } else if (c == 58) {
      reply({0x00, static_cast<std::uint8_t>(hc ? 0xC0 : 0x80), 0xFF, 0x80, 0x00});
    } else if (c == 16) {
      reply({0x00});
    } else if (c == 9) {
      reply({0x00, 0xFF, 0xFE});
      auto const &csd = v2 ? csd_v2 : csd_v1;
      out.insert(out.end(), csd.begin(), csd.end());
      out.insert(out.end(), {0x12, 0x34});
    } else if (c == 17) {
      args17.push_back(arg);
      reply({0x00, 0xFF, 0xFF, 0xFE});
      auto b = blocks[arg];
      b.resize(512);
      out.insert(out.end(), b.begin(), b.end());
      out.insert(out.end(), {0x12, 0x34});
    } else if (c == 24) {
      args24.push_back(arg);
      write_arg = arg;
      receiving = true;
      reply({0x00});
    } else {
      reply({0x04});
    }
  }
  auto byte(std::uint8_t in) -> std::uint8_t {
    if (not selected or not present) {
      return 0xFF;
    }
    if (receiving and not out.empty()) { // R1 still going out
      auto const b = out.front();
      out.pop_front();
      return b;
    }
    if (receiving) {
      if (data.empty() and in != 0xFE) {
        return 0xFF; // gap before the token
      }
      data.push_back(in);
      if (data.size() == 1 + 512 + 2) {
        blocks[write_arg] = {data.begin() + 1, data.begin() + 513};
        data.clear();
        receiving = false;
        out.push_back(0x05); // accepted
        busy = 3;
      }
      return 0xFF;
    }
    if (cmd.empty() and (in & 0xC0U) != 0x40U) {
      if (not out.empty()) {
        auto const b = out.front();
        out.pop_front();
        return b;
      }
      return busy > 0 ? (--busy, 0x00) : 0xFF;
    }
    cmd.push_back(in);
    if (cmd.size() == 6) {
      execute();
      cmd.clear();
    }
    return 0xFF;
  }
};
inline card sd;

struct cs {
  void write(bool high) const { sd.selected = not high; }
};

struct spi : hal::spi_base {
  static auto transfer(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx, hal::milliseconds)
    -> hal::result<> {
    for (std::size_t i = 0; i < std::max(tx.size(), rx.size()); ++i) {
      auto const out = sd.byte(i < tx.size() ? tx[i] : 0xFF);
      if (i < rx.size()) {
        rx[i] = out;
      }
    }
    return {};
  }
};

using card_t = hal::device::sd_spi<spi, cs{}, mock::clock>;
static_assert(hal::block_device<card_t>);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "capacity from both CSD layouts"_test = [] {
    static_assert(card_t::capacity(card::csd_v2) == (0x3B37U + 1U) * 1024U); // 7.4 GB
    static_assert(card_t::capacity(card::csd_v1) == 4096U * 512U);
  };

  "SDHC: init, block addresses, write then read"_test = [] {
    sd = {};
    expect(card_t::init(1000 * ms).has_value());
    expect(card_t::block_addressed);
    expect(card_t::block_count() == (0x3B37U + 1U) * 1024U);
    expect(std::ranges::find(sd.cmds, std::uint8_t{16}) == sd.cmds.end()); // no CMD16 on HC
    std::vector<std::byte> blk(1024);
    for (std::size_t i = 0; i < blk.size(); ++i) {
      blk[i] = static_cast<std::byte>(i * 3);
    }
    expect(card_t::write(7, blk, 100 * ms).has_value());
    expect(sd.args24 == std::vector<std::uint32_t>{7, 8});
    std::vector<std::byte> back(1024);
    expect(card_t::read(7, back, 100 * ms).has_value());
    expect(std::ranges::equal(back, blk));
    expect(sd.args17 == std::vector<std::uint32_t>{7, 8});
  };

  "v1 SDSC: byte addresses, CMD16"_test = [] {
    sd    = {};
    sd.v2 = false;
    sd.hc = false;
    expect(card_t::init(1000 * ms).has_value());
    expect(not card_t::block_addressed);
    expect(std::ranges::find(sd.cmds, std::uint8_t{58}) == sd.cmds.end());
    expect(std::ranges::find(sd.cmds, std::uint8_t{16}) != sd.cmds.end());
    expect(card_t::block_count() == 4096U * 512U);
    std::vector<std::byte> one(512);
    expect(card_t::read(3, one, 100 * ms).has_value());
    expect(sd.args17 == std::vector<std::uint32_t>{3 * 512});
  };

  "no card"_test = [] {
    sd         = {};
    sd.present = false;
    expect(card_t::init(100 * ms).error() == hal::Error::absent);
    expect(card_t::block_count() == 0U);
  };

  "a card that never leaves idle times out as absent"_test = [] {
    sd             = {};
    sd.acmd41_busy = 1'000'000;
    expect(card_t::init(50 * ms).error() == hal::Error::absent);
  };
}
