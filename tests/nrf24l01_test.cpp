// The nRF24L01+ against a model of the chip: registers, the payload FIFOs,
// CE, and an "air" that a transmitted payload goes to.
#include <hal/device/nrf24l01.hpp>

#include "mocks.hpp"

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace hal = erworks::hal;
namespace dev = erworks::hal::device;
using namespace hal::units;

namespace {
using payload_t = std::array<std::uint8_t, 32>;

struct chip_model {
  std::array<std::uint8_t, 32> regs{};
  bool                         present = true, ce = false;
  std::deque<payload_t>        tx_fifo, rx_fifo, air;
  std::uint8_t                 rpd = 0;

  void tick() { // what CE high does
    if (not ce or (regs[0] & 2) == 0) {
      return;
    }
    if ((regs[0] & 1) == 0 and not tx_fifo.empty()) {
      air.push_back(tx_fifo.front());
      tx_fifo.pop_front();
      regs[7] |= 0x20;
    } else if ((regs[0] & 1) != 0 and not rx_fifo.empty()) {
      regs[7] |= 0x40;
    }
  }

  void run(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx) {
    std::vector<std::uint8_t> in(tx.begin(), tx.end()),
      out(std::max(tx.size(), rx.size()), 0);
    in.resize(out.size(), 0xFF);
    if (present) {
      tick();
      out[0]       = regs[7];
      auto const c = in[0];
      if ((c & 0xE0) == 0x20) {
        if ((c & 0x1F) == 7) {
          regs[7] &= static_cast<std::uint8_t>(~in[1]); // write 1 to clear
        } else {
          regs[c & 0x1F] = in[1];
        }
      } else if ((c & 0xE0) == 0) {
        out[1] = (c & 0x1F) == 9 ? rpd : regs[c & 0x1F];
      } else if (c == 0xA0) {
        payload_t p{};
        std::copy(in.begin() + 1, in.end(), p.begin());
        tx_fifo.push_back(p);
      } else if (c == 0x61) {
        std::copy(rx_fifo.front().begin(), rx_fifo.front().end(),
                  out.begin() + 1);
        rx_fifo.pop_front();
      } else if (c == 0xE1) {
        tx_fifo.clear();
      } else if (c == 0xE2) {
        rx_fifo.clear();
      }
    }
    std::copy_n(out.begin(), rx.size(), rx.begin());
  }
};

chip_model chip;

using spi = mock::spi_to<[](std::span<std::uint8_t const> tx,
                            std::span<std::uint8_t>       rx) -> hal::result<> {
  chip.run(tx, rx);
  return {};
}>;
using ce_pin = mock::pin_to<[](bool high) {
  chip.ce = high;
}>;
constexpr mock::pin<'L', 'H'> cs{};
constexpr ce_pin              ce{};
using radio = dev::nrf24l01<spi, cs, ce>;
static_assert(hal::packet_radio<radio>);

auto bytes(std::initializer_list<int> l) {
  std::vector<std::byte> v;
  for (int x : l) {
    v.push_back(std::byte(x));
  }
  return v;
}

constexpr hal::radio_config at_2476{
  .frequency = 2'476'000'000U * Hz, .bitrate = 250'000 * Hz, .power_dbm = -6};
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: channel 76, 250 kbit/s at -6 dBm, 32-byte payloads, powered up"_test =
    [] {
      chip = {};
      expect(mock::wait(radio::init(at_2476)).has_value());
      expect(chip.regs[5] == 76 and chip.regs[6] == (0x20 | 4) and
             chip.regs[0x11] == 32);
      expect(chip.regs[0] == (0x0C | 0x02) and chip.regs[1] == 0 and
             chip.regs[3] == 3);
    };

  "init: frequencies, rates and powers the chip lacks; no chip"_test = [] {
    chip = {};
    for (auto c : {
           hal::radio_config{.frequency = 2'399'000'000U * Hz},
           hal::radio_config{.frequency = 2'476'500'000U * Hz},
           hal::radio_config{.bitrate = 500'000 * Hz},
           hal::radio_config{.bitrate = 1'000'000 * Hz, .power_dbm = 3}
    }) {
      expect(mock::wait(radio::init(c)).error() == hal::Error::denied);
    }
    chip.present = false;
    expect(mock::wait(radio::init(at_2476)).error() == hal::Error::absent);
  };

  "send: length byte and data padded to 32, out while CE is high"_test = [] {
    chip = {};
    expect(mock::wait(radio::init(at_2476)).has_value());
    auto const p = bytes({1, 2, 3});
    expect(mock::wait(radio::send(p)).has_value());
    expect(chip.air.size() == 1U and chip.air[0][0] == 3 and
           chip.air[0][1] == 1 and chip.air[0][3] == 3);
    expect(not chip.ce and (chip.regs[7] & 0x20) == 0); // TX_DS cleared
    expect(mock::wait(radio::send(std::vector<std::byte>(32))).error() ==
           hal::Error::denied);
  };

  "receive: the packet's length, its bytes, coarse RSSI; a timeout"_test = [] {
    chip = {};
    expect(mock::wait(radio::init(at_2476)).has_value());
    chip.rx_fifo.push_back(payload_t{4, 9, 8, 7, 6});
    chip.rpd = 1;
    std::array<std::byte, 2> buf{};
    auto const               n = mock::wait(radio::receive(buf));
    expect(n.has_value() and *n == 4U and buf[0] == std::byte{9} and
           buf[1] == std::byte{8}); // kept 2
    expect(radio::rssi() == -64_i);
    expect(mock::wait(radio::receive(buf), 10 * ms).error() ==
           hal::Error::timeout);
    chip.rx_fifo.push_back(payload_t{200});
    expect(mock::wait(radio::receive(buf)).error() == hal::Error::bus);
  };
}
