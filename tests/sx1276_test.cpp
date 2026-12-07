// The SX1276 against a model of the chip: registers, a FIFO with its
// pointer, and TX/RX that finish as soon as the mode is set.
#include <hal/device/sx1276.hpp>

#include "mocks.hpp"

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
namespace dev = erworks::hal::device;
using namespace hal::units;

namespace {
struct chip_model {
  std::array<std::uint8_t, 128> regs{};
  std::array<std::uint8_t, 256> fifo{};
  std::vector<std::uint8_t>     air, incoming;
  bool                          corrupt = false, quiet = false;

  chip_model() { regs[0x42] = 0x12; }
  void run(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx) {
    std::vector<std::uint8_t> in(tx.begin(), tx.end()), out(std::max(tx.size(), rx.size()), 0);
    in.resize(out.size(), 0);
    auto const a     = in[0] & 0x7F;
    bool const write = (in[0] & 0x80) != 0;
    for (std::size_t i = 1; i < in.size(); ++i) {
      if (a == 0) { // the FIFO: the pointer moves
        auto &p = regs[0x0D];
        if (write) {
          fifo[p] = in[i];
        } else {
          out[i] = fifo[p];
        }
        ++p;
      } else if (write) {
        store(static_cast<std::uint8_t>(a), in[i]);
      } else {
        out[i] = regs[a];
      }
    }
    std::copy_n(out.begin(), rx.size(), rx.begin());
  }
  void store(std::uint8_t a, std::uint8_t v) {
    if (a == 0x12) {
      regs[a] &= static_cast<std::uint8_t>(~v);
      return;
    }
    regs[a] = v;
    if (a == 0x01 and v == 0x83) { // TX: the payload from the TX base
      air.assign(fifo.begin() + regs[0x0E], fifo.begin() + regs[0x0E] + regs[0x22]);
      regs[0x12] |= 0x08;
    }
    if (a == 0x01 and v == 0x85 and not quiet) { // RX: a packet lands at 0x40
      std::copy(incoming.begin(), incoming.end(), fifo.begin() + 0x40);
      regs[0x10] = 0x40;
      regs[0x13] = static_cast<std::uint8_t>(incoming.size());
      regs[0x1A] = 100;
      regs[0x12] |= static_cast<std::uint8_t>(0x40 | (corrupt ? 0x20 : 0));
    }
  }
};
chip_model chip;

struct spi : hal::spi_base {
  static auto transfer(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx, hal::milliseconds)
    -> hal::result<> {
    chip.run(tx, rx);
    return {};
  }
};
constexpr mock::pin<'L', 'H'> cs{};
using radio = dev::sx1276<spi, cs, mock::clock>;
using slow  = dev::sx1276<spi, cs, mock::clock, 12, 125>;
static_assert(hal::packet_radio<radio>);

// 868.1 MHz: FRF 0xD90666 (Semtech's 868.1 MHz example rounds to 0xD9 06 66).
static_assert(radio::frf(868'100'000) == 0xD9'0666);
static_assert(radio::mc1 == 0x72 and radio::mc2 == 0x74 and radio::mc3 == 0x04);
static_assert(slow::mc3 == 0x0C); // SF12 at 125 kHz: 32 ms symbols, LDRO on

constexpr hal::radio_config eu{.frequency = 868'100'000 * Hz, .power_dbm = 14};
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: version, FRF, PA_BOOST at 14 dBm, modem, standby"_test = [] {
    chip = {};
    expect(radio::init(eu, 10 * ms).has_value());
    expect(chip.regs[0x06] == 0xD9 and chip.regs[0x07] == 0x06 and chip.regs[0x08] == 0x66);
    expect(chip.regs[0x09] == (0x80 | 0x70 | 12));
    expect(chip.regs[0x1D] == 0x72 and chip.regs[0x1E] == 0x74 and chip.regs[0x01] == 0x81);
  };

  "init: another chip, and settings it lacks"_test = [] {
    chip           = {};
    chip.regs[0x42] = 0x22; // an SX1272
    expect(radio::init(eu, 10 * ms).error() == hal::Error::absent);
    chip = {};
    expect(radio::init({.frequency = 2'400'000'000U * Hz, .power_dbm = 14}, 10 * ms).error() == hal::Error::denied);
    expect(radio::init({.frequency = 868'100'000 * Hz, .power_dbm = 20}, 10 * ms).error() == hal::Error::denied);
  };

  "send: the bytes through the FIFO, TX, TxDone cleared"_test = [] {
    chip = {};
    expect(radio::init(eu, 10 * ms).has_value());
    std::array<std::byte, 3> const p{std::byte{0xCA}, std::byte{0xFE}, std::byte{1}};
    expect(radio::send(p, 10 * ms).has_value());
    expect(chip.air == std::vector<std::uint8_t>{0xCA, 0xFE, 1});
    expect(chip.regs[0x12] == 0 and chip.regs[0x01] == 0x81);
    expect(radio::send({}, 10 * ms).error() == hal::Error::denied);
  };

  "receive: from FifoRxCurrentAddr, the length, RSSI; CRC error; timeout"_test = [] {
    chip          = {};
    chip.incoming = {7, 8, 9, 10};
    expect(radio::init(eu, 10 * ms).has_value());
    std::array<std::byte, 3> buf{};
    auto const n = radio::receive(buf, 10 * ms);
    expect(n.has_value() and *n == 4U and buf == std::array<std::byte, 3>{std::byte{7}, std::byte{8}, std::byte{9}});
    expect(radio::rssi() == -57_i);
    chip.corrupt = true;
    expect(radio::receive(buf, 10 * ms).error() == hal::Error::crc);
    chip.quiet = true;
    expect(radio::receive(buf, 10 * ms).error() == hal::Error::timeout);
    expect(chip.regs[0x01] == 0x81); // back in standby
  };
}
