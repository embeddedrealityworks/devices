// The MCP48xx/MCP49xx driver on a mock SPI bus and chip select: the 16-bit
// words for each resolution, channel count and reference, CS around each,
// and the dac_device scaling.
#include "mocks.hpp"

#include <hal/device/mcp4xxx.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string>

namespace hal = erworks::hal;
using namespace hal::units;
using hal::device::Mcp4xxxGain;

namespace {
std::string   wire; // 'L' CS low, 'H' CS high, bytes as two hex digits
hal::result<> outcome{};

void put_hex(std::uint8_t b) {
  constexpr char digits[]  = "0123456789ABCDEF";
  wire                    += digits[b >> 4U];
  wire                    += digits[b & 0xFU];
}

using mock_spi = mock::spi_to<[](std::span<std::uint8_t const> tx,
                                 std::span<std::uint8_t>) -> hal::result<> {
  for (auto const b : tx) {
    put_hex(b);
  }
  return outcome;
}>;

using mock_cs = mock::pin_to<[](bool high) {
  wire += high ? 'H' : 'L';
}>;

constexpr mock_cs cs{};
using dac4822   = hal::device::mcp4822<mock_spi, cs>;
using dac4822x2 = hal::device::mcp4822<mock_spi, cs, Mcp4xxxGain::x2>;
using dac4802   = hal::device::mcp4802<mock_spi, cs>;
using dac4812   = hal::device::mcp4812<mock_spi, cs>;
using dac4801   = hal::device::mcp4801<mock_spi, cs>;
using dac4921 =
  hal::device::mcp4921<mock_spi, cs, 3300 * mV, Mcp4xxxGain::x1, true>;

static_assert(hal::dac_device<dac4822> and hal::dac_device<dac4802> and
              hal::dac_device<dac4921>);
static_assert(dac4822::full_scale == 2048 * mV and
              dac4822x2::full_scale == 4096 * mV);
static_assert(dac4802::bits == 8 and dac4812::bits == 10 and
              dac4801::channels == 1);
static_assert(dac4921::full_scale == 3300 * mV);

void reset() {
  wire.clear();
  outcome = {};
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init leaves CS high"_test = [] {
    reset();
    dac4822::init();
    expect(wire == "H");
  };

  "MCP4822 channel A, gain 1x, active: 0x3 then the code"_test = [] {
    reset();
    expect(mock::wait(dac4822{}.write(0, 0x123)).has_value());
    expect(wire == "L3123H") << wire;
  };

  "MCP4822 channel B sets bit 15; gain 2x clears bit 13"_test = [] {
    reset();
    expect(mock::wait(dac4822x2{}.write(1, 0xABC)).has_value());
    expect(wire == "L9ABCH") << wire;
  };

  "12-bit codes are cut to 12 bits"_test = [] {
    reset();
    expect(mock::wait(dac4822{}.write(0, 0xFFFF)).has_value());
    expect(wire == "L3FFFH") << wire;
  };

  "MCP4802: 8 bits left-aligned in 11-4"_test = [] {
    reset();
    expect(mock::wait(dac4802{}.write(1, 0x1A5)).has_value()); // cut to 0xA5
    expect(wire == "LBA50H") << wire;
  };

  "MCP4812: 10 bits left-aligned in 11-2"_test = [] {
    reset();
    expect(mock::wait(dac4812{}.write(0, 0x3FF)).has_value());
    expect(wire == "L3FFCH") << wire;
  };

  "write_millivolts: 1000 mV is the same word at 12 and 8 bits"_test = [] {
    reset();
    expect(mock::wait(dac4822{}.write_millivolts(0, 1000 * mV)).has_value());
    expect(wire == "L37D0H") << wire; // code 2000 of 4096
    reset();
    expect(mock::wait(dac4802{}.write_millivolts(0, 1000 * mV)).has_value());
    expect(wire == "L37D0H") << wire; // code 125 of 256
  };

  "single channel: channel 0 only, bit 15 clear"_test = [] {
    reset();
    expect(mock::wait(dac4801{}.write(0, 0xFF)).has_value());
    expect(wire == "L3FF0H") << wire;
    reset();
    auto const r = mock::wait(dac4801{}.write(1, 0xFF));
    expect(not r and r.error() == hal::Error::bus);
    expect(wire.empty()) << wire;
  };

  "MCP4921: buffered VREF sets bit 14, scaled by the VREF voltage"_test = [] {
    reset();
    expect(mock::wait(dac4921{}.write_millivolts(0, 1650 * mV)).has_value());
    expect(wire == "L7800H") << wire; // code 2048 of 4096: half of 3300 mV
  };

  "shutdown clears active"_test = [] {
    reset();
    expect(mock::wait(dac4822::shutdown(1)).has_value());
    expect(wire == "L8000H") << wire;
  };

  "a bus error comes back, CS still goes up"_test = [] {
    reset();
    outcome      = std::unexpected(hal::Error::timeout);
    auto const r = mock::wait(dac4822{}.write(0, 1));
    expect(not r and r.error() == hal::Error::timeout);
    expect(wire == "L3001H") << wire;
    outcome = {};
  };
}
