// The MCP4822 on a mock SPI bus and chip select: the 16-bit words, CS around
// each, and the dac_device scaling.
#include <hal/device/mcp4822.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
std::string   wire; // 'L' CS low, 'H' CS high, bytes as two hex digits
hal::result<> outcome{};

void put_hex(std::uint8_t b) {
  constexpr char digits[] = "0123456789ABCDEF";
  wire += digits[b >> 4U];
  wire += digits[b & 0xFU];
}

struct mock_spi : hal::spi_base {
  static auto transfer(std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t>, hal::milliseconds)
    -> hal::result<> {
    for (auto const b : tx) {
      put_hex(b);
    }
    return outcome;
  }
};

struct mock_cs {
  void write(bool high) const { wire += high ? 'H' : 'L'; }
};

using dac   = hal::device::mcp4822<mock_spi, mock_cs{}>;
using dac2x = hal::device::mcp4822<mock_spi, mock_cs{},
                                   {.gain = hal::device::Mcp4822Gain::x2}>;

static_assert(hal::dac_device<dac>);
static_assert(dac::full_scale == 2048 * mV and dac2x::full_scale == 4096 * mV);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init leaves CS high"_test = [] {
    wire.clear();
    dac::init();
    expect(wire == "H");
  };

  "channel A, gain 1x, active: 0x3 then the code"_test = [] {
    wire.clear();
    expect(dac{}.write(0, 0x123, 1 * ms).has_value());
    expect(wire == "L3123H") << wire;
  };

  "channel B sets bit 15; gain 2x clears bit 13"_test = [] {
    wire.clear();
    expect(dac2x{}.write(1, 0xABC, 1 * ms).has_value());
    expect(wire == "L9ABCH") << wire;
  };

  "codes are cut to 12 bits"_test = [] {
    wire.clear();
    expect(dac{}.write(0, 0xFFFF, 1 * ms).has_value());
    expect(wire == "L3FFFH") << wire;
  };

  "write_millivolts: 1 mV per half code at gain 1x"_test = [] {
    wire.clear();
    expect(dac{}.write_millivolts(0, 1000 * mV, 1 * ms).has_value());
    expect(wire == "L37D0H") << wire; // code 2000
  };

  "shutdown clears active"_test = [] {
    wire.clear();
    expect(dac::shutdown(1).has_value());
    expect(wire == "L8000H") << wire;
  };

  "a bus error comes back, CS still goes up"_test = [] {
    wire.clear();
    outcome      = std::unexpected(hal::Error::timeout);
    auto const r = dac{}.write(0, 1, 1 * ms);
    expect(not r and r.error() == hal::Error::timeout);
    expect(wire == "L3001H") << wire;
    outcome = {};
  };
}
