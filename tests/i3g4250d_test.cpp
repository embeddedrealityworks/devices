// The I3G4250D on a mock SPI bus and chip select: the read and
// auto-increment bits, the CTRL_REG1 write and the sample burst.
#include <hal/device/i3g4250d.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <string>

namespace hal = erworks::hal;

namespace {
// 'L'/'H' CS, bytes sent as two hex digits; reads return the register file
// from the address byte on.
std::string                  wire;
std::array<std::uint8_t, 64> file{};
unsigned                     next = 0; // register the next read byte comes from

void put_hex(std::uint8_t b) {
  constexpr char digits[] = "0123456789ABCDEF";
  wire += digits[b >> 4U];
  wire += digits[b & 0xFU];
}

struct mock_spi : hal::spi_base {
  static auto transfer(std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t> rx, hal::milliseconds)
    -> hal::result<> {
    for (auto const b : tx) {
      put_hex(b);
      next = b & 0x3FU;
    }
    for (auto &b : rx) {
      b = file[next++ % file.size()];
    }
    return {};
  }
};

struct mock_cs {
  void write(bool high) const { wire += high ? 'H' : 'L'; }
};

using gyro = hal::device::i3g4250d<mock_spi, mock_cs{}>;
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: WHO_AM_I read, then CTRL_REG1 0x0F (100 Hz, on, XYZ)"_test = [] {
    wire.clear();
    file[0x0F] = 0xD3;
    expect(gyro::init().has_value());
    expect(wire == "H" "L8FH" "L200FH") << wire;
  };

  "init: a wrong WHO_AM_I is another chip (L3GD20: 0xD4)"_test = [] {
    wire.clear();
    file[0x0F] = 0xD4;
    auto const r = gyro::init();
    expect(not r and r.error() == hal::Error::bus);
    expect(wire == "HL8FH") << wire;
  };

  "rate: one burst from OUT_X_L with read and increment bits"_test = [] {
    wire.clear();
    std::array<std::uint8_t, 6> const out{0x10, 0x00, 0xF0, 0xFF, 0x00, 0x80};
    for (unsigned i = 0; i < 6; ++i) {
      file[0x28 + i] = out[i];
    }
    auto const w = gyro::rate();
    expect(wire == "LE8H") << wire;
    expect(w.has_value() and w->x == 16 and w->y == -16 and w->z == -32768);
  };
}
