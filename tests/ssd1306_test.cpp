// The SSD1306 groov bus on a mock I2C bus that records each transfer.
#include <hal/device/ssd1306.hpp>

#include <async/start_detached.hpp>
#include <async/then.hpp>
#include <boost/ut.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace hal = erworks::hal;

namespace {
using bytes = std::vector<std::uint8_t>;
std::vector<bytes> sent;
std::uint8_t       to{};
hal::result<>      outcome{};

struct mock_i2c : hal::i2c_base {
  static auto transfer(std::uint8_t addr, std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t>, hal::milliseconds)
    -> hal::result<> {
    to = addr;
    sent.emplace_back(tx.begin(), tx.end());
    return outcome;
  }
};

// Interrupt writes: begin_write records, the test plays the ISR.
struct irq_i2c : mock_i2c {
  static constexpr auto tx_trigger = stdx::ct_string{"oled_test_tx"};
  static void begin_write(std::uint8_t addr, std::span<std::uint8_t const> tx) {
    to = addr;
    sent.emplace_back(tx.begin(), tx.end());
  }
};

using oled     = hal::device::ssd1306<mock_i2c>;
static_assert(hal::pixel_display<oled>);
using irq_oled = hal::device::ssd1306<irq_i2c>;
} // namespace

auto main() -> int {
  using namespace boost::ut;
  using namespace groov::literals;

  "a flag command ORs its value into the opcode"_test = [] {
    sent.clear();
    expect(oled::write("display.on"_f = true).has_value());
    expect(to == 0x3C);
    expect(sent == std::vector<bytes>{{0x00, 0xAF}});
  };

  "a command with a parameter sends both"_test = [] {
    sent.clear();
    expect(oled::write("contrast.level"_f = 0x7F).has_value());
    expect(oled::write("charge_pump.on"_f = true,
                       "charge_pump.fixed"_f = 0b00010)
             .has_value());
    expect(oled::write("columns.start"_f = 0, "columns.end"_f = 127)
             .has_value());
    expect(sent == std::vector<bytes>{
                     {0x00, 0x81, 0x7F}, {0x00, 0x8D, 0x14}, {0x00, 0x21, 0, 127}});
  };

  "init ends with the display on"_test = [] {
    sent.clear();
    expect(oled::init().has_value());
    expect(sent.size() == 16_u);
    expect(sent.front() == bytes{0x00, 0xAE} and sent.back() == bytes{0x00, 0xAF});
  };

  "show sends the frame as display data"_test = [] {
    sent.clear();
    oled::frame f{};
    f.set(0, 0);
    f.set(127, 63);
    f.set(200, 0); // off screen: ignored
    expect(oled::show(f).has_value());
    expect(sent.size() == 3_u); // columns, pages, data
    expect(sent[1] == bytes{0x00, 0x22, 0, 7});
    expect(sent[2].size() == 1025_u and sent[2][0] == 0x40);
    expect(sent[2][1] == 0x01 and sent[2][1024] == 0x80);
  };

  "async_show sends the window, then the frame from the interrupt"_test = [] {
    sent.clear();
    irq_oled::frame f{};
    f.set(0, 0);
    bool       done    = false;
    auto const started = async::start_detached(
      irq_oled::async_show(f) | async::then([&] { done = true; }));
    expect(static_cast<bool>(started));
    expect(sent.size() == 3_u and not done);
    expect(sent[2].size() == 1025_u and sent[2][1] == 0x01);
    irq_i2c{}.complete_write({});
    expect(done);
  };

  "a NACK comes back as the result"_test = [] {
    outcome      = std::unexpected(hal::Error::nack);
    auto const r = oled::write("invert.on"_f = true);
    expect(not r and r.error() == hal::Error::nack);
    outcome = {};
  };

  "text draws font columns"_test = [] {
    oled::frame f{};
    expect(f.text(0, 0, "A") == 6_u); // 5 columns and a space
    expect(f.bytes[1] == 0x7E and f.bytes[2] == 0x11 and f.bytes[5] == 0x7E);
    expect(f.bytes[6] == 0x00);
    // From row 4 'A' straddles pages 0 and 1: 0x7E << 4 splits in two.
    oled::frame g{};
    g.text(0, 4, "A");
    expect(g.bytes[1] == 0xE0 and g.bytes[1 + oled::width] == 0x07);
    // Outside the font: '?'.
    oled::frame h{};
    h.text(0, 0, "\x01");
    expect(h.bytes[1] == 0x02 and h.bytes[3] == 0x51);
  };
}
