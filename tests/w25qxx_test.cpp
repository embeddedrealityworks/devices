// The W25Qxx against a simulated chip: JEDEC id, erase and page program
// with write enable and WIP polling, programs split at page boundaries, and
// reads.
#include "mocks.hpp"

#include <hal/device/w25qxx.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
// 64 KB of NOR: commands framed by CS, page programs wrap in their page.
struct chip {
  std::vector<std::uint8_t> mem = std::vector<std::uint8_t>(64 * 1024, 0xFF);
  std::vector<std::uint8_t> frame;
  bool                      selected = false, wel = false, stuck = false;
  int                       busy = 0, polls = 0, unwritten = 0;

  auto addr() const -> std::uint32_t {
    return std::uint32_t{frame[1]} << 16U | std::uint32_t{frame[2]} << 8U |
           frame[3];
  }

  auto byte(std::uint8_t in) -> std::uint8_t {
    if (not selected) {
      return 0xFF;
    }
    frame.push_back(in);
    auto const i = frame.size() - 1;
    switch (frame[0]) {
    case 0x9F:
      return i >= 1 and i <= 3
               ? std::array<std::uint8_t, 3>{0xEF, 0x40, 0x17}[i - 1]
               : 0xFF;
    case 0x05:
      ++polls;
      return stuck or busy > 0 ? (--busy, 0x03) : 0x00;
    case 0x03:
      return i >= 4 ? mem[addr() + i - 4] : 0xFF;
    default:
      return 0xFF;
    }
  }

  void end() {
    if (frame.empty()) {
      return;
    }
    if (frame[0] == 0x06) {
      wel = true;
    } else if ((frame[0] == 0x02 or frame[0] == 0x20) and not wel) {
      ++unwritten;
    } else if (frame[0] == 0x02) {
      auto const a = addr();
      for (std::size_t k = 4; k < frame.size(); ++k) {
        mem[(a & ~0xFFU) | ((a + k - 4) & 0xFFU)] &= frame[k];
      }
      wel = false, busy = 2;
    } else if (frame[0] == 0x20) {
      std::fill_n(mem.begin() + (addr() & ~0xFFFU), 4096, 0xFF);
      wel = false, busy = 3;
    }
    frame.clear();
  }
};

inline chip nor;

using cs = mock::pin_to<[](bool high) {
  if (high) {
    nor.end();
  }
  nor.selected = not high;
}>;

using spi = mock::spi_to<[](std::span<std::uint8_t const> tx,
                            std::span<std::uint8_t>       rx) -> hal::result<> {
  for (std::size_t i = 0; i < std::max(tx.size(), rx.size()); ++i) {
    auto const out = nor.byte(i < tx.size() ? tx[i] : 0xFF);
    if (i < rx.size()) {
      rx[i] = out;
    }
  }
  return {};
}>;

using flash = hal::device::w25qxx<spi, cs{}, 64>;
static_assert(hal::flash_memory<flash>);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "jedec id"_test = [] {
    expect(mock::wait(flash::jedec_id()).value() == 0xEF'4017U);
  };

  "program across a page boundary, read back"_test = [] {
    nor = {};
    std::vector<std::byte> in(300);
    for (std::size_t i = 0; i < in.size(); ++i) {
      in[i] = static_cast<std::byte>(i);
    }
    expect(mock::wait(flash::program(0x1F0, in))
             .has_value()); // 16 bytes, 256, then 28
    expect(nor.unwritten == 0);
    std::vector<std::byte> out(300);
    expect(mock::wait(flash::read(0x1F0, out)).has_value());
    expect(std::ranges::equal(out, in));
    expect(nor.mem[0x1EF] == 0xFF and nor.mem[0x1F0 + 300] == 0xFF);
  };

  "erase waits for WIP, clears the whole sector"_test = [] {
    nor = {};
    std::fill_n(nor.mem.begin() + 4096, 8192, std::uint8_t{0});
    nor.polls = 0;
    expect(mock::wait(flash::erase(4096 + 100)).has_value());
    expect(nor.polls == 4); // busy three times, then done
    expect(
      std::all_of(nor.mem.begin() + 4096, nor.mem.begin() + 8192, [](auto b) {
        return b == 0xFF;
      }));
    expect(nor.mem[8192] == 0);
    expect(flash::block_at(4096 + 100) == hal::flash_block{4096, 4096});
  };

  "stuck busy times out, out of range is denied"_test = [] {
    nor       = {};
    nor.stuck = true;
    expect(mock::wait(flash::erase(0), 20 * ms).error() == hal::Error::timeout);
    expect(mock::wait(flash::erase(64 * 1024)).error() == hal::Error::denied);
    std::array<std::byte, 2> two{};
    expect(mock::wait(flash::read(64 * 1024 - 1, two)).error() ==
           hal::Error::denied);
  };
}
