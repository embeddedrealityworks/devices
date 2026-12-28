// The TFT drivers' drawing loop on a bus that is done before the next chunk is
// encoded: every pixel arrives and the stack does not grow with the chunks.
#include "mocks.hpp"

#include <hal/device/detail/mipi_dcs.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace {
std::uintptr_t deepest = 0;

// A pixel that takes a tick to encode: the transfer ends meanwhile.
struct slow_pixel {
  std::uint8_t v;
};

constexpr auto dcs_bytes(slow_pixel p) -> std::array<std::byte, 1> {
  if not consteval {
    int here = 0;
    deepest  = std::min(deepest, reinterpret_cast<std::uintptr_t>(&here));
    mock::clock::time += 1 * mock::ms;
    mock::timer::tick(async::injected_timer_manager<>);
  }
  return {std::byte{p.v}};
}

using lcd = erworks::hal::device::detail::mipi_dcs<mock::spi,
                                                   mock::pin<'L', 'H'>{},
                                                   mock::pin<'c', 'd'>{},
                                                   slow_pixel,
                                                   64,
                                                   1000>;

// The stack a blit of this many chunks takes; 0 if a pixel is wrong.
auto stack_for(unsigned chunks) -> std::uintptr_t {
  std::vector<slow_pixel> px(std::size_t{64} * chunks);
  for (std::size_t i = 0; i < px.size(); ++i) {
    px[i].v = static_cast<std::uint8_t>(i * 7 + i / 256);
  }
  mock::reset();
  static std::vector<std::uint8_t> sent;
  sent.clear();
  mock::on_write = [](auto tx) {
    if (tx.size() == 64) {
      sent.insert(sent.end(), tx.begin(), tx.end());
    }
  };
  int top = 0;
  deepest = reinterpret_cast<std::uintptr_t>(&top);
  bool const ok =
    mock::wait(
      lcd::blit(
        erworks::hal::rect{0, 0, 64, static_cast<std::uint16_t>(chunks)}, px))
      .has_value();
  return ok and std::ranges::equal(sent, px, {}, {}, &slow_pixel::v)
           ? reinterpret_cast<std::uintptr_t>(&top) - deepest
           : 0;
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "an encoder slower than the bus: whole, and the stack stays flat"_test = [] {
    auto const few  = stack_for(10);
    auto const many = stack_for(1000);
    expect(few != 0U and many == few) << few << many;
  };
}
