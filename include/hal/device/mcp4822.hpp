#pragma once

// MCP4822 dual 12-bit DAC on SPI (mode 0 or 3, up to 20 MHz), internal
// 2.048 V reference. A hal::dac_device, so it is used like an on-chip DAC:
//
//   constexpr hal::pin<mcu::gpiob, 12> dac_cs{};
//   using dac = hal::device::mcp4822<hal::spi<mcu::spi2>, dac_cs>;
//   dac::init();                                      // CS high
//   auto r = dac{}.write_millivolts(0, 1000 * mV, 1 * ms);
//
// Each channel is a write-only groov register, a 16-bit command word sent
// MSB first: bit 15 the channel (the register address), 13 gain 1x, 12
// active (not shut down), 11-0 the code. /LDAC tied low: the output follows
// when CS goes up.
#include <hal/dac.hpp>
#include <hal/device/detail/groov_bus.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <groov/groov.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstdint>

namespace erworks::hal::device {

enum class Mcp4822Gain : std::uint8_t { x1, x2 }; // full scale 2048 or 4096 mV

struct mcp4822_config {
  Mcp4822Gain gain = Mcp4822Gain::x1;
};

namespace mcp4822_detail {
  template <typename Spi, auto Cs>
  struct bus {
    // shortcut: a fixed timeout, a 16-bit transfer takes microseconds; pass
    // dac_device's timeout through when a slow bus needs it.
    static constexpr milliseconds timeout =
      10 * mp_units::si::milli<mp_units::si::second>;

    template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
    static auto write(std::uint16_t addr, decltype(Mask) value)
      -> async::sender auto {
      return async::just_result_of([=] {
               auto const word = static_cast<std::uint16_t>(
                 value | IdValue | (addr << 15U));
               std::array<std::uint8_t, 2> const tx{
                 static_cast<std::uint8_t>(word >> 8U),
                 static_cast<std::uint8_t>(word)};
               Cs.write(false);
               auto const r = Spi{}.write(tx, timeout);
               Cs.write(true);
               return r;
             }) |
             async::let_value(
               [](result<> r) { return detail::from_result(r); });
    }

    // Write-only: no reads.
    template <stdx::ct_string, auto Mask>
    static auto read(std::uint16_t) -> async::sender auto {
      return async::just(decltype(Mask){});
    }
  };

  template <stdx::ct_string Name, std::uint16_t Channel>
  using channel =
    groov::reg<Name, std::uint16_t, Channel, groov::w::replace,
               groov::field<"gain_1x", bool, 13, 13>,
               groov::field<"active", bool, 12, 12>,
               groov::field<"code", std::uint16_t, 11, 0>>;

  template <typename Bus>
  using group = groov::group<"mcp4822", Bus, channel<"a", 0>, channel<"b", 1>>;
} // namespace mcp4822_detail

template <spi_bus Spi, auto Cs, mcp4822_config C = mcp4822_config{}>
struct mcp4822 : dac_base {
  static constexpr unsigned   channels   = 2;
  static constexpr unsigned   bits       = 12;
  static constexpr millivolts full_scale =
    (C.gain == Mcp4822Gain::x1 ? 2048U : 4096U) *
    mp_units::si::milli<mp_units::si::volt>;

  static constexpr auto regs =
    mcp4822_detail::group<mcp4822_detail::bus<Spi, Cs>>{};

  // CS idles high; the pin and the SPI bus are the application's to set up.
  static void init() { Cs.write(true); }

  // Channel 0 is A, 1 is B; the code is cut to 12 bits.
  static auto write(unsigned channel, std::uint16_t code, milliseconds)
    -> result<> {
    using namespace groov::literals;
    bool const          gain_1x = C.gain == Mcp4822Gain::x1;
    std::uint16_t const c       = code & 0xFFFU;
    if (channel == 0) {
      return detail::sync(groov::write(regs("a.code"_f = c, "a.active"_f = true,
                                            "a.gain_1x"_f = gain_1x)));
    }
    return detail::sync(groov::write(
      regs("b.code"_f = c, "b.active"_f = true, "b.gain_1x"_f = gain_1x)));
  }

  // The channel's output off (high impedance, 500 kOhm to ground).
  static auto shutdown(unsigned channel) -> result<> {
    using namespace groov::literals;
    if (channel == 0) {
      return detail::sync(groov::write(regs("a.active"_f = false)));
    }
    return detail::sync(groov::write(regs("b.active"_f = false)));
  }
};

} // namespace erworks::hal::device
