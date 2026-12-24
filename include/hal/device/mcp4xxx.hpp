#pragma once

/// @defgroup mcp4xxx MCP48xx, MCP49xx DAC
/// Microchip MCP48xx / MCP49xx SPI DACs (mode 0 or 3, up to 20 MHz), one
/// driver for the family; a hal::dac_device, so used like an on-chip DAC:
///
/// @code
/// constexpr hal::pin<mcu::gpiob, 12> dac_cs{};
/// using dac = hal::device::mcp4802<bus, dac_cs>; // bus: a hal::spi
/// dac::init();                                      // CS high
/// dac{}.write_millivolts(0, 1000 * mV) | async::start_detached();
/// @endcode
///
/// The parts differ in resolution, channels and reference (aliases below):
/// @verbatim
/// MCP48x1 / MCP48x2   one / two channels, internal 2.048 V reference
/// MCP49x1 / MCP49x2   one / two channels, VREF pin (optionally buffered)
/// x = 0, 1, 2         8, 10, 12 bits
/// @endverbatim
/// Each channel is a write-only groov register, a 16-bit command word sent
/// MSB first: bit 15 the channel (the register address; 0 on single-channel
/// parts), 14 VREF buffer (MCP49xx; don't care on MCP48xx), 13 gain 1x,
/// 12 active (not shut down), then the code left-aligned at bit 11 (8 bits
/// in 11-4, 10 bits in 11-2). /LDAC tied low: the output follows when CS
/// goes up.
#include <hal/dac.hpp>
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/spi.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/variant_sender.hpp>
#include <groov/groov.hpp>
#include <stdx/ct_string.hpp>

#include <cstdint>
#include <type_traits>
#include <utility>

namespace erworks::hal::device {
/// @addtogroup mcp4xxx
/// @{

enum class Mcp4xxxGain : std::uint8_t { x1, x2 }; ///< full scale vref or 2 vref

/// Which part of the family, and how its reference is used.
struct mcp4xxx_config {
  unsigned    bits     = 12; ///< 8, 10 or 12
  unsigned    channels = 2;  ///< 1 or 2
  /// MCP48xx: the internal 2.048 V; MCP49xx: the voltage on the VREF pin.
  millivolts  vref     = 2048 * mp_units::si::milli<mp_units::si::volt>;
  Mcp4xxxGain gain     = Mcp4xxxGain::x1;
  bool        buffered = false; ///< MCP49xx: VREF input buffer on
};

namespace mcp4xxx_detail {
  template <typename Spi, auto Cs>
  struct bus {
    template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
    static auto write(std::uint16_t addr, decltype(Mask) value) -> async::sender
      auto {
      auto const word = value | IdValue | addr << 15U;
      return detail::spi_frame<Spi, Cs>(detail::to_bytes(word >> 8U, word));
    }

    /// Write-only: no reads.
    template <stdx::ct_string, auto Mask>
    static auto read(std::uint16_t) -> async::sender auto {
      return async::just(decltype(Mask){});
    }
  };

  template <stdx::ct_string Name, std::uint16_t Channel, unsigned Bits>
  using channel =
    groov::reg<Name,
               std::uint16_t,
               Channel,
               groov::w::replace,
               groov::field<"buffered", bool, 14, 14>,
               groov::field<"gain_1x", bool, 13, 13>,
               groov::field<"active", bool, 12, 12>,
               groov::field<"code", std::uint16_t, 11, 12 - Bits>>;

  template <typename Bus, unsigned Bits, unsigned Channels>
  using group = std::conditional_t<
    Channels == 2,
    groov::group<"mcp4xxx", Bus, channel<"a", 0, Bits>, channel<"b", 1, Bits>>,
    groov::group<"mcp4xxx", Bus, channel<"a", 0, Bits>>>;
} // namespace mcp4xxx_detail

/// An MCP48xx or MCP49xx: a hal::dac_device. The aliases below name each part.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
/// @tparam C the part and its reference.
template <spi_driver Spi, auto Cs, mcp4xxx_config C>
struct mcp4xxx : dac_base {
  static_assert(C.bits == 8 or C.bits == 10 or C.bits == 12,
                "mcp4xxx: 8, 10 or 12 bits");
  static_assert(C.channels == 1 or C.channels == 2, "mcp4xxx: 1 or 2 channels");

  static constexpr unsigned   channels = C.channels;
  static constexpr unsigned   bits     = C.bits;
  static constexpr millivolts full_scale =
    C.gain == Mcp4xxxGain::x1 ? C.vref : 2U * C.vref;

  static constexpr auto regs =
    mcp4xxx_detail::group<mcp4xxx_detail::bus<Spi, Cs>, C.bits, C.channels>{};

  /// CS idles high; the pin and the SPI bus are the application's to set up.
  static void init() {
    Cs.write(Level::high);
  }

  /// Channel 0 is A, 1 is B (dual parts); the code is cut to bits.
  /// Another channel is Error::bus.
  static auto write(unsigned channel, std::uint16_t code) -> async::sender
    auto {
    using namespace groov::literals;
    constexpr bool      gain_1x = C.gain == Mcp4xxxGain::x1;
    std::uint16_t const c = code & static_cast<std::uint16_t>((1U << bits) - 1);
    auto                a =
      groov::write(regs("a.code"_f = c, "a.active"_f = true,
                        "a.gain_1x"_f = gain_1x, "a.buffered"_f = C.buffered));
    if constexpr (channels == 2) {
      return on_channel(channel, std::move(a),
                        groov::write(regs("b.code"_f = c, "b.active"_f = true,
                                          "b.gain_1x"_f  = gain_1x,
                                          "b.buffered"_f = C.buffered)));
    } else {
      return on_channel(channel, std::move(a));
    }
  }

  /// The channel's output off (high impedance, 500 kOhm to ground).
  static auto shutdown(unsigned channel) -> async::sender auto {
    using namespace groov::literals;
    auto a = groov::write(regs("a.active"_f = false));
    if constexpr (channels == 2) {
      return on_channel(channel, std::move(a),
                        groov::write(regs("b.active"_f = false)));
    } else {
      return on_channel(channel, std::move(a));
    }
  }

private:
  // The channel's sender, or Error::bus without one.
  static auto on_channel(unsigned           channel,
                         async::sender auto a,
                         async::sender auto... b) -> async::sender auto {
    return async::make_variant_sender(
      channel == 0,
      [&] {
        return std::move(a);
      },
      [&] {
        if constexpr (sizeof...(b) == 0) {
          return async::just_error(Error::bus);
        } else {
          return async::make_variant_sender(
            channel == 1,
            [&] {
              return (std::move(b), ...);
            },
            [] {
              return async::just_error(Error::bus);
            });
        }
      });
  }
};

/// The parts. MCP48xx: internal 2.048 V reference.
template <spi_driver Spi, auto Cs, Mcp4xxxGain G = Mcp4xxxGain::x1>
using mcp4801 = mcp4xxx<Spi, Cs, {.bits = 8, .channels = 1, .gain = G}>;
template <spi_driver Spi, auto Cs, Mcp4xxxGain G = Mcp4xxxGain::x1>
using mcp4811 = mcp4xxx<Spi, Cs, {.bits = 10, .channels = 1, .gain = G}>;
template <spi_driver Spi, auto Cs, Mcp4xxxGain G = Mcp4xxxGain::x1>
using mcp4821 = mcp4xxx<Spi, Cs, {.bits = 12, .channels = 1, .gain = G}>;
template <spi_driver Spi, auto Cs, Mcp4xxxGain G = Mcp4xxxGain::x1>
using mcp4802 = mcp4xxx<Spi, Cs, {.bits = 8, .channels = 2, .gain = G}>;
template <spi_driver Spi, auto Cs, Mcp4xxxGain G = Mcp4xxxGain::x1>
using mcp4812 = mcp4xxx<Spi, Cs, {.bits = 10, .channels = 2, .gain = G}>;
template <spi_driver Spi, auto Cs, Mcp4xxxGain G = Mcp4xxxGain::x1>
using mcp4822 = mcp4xxx<Spi, Cs, {.bits = 12, .channels = 2, .gain = G}>;

/// MCP49xx: Vref is the voltage on the VREF pin(s).
template <spi_driver  Spi,
          auto        Cs,
          millivolts  Vref,
          Mcp4xxxGain G        = Mcp4xxxGain::x1,
          bool        Buffered = false>
using mcp4901 = mcp4xxx<
  Spi,
  Cs,
  {.bits = 8, .channels = 1, .vref = Vref, .gain = G, .buffered = Buffered}>;
template <spi_driver  Spi,
          auto        Cs,
          millivolts  Vref,
          Mcp4xxxGain G        = Mcp4xxxGain::x1,
          bool        Buffered = false>
using mcp4911 = mcp4xxx<
  Spi,
  Cs,
  {.bits = 10, .channels = 1, .vref = Vref, .gain = G, .buffered = Buffered}>;
template <spi_driver  Spi,
          auto        Cs,
          millivolts  Vref,
          Mcp4xxxGain G        = Mcp4xxxGain::x1,
          bool        Buffered = false>
using mcp4921 = mcp4xxx<
  Spi,
  Cs,
  {.bits = 12, .channels = 1, .vref = Vref, .gain = G, .buffered = Buffered}>;
template <spi_driver  Spi,
          auto        Cs,
          millivolts  Vref,
          Mcp4xxxGain G        = Mcp4xxxGain::x1,
          bool        Buffered = false>
using mcp4902 = mcp4xxx<
  Spi,
  Cs,
  {.bits = 8, .channels = 2, .vref = Vref, .gain = G, .buffered = Buffered}>;
template <spi_driver  Spi,
          auto        Cs,
          millivolts  Vref,
          Mcp4xxxGain G        = Mcp4xxxGain::x1,
          bool        Buffered = false>
using mcp4912 = mcp4xxx<
  Spi,
  Cs,
  {.bits = 10, .channels = 2, .vref = Vref, .gain = G, .buffered = Buffered}>;
template <spi_driver  Spi,
          auto        Cs,
          millivolts  Vref,
          Mcp4xxxGain G        = Mcp4xxxGain::x1,
          bool        Buffered = false>
using mcp4922 = mcp4xxx<
  Spi,
  Cs,
  {.bits = 12, .channels = 2, .vref = Vref, .gain = G, .buffered = Buffered}>;

/// @}
} // namespace erworks::hal::device
