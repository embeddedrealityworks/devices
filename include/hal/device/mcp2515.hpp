#pragma once

/// @defgroup mcp2515 MCP2515 CAN controller
/// Microchip MCP2515 CAN controller on SPI (mode 0 or 3, up to 10 MHz): a
/// hal::can_bus. Bit timing from the crystal at compile time; any frame is
/// received (masks open, RXB0 rolling over into RXB1); send() uses TXB0 and
/// waits until the frame is on the bus.
///
/// @code
/// // bus: a hal::spi
/// using can =
///   hal::device::mcp2515<bus, cs, 8'000'000, {.bitrate = 500'000 * Hz}>;
/// can{}.init() |
///   async::seq(can{}.send({.id = 0x123, .dlc = 2, .data = {1, 2}}));
/// // completes with a can_frame
/// can{}.receive() | hal::timeout_after(100 * ms);
/// @endcode
///
/// shortcut: polled (no INT pin), one TX buffer, no filters; add them when a
/// node must keep up with a busy bus.
#include <hal/can.hpp>
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>
#include <async/variant_sender.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup mcp2515
/// @{

/// The MCP2515's bit timing: N time quanta a bit, BRP, and the segments.
struct mcp2515_timing {
  std::uint32_t tq = 0, brp = 0, prop = 0, ps1 = 0, ps2 = 0;

  /// The longest N (8 to 16 quanta) that divides the crystal exactly; a
  /// sample point near 75 %.
  static constexpr auto of(std::uint32_t osc, std::uint32_t bitrate)
    -> mcp2515_timing {
    for (std::uint32_t n = 16; n >= 8; --n) {
      if (osc % (2 * n * bitrate) == 0 and osc / (2 * n * bitrate) <= 64) {
        std::uint32_t const ps2  = n / 4 < 2 ? 2 : n / 4;
        std::uint32_t const ps1  = (n - 1 - ps2) / 2;
        std::uint32_t const prop = n - 1 - ps2 - ps1;
        return {n, osc / (2 * n * bitrate) - 1, prop, ps1, ps2};
      }
    }
    return {};
  }

  /// CNF1 (SJW 1, BRP), CNF2 (BTLMODE, PHSEG1, PRSEG), CNF3 (PHSEG2).
  [[nodiscard]] constexpr auto cnf() const -> std::array<std::uint8_t, 3> {
    return {static_cast<std::uint8_t>(brp),
            static_cast<std::uint8_t>(0x80 | (ps1 - 1) << 3 | (prop - 1)),
            static_cast<std::uint8_t>(ps2 - 1)};
  }
};

/// An MCP2515: a hal::can_bus.
/// @tparam Spi the bus.
/// @tparam Cs its chip select pin.
/// @tparam Osc the crystal, Hz.
/// @tparam C bit rate and mode (no silent_loopback on this chip).
template <spi_driver    Spi,
          auto          Cs,
          std::uint32_t Osc,
          can_config    C = can_config{}>
struct mcp2515 {
  static constexpr auto timing = mcp2515_timing::of(Osc, hz<C.bitrate>);
  static_assert(timing.tq != 0,
                "mcp2515: the crystal does not divide to this bit rate");
  static_assert(C.mode != CanMode::silent_loopback,
                "mcp2515: no silent loopback mode");
  /// CANCTRL.REQOP: normal 0, loopback 2, listen-only 3.
  static constexpr std::uint8_t opmode = C.mode == CanMode::normal     ? 0
                                         : C.mode == CanMode::loopback ? 2
                                                                       : 3;

  static constexpr std::uint8_t reset = 0xC0, read = 0x03, write = 0x02,
                                modify = 0x05, status = 0xA0, load_tx0 = 0x40,
                                rts0 = 0x81, read_rx0 = 0x90, read_rx1 = 0x94;
  static constexpr std::uint8_t canstat = 0x0E, canctrl = 0x0F, cnf3 = 0x28,
                                rxb0ctrl = 0x60, rxb1ctrl = 0x70,
                                txb0ctrl      = 0x30;
  static constexpr std::uint8_t configuration = 4; ///< OPMOD after a reset.
  static constexpr std::uint8_t txreq = 0x08; ///< TXB0CTRL: a frame is waiting.

  /// Reset, bit timing, receive everything, the mode.
  /// @return a sender; fails with Error::timeout when the mode never changes
  /// (no chip).
  static auto init() -> async::sender auto {
    constexpr auto c = timing.cnf();
    return command(reset) | async::seq(wait_mode(configuration)) |
           async::seq(
             command(write, cnf3, c[2], c[1], c[0])) |  // CNF3, CNF2, CNF1
           async::seq(command(write, rxb0ctrl, 0x64)) | // any frame, BUKT
           async::seq(command(write, rxb1ctrl, 0x60)) |
           async::seq(command(modify, canctrl, 0xE0, opmode << 5U)) |
           async::seq(wait_mode(opmode));
  }

  /// Sends f from TXB0.
  /// @return a sender that completes when the frame is on the bus, or fails
  /// with Error::denied for a DLC over 8. The controller keeps retrying a frame
  /// that nobody acknowledges; if the sender is stopped, the frame is aborted.
  static auto send(can_frame const &f) -> async::sender auto {
    return check(f.dlc <= 8, Error::denied) | async::let_value([f] {
             return wait_sent() | async::seq(with_cleanup(
                                    load(f) | async::seq(command(rts0)) |
                                      async::seq(wait_sent()),
                                    command(modify, txb0ctrl, txreq, 0)));
           });
  }

  /// Completes with the next frame from RXB0 or RXB1.
  static auto receive() -> async::sender auto {
    return async::just(std::uint8_t{}) |
           async::let_value([](std::uint8_t &full) {
             return poll_until(read_status(),
                               [&full](std::uint8_t s) {
                                 full = s & 3U;
                                 return full != 0;
                               }) |
                    // READ RX BUFFER clears the buffer's flag when CS goes up.
                    async::let_value([&full] {
                      std::array<std::byte, 14> tx{
                        std::byte{(full & 1U) != 0 ? read_rx0 : read_rx1}};
                      return detail::spi_exchange<Spi, Cs>(tx);
                    }) |
                    async::then([](auto const &rx) {
                      std::array<std::uint8_t, 13> b{};
                      std::ranges::transform(std::span{rx}.subspan(1),
                                             b.begin(), detail::u8);
                      return decode(b);
                    });
           });
  }

  /// SIDH, SIDL, EID8, EID0 for f's id.
  static constexpr auto encode(can_frame const &f)
    -> std::array<std::uint8_t, 4> {
    auto const id = f.id;
    if (not f.extended) {
      return {static_cast<std::uint8_t>(id >> 3),
              static_cast<std::uint8_t>((id & 7U) << 5), 0, 0};
    }
    return {static_cast<std::uint8_t>(id >> 21),
            static_cast<std::uint8_t>(((id >> 18) & 7U) << 5 | 0x08 |
                                      ((id >> 16) & 3U)),
            static_cast<std::uint8_t>(id >> 8), static_cast<std::uint8_t>(id)};
  }

  /// A frame from a receive buffer: SIDH, SIDL, EID8, EID0, DLC, 8 data.
  static constexpr auto decode(std::span<std::uint8_t const, 13> b)
    -> can_frame {
    can_frame f{};
    f.extended = (b[1] & 0x08U) != 0;
    if (f.extended) {
      f.id = std::uint32_t{b[0]} << 21 | std::uint32_t(b[1] >> 5) << 18 |
             std::uint32_t(b[1] & 3U) << 16 | std::uint32_t{b[2]} << 8 | b[3];
      f.remote = (b[4] & 0x40U) != 0;
    } else {
      f.id     = std::uint32_t{b[0]} << 3 | b[1] >> 5;
      f.remote = (b[1] & 0x10U) != 0; // SRR
    }
    f.dlc =
      std::min<std::uint8_t>(b[4] & 0x0FU, 8); // DLC 9-15 still carry 8 bytes
    std::copy(b.begin() + 5, b.end(), f.data.begin());
    return f;
  }

private:
  /// An instruction and its bytes, in one frame.
  static auto command(auto... bytes) -> async::sender auto {
    return detail::spi_frame<Spi, Cs>(detail::to_bytes(bytes...));
  }

  static auto load(can_frame const &f) -> async::sender auto {
    auto const                id = encode(f);
    std::array<std::byte, 14> b{};
    std::ranges::copy(detail::to_bytes(load_tx0, id[0], id[1], id[2], id[3],
                                       f.dlc | (f.remote ? 0x40U : 0U)),
                      b.begin());
    std::ranges::copy(std::as_bytes(std::span{f.data}), b.begin() + 6);
    std::size_t const size = 6U + (f.remote ? 0U : f.dlc);
    return async::just(b) | async::let_value([size](auto const &tx) {
             return with_chip_select(
               Cs, detail::bus<Spi>.write(std::span{tx}.first(size)));
           });
  }

  static auto read_register(std::uint8_t a) -> async::sender auto {
    return detail::spi_exchange<Spi, Cs>(detail::to_bytes(read, a, 0)) |
           async::then([](auto const &rx) {
             return detail::u8(rx[2]);
           });
  }

  static auto read_status() -> async::sender auto {
    return detail::spi_exchange<Spi, Cs>(detail::to_bytes(status, 0)) |
           async::then([](auto const &rx) {
             return detail::u8(rx[1]);
           });
  }

  /// Until CANSTAT.OPMOD is m.
  static auto wait_mode(std::uint8_t m) -> async::sender auto {
    using namespace units;
    return poll_until(read_register(canstat),
                      [m](std::uint8_t s) {
                        return s >> 5U == m;
                      }) |
           timeout_after(20 * ms);
  }

  /// Until TXB0 has nothing to send.
  static auto wait_sent() -> async::sender auto {
    return poll_until(read_register(txb0ctrl), [](std::uint8_t c) {
      return (c & txreq) == 0;
    });
  }
};

/// @}
} // namespace erworks::hal::device
