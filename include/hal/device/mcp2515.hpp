#pragma once

/// @defgroup mcp2515 MCP2515 CAN controller
/// Microchip MCP2515 CAN controller on SPI (mode 0 or 3, up to 10 MHz): a
/// hal::can_bus. Bit timing from the crystal at compile time; any frame is
/// received (masks open, RXB0 rolling over into RXB1); send() uses TXB0 and
/// waits until the frame is on the bus.
///
/// @code
/// using can = hal::device::mcp2515<hal::spi<mcu::spi1>, cs, hal::clock,
///                                   8'000'000, {.bitrate = 500'000 * Hz}>;
/// can{}.init();
/// can{}.send({.id = 0x123, .dlc = 2, .data = {1, 2}}, 10 * ms);
/// auto f = can{}.receive(100 * ms);   // a can_frame, or Error::timeout
/// @endcode
///
/// shortcut: polled (no INT pin), one TX buffer, no filters; add them when a
/// node must keep up with a busy bus.
#include <hal/can.hpp>
#include <hal/error.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <algorithm>
#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup mcp2515
/// @{

/// The MCP2515's bit timing: N time quanta a bit, BRP, and the segments.
struct mcp2515_timing {
  std::uint32_t tq = 0, brp = 0, prop = 0, ps1 = 0, ps2 = 0;

  /// The longest N (8 to 16 quanta) that divides the crystal exactly; a
  /// sample point near 75 %.
  static constexpr auto of(std::uint32_t osc, std::uint32_t bitrate) -> mcp2515_timing {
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
    return {static_cast<std::uint8_t>(brp), static_cast<std::uint8_t>(0x80 | (ps1 - 1) << 3 | (prop - 1)),
            static_cast<std::uint8_t>(ps2 - 1)};
  }
};

/// An MCP2515: a hal::can_bus.
/// @tparam Spi the bus.
/// @tparam Cs its chip select pin.
/// @tparam Clock times the waits.
/// @tparam Osc the crystal, Hz.
/// @tparam C bit rate and mode (no silent_loopback on this chip).
template <spi_bus Spi, auto Cs, monotonic_clock Clock, std::uint32_t Osc, can_config C = can_config{}>
struct mcp2515 {
  static constexpr auto timing = mcp2515_timing::of(Osc, hz<C.bitrate>);
  static_assert(timing.tq != 0, "mcp2515: the crystal does not divide to this bit rate");
  static_assert(C.mode != CanMode::silent_loopback, "mcp2515: no silent loopback mode");
  /// CANCTRL.REQOP: normal 0, loopback 2, listen-only 3.
  static constexpr std::uint8_t opmode = C.mode == CanMode::normal ? 0 : C.mode == CanMode::loopback ? 2 : 3;

  static constexpr std::uint8_t reset = 0xC0, read = 0x03, write = 0x02, modify = 0x05, status = 0xA0,
                                load_tx0 = 0x40, rts0 = 0x81, read_rx0 = 0x90, read_rx1 = 0x94;
  static constexpr std::uint8_t canstat = 0x0E, canctrl = 0x0F, cnf3 = 0x28, rxb0ctrl = 0x60, rxb1ctrl = 0x70,
                                txb0ctrl = 0x30;
  static constexpr milliseconds op_timeout = 10 * mp_units::si::milli<mp_units::si::second>;

  /// Reset, bit timing, receive everything, the mode.
  /// @return nothing; Error::timeout when the mode never changes (no chip).
  static auto init() -> result<> {
    if (auto r = cmd(std::array<std::uint8_t, 1>{reset}); not r) {
      return r;
    }
    if (auto r = mode(4); not r) { // configuration mode after reset
      return r;
    }
    auto const c = timing.cnf();
    // CNF3, CNF2, CNF1 are consecutive from 0x28.
    if (auto r = cmd(std::array<std::uint8_t, 5>{write, cnf3, c[2], c[1], c[0]}); not r) {
      return r;
    }
    if (auto r = cmd(std::array<std::uint8_t, 3>{write, rxb0ctrl, 0x64}); not r) { // any frame, BUKT
      return r;
    }
    if (auto r = cmd(std::array<std::uint8_t, 3>{write, rxb1ctrl, 0x60}); not r) {
      return r;
    }
    return mode(opmode);
  }

  /// Sends f from TXB0 and waits until it is on the bus.
  /// @return nothing; Error::denied for a DLC over 8; Error::timeout (no ACK:
  /// the controller keeps retrying until then).
  static auto send(can_frame const &f, milliseconds t) -> result<> {
    if (f.dlc > 8) {
      return std::unexpected(Error::denied);
    }
    auto const expired = Clock{}.deadline(t);
    if (auto r = wait_tx_free(expired); not r) {
      return r;
    }
    std::array<std::uint8_t, 14> b{load_tx0};
    auto const id = encode(f);
    std::copy(id.begin(), id.end(), b.begin() + 1);
    b[5] = static_cast<std::uint8_t>(f.dlc | (f.remote ? 0x40 : 0));
    std::copy(f.data.begin(), f.data.begin() + f.dlc, b.begin() + 6);
    if (auto r = cmd(std::span{b}.first(6U + (f.remote ? 0U : f.dlc))); not r) {
      return r;
    }
    if (auto r = cmd(std::array<std::uint8_t, 1>{rts0}); not r) {
      return r;
    }
    auto r = wait_tx_free(expired);
    if (not r) { // abort it, so the next send starts clean
      static_cast<void>(cmd(std::array<std::uint8_t, 4>{modify, txb0ctrl, 0x08, 0x00}));
    }
    return r;
  }

  /// The next frame from RXB0 or RXB1.
  /// @return a frame; Error::timeout.
  static auto receive(milliseconds t) -> result<can_frame> {
    auto const expired = Clock{}.deadline(t);
    while (true) {
      auto const s = read_status();
      if (not s) {
        return std::unexpected(s.error());
      }
      if ((*s & 3U) != 0) {
        // READ RX BUFFER clears the buffer's flag when CS goes up.
        std::array<std::uint8_t, 14> b{(*s & 1U) != 0 ? read_rx0 : read_rx1};
        if (auto r = cmd(b, b); not r) {
          return std::unexpected(r.error());
        }
        return decode(std::span<std::uint8_t const, 13>{b.data() + 1, 13});
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// SIDH, SIDL, EID8, EID0 for f's id.
  static constexpr auto encode(can_frame const &f) -> std::array<std::uint8_t, 4> {
    auto const id = f.id;
    if (not f.extended) {
      return {static_cast<std::uint8_t>(id >> 3), static_cast<std::uint8_t>((id & 7U) << 5), 0, 0};
    }
    return {static_cast<std::uint8_t>(id >> 21), static_cast<std::uint8_t>(((id >> 18) & 7U) << 5 | 0x08 | ((id >> 16) & 3U)),
            static_cast<std::uint8_t>(id >> 8), static_cast<std::uint8_t>(id)};
  }
  /// A frame from a receive buffer: SIDH, SIDL, EID8, EID0, DLC, 8 data.
  static constexpr auto decode(std::span<std::uint8_t const, 13> b) -> can_frame {
    can_frame f{};
    f.extended = (b[1] & 0x08U) != 0;
    if (f.extended) {
      f.id     = std::uint32_t{b[0]} << 21 | std::uint32_t(b[1] >> 5) << 18 | std::uint32_t(b[1] & 3U) << 16 |
             std::uint32_t{b[2]} << 8 | b[3];
      f.remote = (b[4] & 0x40U) != 0;
    } else {
      f.id     = std::uint32_t{b[0]} << 3 | b[1] >> 5;
      f.remote = (b[1] & 0x10U) != 0; // SRR
    }
    f.dlc = std::min<std::uint8_t>(b[4] & 0x0FU, 8); // DLC 9-15 still carry 8 bytes
    std::copy(b.begin() + 5, b.end(), f.data.begin());
    return f;
  }

private:
  static auto cmd(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx = {}) -> result<> {
    Cs.write(false);
    auto r = Spi{}.transfer(tx, rx, op_timeout);
    Cs.write(true);
    return r;
  }
  static auto reg(std::uint8_t a) -> result<std::uint8_t> {
    std::array<std::uint8_t, 3> b{read, a, 0};
    if (auto r = cmd(b, b); not r) {
      return std::unexpected(r.error());
    }
    return b[2];
  }
  static auto read_status() -> result<std::uint8_t> {
    std::array<std::uint8_t, 2> b{status, 0};
    if (auto r = cmd(b, b); not r) {
      return std::unexpected(r.error());
    }
    return b[1];
  }
  // REQOP, then CANSTAT.OPMOD until it follows.
  static auto mode(std::uint8_t m) -> result<> {
    if (m != 4) {
      if (auto r = cmd(std::array<std::uint8_t, 4>{modify, canctrl, 0xE0, static_cast<std::uint8_t>(m << 5)}); not r) {
        return r;
      }
    }
    auto const expired = Clock{}.deadline(op_timeout);
    while (true) {
      auto const s = reg(canstat);
      if (not s) {
        return std::unexpected(s.error());
      }
      if ((*s >> 5) == m) {
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
  static auto wait_tx_free(auto const &expired) -> result<> {
    while (true) {
      auto const c = reg(txb0ctrl);
      if (not c) {
        return std::unexpected(c.error());
      }
      if ((*c & 0x08U) == 0) { // TXREQ
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::device
