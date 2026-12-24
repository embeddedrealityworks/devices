#pragma once

/// @defgroup nrf24l01 nRF24L01+ radio
/// Nordic nRF24L01+ 2.4 GHz radio on SPI (mode 0, up to 10 MHz) and a CE
/// pin: a hal::packet_radio. Fixed 32-byte payloads, the first byte the
/// packet's length (up to 31 bytes), 2-byte CRC, the reset addresses
/// (E7E7E7E7E7) on pipe 0, no auto-acknowledge, so any two radios on the
/// same channel and rate talk.
///
/// @code
/// using radio = hal::device::nrf24l01<hal::spi<mcu::spi1>, cs, ce, hal::clock>;
/// radio{}.init({.frequency = 2'476'000'000U * Hz, .bitrate = 250'000 * Hz}, 10 * ms);
/// radio{}.send(packet, 10 * ms);
/// auto n = radio{}.receive(buf, 1000 * ms);
/// @endcode
///
/// shortcut: no auto-ack/retries and no addresses of its own; add them
/// (dynamic payloads, EN_AA, SETUP_RETR) when a link must be reliable.
#include <hal/error.hpp>
#include <hal/radio.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup nrf24l01
/// @{

/// An nRF24L01+: a hal::packet_radio.
/// @tparam Spi the bus.
/// @tparam Cs its chip select pin.
/// @tparam Ce the chip enable pin.
/// @tparam Clock times the waits.
template <spi_bus Spi, auto Cs, auto Ce, monotonic_clock Clock>
struct nrf24l01 {
  static constexpr std::uint8_t w_register = 0x20, r_rx_payload = 0x61, w_tx_payload = 0xA0, flush_tx = 0xE1,
                                flush_rx = 0xE2, nop = 0xFF;
  static constexpr std::uint8_t config = 0x00, en_aa = 0x01, en_rxaddr = 0x02, setup_aw = 0x03,
                                setup_retr = 0x04, rf_ch = 0x05, rf_setup = 0x06, status = 0x07, rpd = 0x09,
                                rx_pw_p0 = 0x11;
  /// CONFIG: EN_CRC, CRCO (2 bytes); PWR_UP; PRIM_RX.
  static constexpr std::uint8_t crc = 0x0C, pwr_up = 0x02, prim_rx = 0x01;
  /// STATUS: RX_DR, TX_DS.
  static constexpr std::uint8_t rx_dr = 0x40, tx_ds = 0x20;
  static constexpr std::size_t  payload = 32, max_packet = payload - 1;

  /// RF_SETUP for a rate (250k, 1M, 2M) and power (-18, -12, -6, 0 dBm);
  /// 0xFF for neither.
  static constexpr auto rf_setup_of(radio_config const &c) -> std::uint8_t {
    auto const rate = c.bitrate.numerical_value_in(mp_units::si::hertz);
    std::uint8_t const dr = rate == 250'000 ? 0x20 : rate == 1'000'000 ? 0x00 : rate == 2'000'000 ? 0x08 : 0xFF;
    std::uint8_t const pw = c.power_dbm == 0 ? 6 : c.power_dbm == -6 ? 4 : c.power_dbm == -12 ? 2 : c.power_dbm == -18 ? 0 : 0xFF;
    return dr == 0xFF or pw == 0xFF ? 0xFF : static_cast<std::uint8_t>(dr | pw);
  }

  /// Channel, rate and power, the payload format, then powered up (1.5 ms).
  /// @return nothing; Error::denied for a frequency off 2400-2525 MHz in
  /// whole MHz, or a rate or power the chip lacks; Error::absent when the
  /// chip does not keep a register (not there).
  static auto init(radio_config const &c, milliseconds) -> result<> {
    auto const f = c.frequency.numerical_value_in(mp_units::si::hertz);
    auto const rf = rf_setup_of(c);
    if (f < 2'400'000'000U or f > 2'525'000'000U or f % 1'000'000U != 0 or rf == 0xFF) {
      return std::unexpected(Error::denied);
    }
    Ce.write(false);
    for (auto [r, v] : {std::array<std::uint8_t, 2>{config, crc}, {en_aa, 0}, {en_rxaddr, 1}, {setup_aw, 3},
                        {setup_retr, 0}, {rf_ch, static_cast<std::uint8_t>((f - 2'400'000'000U) / 1'000'000U)},
                        {rf_setup, rf}, {rx_pw_p0, payload}}) {
      if (auto e = write_reg(r, v); not e) {
        return e;
      }
    }
    auto const back = read_reg(setup_aw);
    if (not back) {
      return std::unexpected(back.error());
    }
    if (*back != 3) {
      return std::unexpected(Error::absent);
    }
    static_cast<void>(command(flush_tx));
    static_cast<void>(command(flush_rx));
    static_cast<void>(write_reg(status, rx_dr | tx_ds | 0x10));
    if (auto e = write_reg(config, crc | pwr_up); not e) {
      return e;
    }
    Clock{}.delay(2 * mp_units::si::milli<mp_units::si::second>);
    return {};
  }

  /// Sends one packet (up to 31 bytes).
  /// @return nothing; Error::denied when too long; Error::timeout.
  static auto send(std::span<std::byte const> tx, milliseconds t) -> result<> {
    if (tx.size() > max_packet) {
      return std::unexpected(Error::denied);
    }
    Ce.write(false);
    if (auto e = write_reg(config, crc | pwr_up); not e) {
      return e;
    }
    static_cast<void>(command(flush_tx));
    std::array<std::uint8_t, payload + 1> b{w_tx_payload, static_cast<std::uint8_t>(tx.size())};
    std::transform(tx.begin(), tx.end(), b.begin() + 2, [](std::byte x) { return static_cast<std::uint8_t>(x); });
    if (auto e = frame(b, {}); not e) {
      return e;
    }
    Ce.write(true); // held until TX_DS: one packet goes, then standby II
    auto r = wait_status(tx_ds, t);
    Ce.write(false);
    return r.transform([](std::uint8_t) {});
  }

  /// Listens until a packet arrives; up to rx.size() bytes of it are kept.
  /// @return its length; Error::bus for a length byte over 31 (a foreign
  /// packet); Error::timeout.
  static auto receive(std::span<std::byte> rx, milliseconds t) -> result<std::size_t> {
    if (auto e = write_reg(config, crc | pwr_up | prim_rx); not e) {
      return std::unexpected(e.error());
    }
    Ce.write(true);
    auto const s = wait_status(rx_dr, t);
    Ce.write(false);
    if (not s) {
      return std::unexpected(s.error());
    }
    std::array<std::uint8_t, payload + 1> b{r_rx_payload};
    if (auto e = frame(b, b); not e) {
      return std::unexpected(e.error());
    }
    auto const p = read_reg(rpd);
    last_rssi    = p and (*p & 1U) != 0 ? -64 : -82; // RPD: over -64 dBm or not
    auto const n = std::size_t{b[1]};
    if (n > max_packet) {
      return std::unexpected(Error::bus);
    }
    std::transform(b.begin() + 2, b.begin() + 2 + static_cast<std::ptrdiff_t>(std::min(n, rx.size())), rx.begin(),
                   [](std::uint8_t x) { return std::byte{x}; });
    return n;
  }

  /// The last packet's strength, coarse: the chip only says over -64 dBm or not.
  static auto rssi() -> std::int16_t { return last_rssi; }

private:
  static inline std::int16_t last_rssi = 0;
  static constexpr milliseconds op_timeout = 10 * mp_units::si::milli<mp_units::si::second>;

  static auto frame(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx) -> result<> {
    Cs.write(false);
    auto r = Spi{}.transfer(tx, rx, op_timeout);
    Cs.write(true);
    return r;
  }
  static auto command(std::uint8_t c) -> result<> { return frame(std::array<std::uint8_t, 1>{c}, {}); }
  static auto write_reg(std::uint8_t r, std::uint8_t v) -> result<> {
    return frame(std::array<std::uint8_t, 2>{static_cast<std::uint8_t>(w_register | r), v}, {});
  }
  static auto read_reg(std::uint8_t r) -> result<std::uint8_t> {
    std::array<std::uint8_t, 2> b{r, nop};
    if (auto e = frame(b, b); not e) {
      return std::unexpected(e.error());
    }
    return b[1];
  }
  /// Polls STATUS (a NOP returns it) for a flag, then clears it.
  static auto wait_status(std::uint8_t flag, milliseconds t) -> result<std::uint8_t> {
    auto const expired = Clock{}.deadline(t);
    while (true) {
      std::array<std::uint8_t, 1> s{nop};
      if (auto e = frame(s, s); not e) {
        return std::unexpected(e.error());
      }
      if ((s[0] & flag) != 0) {
        static_cast<void>(write_reg(status, flag));
        return s[0];
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::device
