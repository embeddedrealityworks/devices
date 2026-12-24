#pragma once

/// @defgroup nrf24l01 nRF24L01+ radio
/// Nordic nRF24L01+ 2.4 GHz radio on SPI (mode 0, up to 10 MHz) and a CE
/// pin: a hal::packet_radio. Fixed 32-byte payloads, the first byte the
/// packet's length (up to 31 bytes), 2-byte CRC, the reset addresses
/// (E7E7E7E7E7) on pipe 0, no auto-acknowledge, so any two radios on the
/// same channel and rate talk.
///
/// @code
/// using radio = hal::device::nrf24l01<bus, cs, ce>; // bus: a hal::spi
/// radio{}.init({.frequency = 2'476'000'000U * Hz, .bitrate = 250'000 * Hz}) |
///   async::seq(radio{}.send(packet));
/// // completes with the length
/// radio{}.receive(buffer) | hal::timeout_after(1000 * ms);
/// @endcode
///
/// shortcut: no auto-ack/retries and no addresses of its own; add them
/// (dynamic payloads, EN_AA, SETUP_RETR) when a link must be reliable.
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/radio.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/let_value.hpp>
#include <async/observe.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace erworks::hal::device {
/// @addtogroup nrf24l01
/// @{

/// An nRF24L01+: a hal::packet_radio.
/// @tparam Spi the bus.
/// @tparam Cs its chip select pin.
/// @tparam Ce the chip enable pin.
template <spi_driver Spi, auto Cs, auto Ce>
struct nrf24l01 {
  static constexpr std::uint8_t w_register = 0x20, r_rx_payload = 0x61,
                                w_tx_payload = 0xA0, flush_tx = 0xE1,
                                flush_rx = 0xE2, nop = 0xFF;
  static constexpr std::uint8_t config = 0x00, en_aa = 0x01, en_rxaddr = 0x02,
                                setup_aw = 0x03, setup_retr = 0x04,
                                rf_ch = 0x05, rf_setup = 0x06, status = 0x07,
                                rpd = 0x09, rx_pw_p0 = 0x11;
  /// CONFIG: EN_CRC, CRCO (2 bytes); PWR_UP; PRIM_RX.
  static constexpr std::uint8_t crc = 0x0C, pwr_up = 0x02, prim_rx = 0x01;
  /// STATUS: RX_DR, TX_DS.
  static constexpr std::uint8_t rx_dr = 0x40, tx_ds = 0x20;
  static constexpr std::size_t  payload = 32, max_packet = payload - 1;

  /// RF_SETUP for a rate (250k, 1M, 2M) and power (-18, -12, -6, 0 dBm);
  /// 0xFF for neither.
  static constexpr auto rf_setup_of(radio_config const &c) -> std::uint8_t {
    auto const         rate = c.bitrate.numerical_value_in(mp_units::si::hertz);
    std::uint8_t const dr   = rate == 250'000     ? 0x20
                              : rate == 1'000'000 ? 0x00
                              : rate == 2'000'000 ? 0x08
                                                  : 0xFF;
    std::uint8_t const pw   = c.power_dbm == 0     ? 6
                              : c.power_dbm == -6  ? 4
                              : c.power_dbm == -12 ? 2
                              : c.power_dbm == -18 ? 0
                                                   : 0xFF;
    return dr == 0xFF or pw == 0xFF ? 0xFF : static_cast<std::uint8_t>(dr | pw);
  }

  /// Channel, rate and power, the payload format, then powered up (1.5 ms).
  /// @return a sender; fails with Error::denied for a frequency off 2400-2525
  /// MHz in whole MHz, or a rate or power the chip lacks, and with
  /// Error::absent when the chip does not keep a register (not there).
  static auto init(radio_config const &c) -> async::sender auto {
    using namespace units;
    auto const f  = c.frequency.numerical_value_in(mp_units::si::hertz);
    auto const rf = rf_setup_of(c);
    bool const ok = f >= 2'400'000'000U and f <= 2'525'000'000U and
                    f % 1'000'000U == 0 and rf != 0xFF;
    std::array<std::array<std::uint8_t, 2>, 8> const settings{
      {{config, crc},
       {en_aa, 0},
       {en_rxaddr, 1},
       {setup_aw, 3},
       {setup_retr, 0},
       {rf_ch, static_cast<std::uint8_t>((f - 2'400'000'000U) / 1'000'000U)},
       {rf_setup, rf},
       {rx_pw_p0, payload}}
    };
    return check(ok, Error::denied) |
           async::seq(detail::set_pin<Ce>(Level::low)) |
           async::seq(detail::for_each(settings,
                                       [](auto const &s) {
                                         return write_reg(s[0], s[1]);
                                       })) |
           async::seq(read_reg(setup_aw)) |
           async::let_value([](std::uint8_t back) {
             return check(back == 3, Error::absent);
           }) |
           async::seq(command(flush_tx)) | async::seq(command(flush_rx)) |
           async::seq(write_reg(status, rx_dr | tx_ds | 0x10)) |
           async::seq(write_reg(config, crc | pwr_up)) |
           async::seq(delay(2 * ms));
  }

  /// Sends one packet (up to 31 bytes).
  /// @return a sender; fails with Error::denied when too long. tx must live
  /// until it completes.
  static auto send(std::span<std::byte const> tx) -> async::sender auto {
    return check(tx.size() <= max_packet, Error::denied) |
           async::let_value([tx] {
             auto b = std::array<std::byte, payload + 1>{
               std::byte{w_tx_payload}, static_cast<std::byte>(tx.size())};
             std::ranges::copy(tx, b.begin() + 2);
             return detail::set_pin<Ce>(Level::low) |
                    async::seq(write_reg(config, crc | pwr_up)) |
                    async::seq(command(flush_tx)) |
                    async::seq(detail::spi_frame<Spi, Cs>(b)) |
                    async::seq(enabled(
                      wait_status(tx_ds))); // one packet goes, then standby II
           });
  }

  /// Listens until a packet arrives; up to rx.size() bytes of it are kept.
  /// @return a sender that completes with its length, or fails with Error::bus
  /// for a length byte over 31 (a foreign packet).
  static auto receive(std::span<std::byte> rx) -> async::sender auto {
    std::array<std::byte, payload + 1> read_payload{std::byte{r_rx_payload}};
    return write_reg(config, crc | pwr_up | prim_rx) |
           async::seq(enabled(wait_status(rx_dr))) | async::seq(read_reg(rpd)) |
           async::then([](std::uint8_t p) {
             last_rssi = (p & 1U) != 0 ? -64 : -82; // RPD: over -64 dBm or not
           }) |
           async::seq(detail::spi_exchange<Spi, Cs>(read_payload)) |
           async::let_value([rx](auto const &b) {
             std::size_t const n = detail::u8(b[1]);
             if (n <= max_packet) {
               std::ranges::copy(
                 std::span{b}.subspan(2, std::min(n, rx.size())), rx.begin());
             }
             return check(n <= max_packet, Error::bus) | async::then([n] {
                      return n;
                    });
           });
  }

  /// The last packet's strength, coarse: the chip only says over -64 dBm or
  /// not.
  static auto rssi() -> std::int16_t {
    return last_rssi;
  }

private:
  static inline std::int16_t last_rssi = 0;

  static auto command(std::uint8_t c) -> async::sender auto {
    return detail::spi_frame<Spi, Cs>(detail::to_bytes(c));
  }

  static auto write_reg(std::uint8_t r, std::uint8_t v) -> async::sender auto {
    return detail::spi_frame<Spi, Cs>(detail::to_bytes(w_register | r, v));
  }

  static auto read_reg(std::uint8_t r) -> async::sender auto {
    return detail::spi_exchange<Spi, Cs>(detail::to_bytes(r, nop)) |
           async::then([](auto const &rx) {
             return detail::u8(rx[1]);
           });
  }

  /// s with CE high, and low after it however it ends.
  static auto enabled(async::sender auto s) -> async::sender auto {
    return detail::set_pin<Ce>(Level::high) | async::seq(std::move(s)) |
           async::observe([] {
             Ce.write(Level::low);
           });
  }

  /// Polls STATUS (a NOP returns it) for a flag, then clears it.
  static auto wait_status(std::uint8_t flag) -> async::sender auto {
    return poll_until(detail::spi_exchange<Spi, Cs>(detail::to_bytes(nop)),
                      [flag](auto const &s) {
                        return (detail::u8(s[0]) & flag) != 0;
                      }) |
           async::seq(write_reg(status, flag));
  }
};

/// @}
} // namespace erworks::hal::device
