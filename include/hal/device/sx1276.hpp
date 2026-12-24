#pragma once

/// @defgroup sx1276 SX1276 LoRa radio
/// Semtech SX1276/77/78/79 (RFM95W...) LoRa radio on SPI (mode 0, up to
/// 10 MHz): a hal::packet_radio on the PA_BOOST pin. Explicit header, coding
/// rate 4/5, payload CRC on, the public sync word; spreading factor and
/// bandwidth are template parameters (radio_config.bitrate is not used:
/// LoRa's rate follows from them).
///
/// @code
/// // SF7, 125 kHz, bus: a hal::spi
/// using radio = hal::device::sx1276<bus, cs>;
/// radio{}.init({.frequency = 868'100'000 * Hz, .power_dbm = 14}) |
///   async::seq(radio{}.send(packet));
/// // completes with the length
/// radio{}.receive(buffer) | hal::timeout_after(5000 * ms);
/// @endcode
///
/// shortcut: the IRQ flags are read every millisecond or two (no DIO0
/// interrupt), no FSK modem; wire DIO0 to a pin interrupt when the CPU should
/// sleep while it listens.
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/radio.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::device {
/// @addtogroup sx1276
/// @{

/// An SX1276 in LoRa mode: a hal::packet_radio.
/// @tparam Spi the bus.
/// @tparam Cs its chip select pin.
/// @tparam Sf spreading factor, 6 to 12.
/// @tparam BwKhz bandwidth: 125, 250 or 500 kHz.
template <spi_driver Spi, auto Cs, unsigned Sf = 7, unsigned BwKhz = 125>
struct sx1276 {
  static_assert(
    Sf >= 7 and Sf <= 12,
    "sx1276: spreading factor 7 to 12 (SF6 needs implicit headers)");
  static_assert(BwKhz == 125 or BwKhz == 250 or BwKhz == 500,
                "sx1276: bandwidth 125, 250 or 500 kHz");
  static constexpr std::uint8_t fifo = 0x00, op_mode = 0x01, frf_msb = 0x06,
                                pa_config = 0x09, fifo_addr_ptr = 0x0D,
                                fifo_tx_base = 0x0E, fifo_rx_base = 0x0F,
                                fifo_rx_current = 0x10, irq_flags = 0x12,
                                rx_nb_bytes = 0x13, pkt_rssi = 0x1A,
                                modem_config1 = 0x1D, modem_config2 = 0x1E,
                                payload_length = 0x22, modem_config3 = 0x26,
                                version = 0x42;
  /// RegOpMode: LoRa with sleep, standby, TX, RX continuous.
  static constexpr std::uint8_t sleep = 0x80, standby = 0x81, transmit = 0x83,
                                receive_cont = 0x85;
  /// RegIrqFlags: RxDone, PayloadCrcError, TxDone.
  static constexpr std::uint8_t rx_done = 0x40, crc_error = 0x20,
                                tx_done = 0x08;
  /// ModemConfig1: bandwidth, CR 4/5, explicit header.
  static constexpr std::uint8_t mc1 =
    static_cast<std::uint8_t>((BwKhz == 125   ? 7
                               : BwKhz == 250 ? 8
                                              : 9)
                                << 4 |
                              1 << 1);
  /// ModemConfig2: SF, payload CRC on.
  static constexpr std::uint8_t mc2 = static_cast<std::uint8_t>(Sf << 4 | 0x04);
  /// ModemConfig3: AGC on; LowDataRateOptimize when a symbol lasts over 16 ms.
  static constexpr std::uint8_t mc3 =
    static_cast<std::uint8_t>(0x04 | ((1U << Sf) / BwKhz > 16 ? 0x08 : 0));

  /// FRF for a carrier: f x 2^19 / 32 MHz.
  static constexpr auto frf(std::uint64_t f) -> std::uint32_t {
    return static_cast<std::uint32_t>((f << 19U) / 32'000'000U);
  }

  /// Checks the chip, then LoRa, frequency, power and modem settings,
  /// standby.
  /// @return a sender; fails with Error::absent when RegVersion is not 0x12 and
  /// Error::denied for a frequency off 137-1020 MHz or a power off 2-17 dBm.
  static auto init(radio_config const &c) -> async::sender auto {
    auto const f =
      std::uint64_t{c.frequency.numerical_value_in(mp_units::si::hertz)};
    auto const r  = frf(f);
    bool const ok = f >= 137'000'000U and f <= 1'020'000'000U and
                    c.power_dbm >= 2 and c.power_dbm <= 17;
    // LongRangeMode only changes in sleep.
    std::array<std::array<std::uint8_t, 2>, 11> const settings{
      {{op_mode, sleep},
       {frf_msb, static_cast<std::uint8_t>(r >> 16)},
       {frf_msb + 1, static_cast<std::uint8_t>(r >> 8)},
       {frf_msb + 2, static_cast<std::uint8_t>(r)},
       {pa_config, static_cast<std::uint8_t>(0x80 | 0x70 | (c.power_dbm - 2))},
       {modem_config1, mc1},
       {modem_config2, mc2},
       {modem_config3, mc3},
       {fifo_tx_base, 0},
       {fifo_rx_base, 0},
       {op_mode, standby}}
    };
    return read_reg(version) | async::let_value([](std::uint8_t v) {
             return check(v == 0x12, Error::absent);
           }) |
           async::seq(check(ok, Error::denied)) |
           async::seq(detail::for_each(settings, [](auto const &s) {
             return write_reg(s[0], s[1]);
           }));
  }

  /// Sends one packet (1 to 255 bytes).
  /// @return a sender that completes on TxDone, or fails with Error::denied for
  /// an empty or too long packet. tx must live until then.
  static auto send(std::span<std::byte const> tx) -> async::sender auto {
    return check(not tx.empty() and tx.size() <= 255, Error::denied) |
           async::let_value([tx] {
             return write_reg(op_mode, standby) |
                    async::seq(write_reg(fifo_addr_ptr, 0)) |
                    async::seq(write_reg(
                      payload_length, static_cast<std::uint8_t>(tx.size()))) |
                    async::seq(detail::spi_frame<Spi, Cs>(
                      detail::to_bytes(write_bit | fifo), tx)) |
                    async::seq(in_mode(transmit, tx_done)) |
                    async::then([](std::uint8_t) {});
           });
  }

  /// Listens until a packet arrives; up to rx.size() bytes of it are kept.
  /// @return a sender that completes with its length, or fails with Error::crc
  /// for a corrupt one. rx must live until then.
  static auto receive(std::span<std::byte> rx) -> async::sender auto {
    return in_mode(receive_cont, rx_done) |
           async::let_value([](std::uint8_t flags) {
             return check((flags & crc_error) == 0, Error::crc);
           }) |
           async::seq(read_reg(pkt_rssi)) | async::then([](std::uint8_t raw) {
             last_rssi = static_cast<std::int16_t>(
               -157 + raw); // the high-frequency port (over 862 MHz: 779 too)
           }) |
           async::seq(read_reg(fifo_rx_current)) |
           async::let_value([](std::uint8_t at) {
             return write_reg(fifo_addr_ptr, at);
           }) |
           async::seq(read_reg(rx_nb_bytes)) |
           async::let_value([rx](std::uint8_t n) {
             auto const kept = rx.first(std::min<std::size_t>(n, rx.size()));
             return detail::spi_frame<Spi, Cs>(detail::to_bytes(fifo), {},
                                               kept) |
                    async::then([n] {
                      return std::size_t{n};
                    });
           });
  }

  /// The last packet's RSSI in dBm.
  static auto rssi() -> std::int16_t {
    return last_rssi;
  }

private:
  static inline std::int16_t    last_rssi = 0;
  static constexpr std::uint8_t write_bit = 0x80;

  static auto write_reg(std::uint8_t a, std::uint8_t v) -> async::sender auto {
    return detail::spi_frame<Spi, Cs>(detail::to_bytes(write_bit | a, v));
  }

  static auto read_reg(std::uint8_t a) -> async::sender auto {
    return detail::spi_read<Spi, Cs, 1>(detail::to_bytes(a)) |
           async::then([](auto const &rx) {
             return detail::u8(rx[0]);
           });
  }

  /// In the mode until flag is up, then standby, also after a timeout.
  /// Completes with RegIrqFlags.
  static auto in_mode(std::uint8_t mode, std::uint8_t flag) -> async::sender
    auto {
    return with_cleanup(
      write_reg(irq_flags, 0xFF) | async::seq(write_reg(op_mode, mode)) |
        async::seq(wait_flag(flag)),
      write_reg(op_mode, standby) | async::seq(write_reg(irq_flags, 0xFF)));
  }

  static auto wait_flag(std::uint8_t flag) -> async::sender auto {
    return async::just(std::uint8_t{}) |
           async::let_value([flag](std::uint8_t &flags) {
             return poll_until(read_reg(irq_flags),
                               [flag, &flags](std::uint8_t f) {
                                 flags = f;
                                 return (f & flag) != 0;
                               }) |
                    async::then([&flags] {
                      return flags;
                    });
           });
  }
};

/// @}
} // namespace erworks::hal::device
