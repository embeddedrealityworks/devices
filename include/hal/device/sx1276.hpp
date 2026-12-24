#pragma once

/// @defgroup sx1276 SX1276 LoRa radio
/// Semtech SX1276/77/78/79 (RFM95W...) LoRa radio on SPI (mode 0, up to
/// 10 MHz): a hal::packet_radio on the PA_BOOST pin. Explicit header, coding
/// rate 4/5, payload CRC on, the public sync word; spreading factor and
/// bandwidth are template parameters (radio_config.bitrate is not used:
/// LoRa's rate follows from them).
///
/// @code
/// using radio = hal::device::sx1276<hal::spi<mcu::spi1>, cs, hal::clock>;  // SF7, 125 kHz
/// radio{}.init({.frequency = 868'100'000 * Hz, .power_dbm = 14}, 10 * ms);
/// radio{}.send(packet, 1000 * ms);
/// auto n = radio{}.receive(buf, 5000 * ms);
/// @endcode
///
/// shortcut: polled IRQ flags (no DIO0 interrupt), no FSK modem; wire DIO0
/// to a pin_irq when the CPU should sleep while it listens.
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
/// @addtogroup sx1276
/// @{

/// An SX1276 in LoRa mode: a hal::packet_radio.
/// @tparam Spi the bus.
/// @tparam Cs its chip select pin.
/// @tparam Clock times the waits.
/// @tparam Sf spreading factor, 6 to 12.
/// @tparam BwKhz bandwidth: 125, 250 or 500 kHz.
template <spi_bus Spi, auto Cs, monotonic_clock Clock, unsigned Sf = 7, unsigned BwKhz = 125>
struct sx1276 {
  static_assert(Sf >= 7 and Sf <= 12, "sx1276: spreading factor 7 to 12 (SF6 needs implicit headers)");
  static_assert(BwKhz == 125 or BwKhz == 250 or BwKhz == 500, "sx1276: bandwidth 125, 250 or 500 kHz");
  static constexpr std::uint8_t fifo = 0x00, op_mode = 0x01, frf_msb = 0x06, pa_config = 0x09, fifo_addr_ptr = 0x0D,
                                fifo_tx_base = 0x0E, fifo_rx_base = 0x0F, fifo_rx_current = 0x10, irq_flags = 0x12,
                                rx_nb_bytes = 0x13, pkt_rssi = 0x1A, modem_config1 = 0x1D, modem_config2 = 0x1E,
                                payload_length = 0x22, modem_config3 = 0x26, version = 0x42;
  /// RegOpMode: LoRa with sleep, standby, TX, RX continuous.
  static constexpr std::uint8_t sleep = 0x80, standby = 0x81, transmit = 0x83, receive_cont = 0x85;
  /// RegIrqFlags: RxDone, PayloadCrcError, TxDone.
  static constexpr std::uint8_t rx_done = 0x40, crc_error = 0x20, tx_done = 0x08;
  /// ModemConfig1: bandwidth, CR 4/5, explicit header.
  static constexpr std::uint8_t mc1 = static_cast<std::uint8_t>((BwKhz == 125 ? 7 : BwKhz == 250 ? 8 : 9) << 4 | 1 << 1);
  /// ModemConfig2: SF, payload CRC on.
  static constexpr std::uint8_t mc2 = static_cast<std::uint8_t>(Sf << 4 | 0x04);
  /// ModemConfig3: AGC on; LowDataRateOptimize when a symbol lasts over 16 ms.
  static constexpr std::uint8_t mc3 = static_cast<std::uint8_t>(0x04 | ((1U << Sf) / BwKhz > 16 ? 0x08 : 0));

  /// FRF for a carrier: f x 2^19 / 32 MHz.
  static constexpr auto frf(std::uint64_t f) -> std::uint32_t {
    return static_cast<std::uint32_t>((f << 19U) / 32'000'000U);
  }

  /// Checks the chip, then LoRa, frequency, power and modem settings,
  /// standby.
  /// @return nothing; Error::absent when RegVersion is not 0x12; Error::denied
  /// for a frequency off 137-1020 MHz or a power off 2-17 dBm.
  static auto init(radio_config const &c, milliseconds) -> result<> {
    auto const v = read_reg(version);
    if (not v) {
      return std::unexpected(v.error());
    }
    if (*v != 0x12) {
      return std::unexpected(Error::absent);
    }
    auto const f = std::uint64_t{c.frequency.numerical_value_in(mp_units::si::hertz)};
    if (f < 137'000'000U or f > 1'020'000'000U or c.power_dbm < 2 or c.power_dbm > 17) {
      return std::unexpected(Error::denied);
    }
    auto const r = frf(f);
    // LongRangeMode only changes in sleep.
    for (auto [a, b] : {std::array<std::uint8_t, 2>{op_mode, sleep}, {frf_msb, static_cast<std::uint8_t>(r >> 16)},
                        {frf_msb + 1, static_cast<std::uint8_t>(r >> 8)}, {frf_msb + 2, static_cast<std::uint8_t>(r)},
                        {pa_config, static_cast<std::uint8_t>(0x80 | 0x70 | (c.power_dbm - 2))},
                        {modem_config1, mc1}, {modem_config2, mc2}, {modem_config3, mc3},
                        {fifo_tx_base, 0}, {fifo_rx_base, 0}, {op_mode, standby}}) {
      if (auto e = write_reg(a, b); not e) {
        return e;
      }
    }
    return {};
  }

  /// Sends one packet (1 to 255 bytes) and waits for TxDone.
  /// @return nothing; Error::denied for an empty or too long packet; Error::timeout.
  static auto send(std::span<std::byte const> tx, milliseconds t) -> result<> {
    if (tx.empty() or tx.size() > 255) {
      return std::unexpected(Error::denied);
    }
    std::array<std::uint8_t, 256> b{fifo | 0x80};
    std::transform(tx.begin(), tx.end(), b.begin() + 1, [](std::byte x) { return static_cast<std::uint8_t>(x); });
    for (auto [a, v] : {std::array<std::uint8_t, 2>{op_mode, standby}, {fifo_addr_ptr, 0},
                        {payload_length, static_cast<std::uint8_t>(tx.size())}}) {
      if (auto e = write_reg(a, v); not e) {
        return e;
      }
    }
    if (auto e = frame(std::span{b}.first(tx.size() + 1), {}); not e) {
      return e;
    }
    if (auto e = write_reg(op_mode, transmit); not e) {
      return e;
    }
    auto r = wait_flag(tx_done, t);
    static_cast<void>(write_reg(op_mode, standby)); // also after a timeout
    return r.transform([](std::uint8_t) {});
  }

  /// Listens until a packet arrives; up to rx.size() bytes of it are kept.
  /// @return its length; Error::crc for a corrupt one; Error::timeout.
  static auto receive(std::span<std::byte> rx, milliseconds t) -> result<std::size_t> {
    if (auto e = write_reg(op_mode, receive_cont); not e) {
      return std::unexpected(e.error());
    }
    auto const flags = wait_flag(rx_done, t);
    static_cast<void>(write_reg(op_mode, standby));
    if (not flags) {
      return std::unexpected(flags.error());
    }
    if ((*flags & crc_error) != 0) {
      return std::unexpected(Error::crc);
    }
    auto const n   = read_reg(rx_nb_bytes);
    auto const at  = read_reg(fifo_rx_current);
    auto const raw = read_reg(pkt_rssi);
    if (not n or not at or not raw) {
      return std::unexpected(Error::bus);
    }
    last_rssi = static_cast<std::int16_t>(-157 + *raw); // the high-frequency port (over 862 MHz: 779 too)
    if (auto e = write_reg(fifo_addr_ptr, *at); not e) {
      return std::unexpected(e.error());
    }
    std::array<std::uint8_t, 256> b{fifo};
    auto const keep = std::min<std::size_t>(*n, rx.size());
    if (auto e = frame(std::span{b}.first(keep + 1), std::span{b}.first(keep + 1)); not e) {
      return std::unexpected(e.error());
    }
    std::transform(b.begin() + 1, b.begin() + 1 + static_cast<std::ptrdiff_t>(keep), rx.begin(),
                   [](std::uint8_t x) { return std::byte{x}; });
    return std::size_t{*n};
  }

  /// The last packet's RSSI in dBm.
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
  static auto write_reg(std::uint8_t a, std::uint8_t v) -> result<> {
    return frame(std::array<std::uint8_t, 2>{static_cast<std::uint8_t>(a | 0x80), v}, {});
  }
  static auto read_reg(std::uint8_t a) -> result<std::uint8_t> {
    std::array<std::uint8_t, 2> b{a, 0};
    if (auto e = frame(b, b); not e) {
      return std::unexpected(e.error());
    }
    return b[1];
  }
  /// Polls RegIrqFlags for a flag; clears them all and returns them.
  static auto wait_flag(std::uint8_t flag, milliseconds t) -> result<std::uint8_t> {
    auto const expired = Clock{}.deadline(t);
    while (true) {
      auto const f = read_reg(irq_flags);
      if (not f) {
        return std::unexpected(f.error());
      }
      if ((*f & flag) != 0) {
        static_cast<void>(write_reg(irq_flags, 0xFF));
        return *f;
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::device
