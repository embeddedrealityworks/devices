#pragma once

/// @defgroup sd_spi SD card
/// SD card in SPI mode (SDSC v1/v2, SDHC, SDXC), SPI mode 0: a
/// hal::block_device, so fatfs runs on it.
///
/// @code
/// using sd = hal::device::sd_spi<bus, cs>; // bus: a hal::spi
/// // the bus at 100-400 kHz until this completes
/// sd::init() | hal::timeout_after(1000 * ms);
/// // then the SPI may be set up again at up to 25 MHz
/// fatfs::volume vol{sd{}};
/// @endcode
///
/// A card that is stuck or pulled out may never answer, so give every operation
/// a timeout, and call init() again after one.
///
/// shortcut: the driver doesn't change the bus speed; the app inits the SPI
/// slow for init() and fast after. One block per command (CMD17/CMD24): fine
/// for files, slow for big transfers; CMD18/CMD25 when that matters. No CRC
/// (SPI mode has it off by default).
#include <hal/block.hpp>
#include <hal/device/detail/bus.hpp>
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_error.hpp>
#include <async/let_value.hpp>
#include <async/repeat.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>
#include <async/variant_sender.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <utility>

namespace erworks::hal::device {
/// @addtogroup sd_spi
/// @{

/// An SD card: a hal::block_device.
/// @tparam Spi the bus.
/// @tparam Cs the chip select pin.
template <spi_driver Spi, auto Cs>
struct sd_spi {
  static inline bool block_addressed = false; ///< SDHC/SDXC: LBA, not bytes
  static inline std::uint32_t blocks = 0;

  /// Identifies the card: CMD0, CMD8, ACMD41 until ready, CMD58, CSD.
  /// Error::absent for no card.
  static auto init() -> async::sender auto {
    return async::just_result_of([] {
             blocks          = 0;
             block_addressed = false;
             v2              = false;
             Cs.write(Level::high);
           }) |
           async::seq(send(wake_clocks())) | async::seq(go_idle()) |
           async::seq(check_voltage()) |
           async::seq(poll_until(is_ready(), std::identity{})) |
           async::let_value([] {
             return async::make_optional_sender(v2, [] {
               return read_addressing();
             });
           }) |
           async::let_value([] {
             return async::make_optional_sender(not block_addressed, [] {
               return selected(expect_ok(set_blocklen, block_size));
             });
           }) |
           async::seq(read_capacity());
  }

  /// The card's 512-byte blocks, known after init().
  static auto block_count() -> std::uint32_t {
    return blocks;
  }

  /// Whole blocks from lba on.
  static auto read(std::uint32_t lba, std::span<std::byte> out) -> async::sender
    auto {
    return for_each_block(
      lba, out, [](std::uint32_t at, std::span<std::byte> block) {
        return selected(wait_ready() | async::seq(expect_ok(read_block, at)) |
                        async::seq(data_in(block)));
      });
  }

  /// Whole blocks from lba on.
  static auto write(std::uint32_t lba, std::span<std::byte const> in)
    -> async::sender auto {
    return for_each_block(
      lba, in, [](std::uint32_t at, std::span<std::byte const> block) {
        return selected(
          wait_ready() | async::seq(expect_ok(write_block, at)) |
          async::seq(send(detail::to_bytes(filler, data_token))) |
          async::seq(detail::bus<Spi>.write(block)) |
          async::seq(
            send(detail::to_bytes(filler, filler))) | // CRC, not checked
          async::seq(receive<1>()) |
          async::let_value([](auto const &r) {
            auto const response = detail::u8(r[0]) & 0x1FU;
            return check(response == 0x05,
                         response == 0x0B ? Error::crc : Error::bus);
          }) |
          async::seq(wait_ready())); // programming: MISO low until done
      });
  }

  /// Blocks from a CSD: v2 C_SIZE (bits 69:48), v1 C_SIZE, C_SIZE_MULT and
  /// READ_BL_LEN.
  static constexpr auto capacity(std::array<std::uint8_t, 16> const &c)
    -> std::uint32_t {
    if ((c[0] >> 6U) == 1U) {
      std::uint32_t const c_size =
        (std::uint32_t{c[7]} & 0x3FU) << 16U | std::uint32_t{c[8]} << 8U | c[9];
      return (c_size + 1U) * 1024U;
    }
    std::uint32_t const read_bl_len = c[5] & 0xFU;
    std::uint32_t const c_size      = (std::uint32_t{c[6]} & 0x3U) << 10U |
                                      std::uint32_t{c[7]} << 2U |
                                      std::uint32_t{c[8]} >> 6U;
    std::uint32_t const mult =
      (std::uint32_t{c[9]} & 0x3U) << 1U | std::uint32_t{c[10]} >> 7U;
    return ((c_size + 1U) << (mult + 2U)) << read_bl_len >> 9U;
  }

private:
  static constexpr std::uint8_t idle = 0x01, illegal = 0x04, filler = 0xFF,
                                data_token    = 0xFE;
  // Commands.
  static constexpr std::uint8_t go_idle_state = 0, send_if_cond = 8,
                                send_csd = 9, set_blocklen = 16,
                                read_block = 17, write_block = 24,
                                send_op_cond = 41, app_cmd = 55, read_ocr = 58;

  static inline bool v2 = false; ///< Answers CMD8.

  static auto wake_clocks() {
    std::array<std::byte, 10> clocks{}; // 80 clocks with CS high
    clocks.fill(std::byte{filler});
    return clocks;
  }

  template <std::size_t N>
  static auto send(std::array<std::byte, N> const &bytes) -> async::sender
    auto {
    return sealed(async::just(bytes) | async::let_value([](auto const &tx) {
                    return detail::bus<Spi>.write(tx);
                  }));
  }

  template <std::size_t N>
  static auto receive() -> async::sender auto {
    return sealed(async::just(std::array<std::byte, N>{}) | async::let_value(
                                                              [](auto &rx) {
                                                                return detail::bus<Spi>.read(rx) | async::then([&rx] { return rx; });
                                                              }));
  }

  /// s with CS low, then CS high and one more byte of clocks, so the card lets
  /// go of MISO.
  static auto selected(async::sender auto s) -> async::sender auto {
    return with_cleanup(with_chip_select(Cs, std::move(s)),
                        send(detail::to_bytes(filler)));
  }

  /// Runs step(address, block) for each block of data.
  template <typename Byte>
  static auto for_each_block(std::uint32_t lba, std::span<Byte> data, auto step)
    -> async::sender auto {
    struct state {
      std::uint32_t   lba;
      std::span<Byte> left;
    };

    return repeat_while(
      state{lba, data},
      [](state const &s) {
        return s.left.size() >= block_size;
      },
      [step](state &s) {
        auto const block = s.left.first(block_size);
        auto const at =
          block_addressed ? s.lba : s.lba * std::uint32_t{block_size};
        ++s.lba;
        s.left = s.left.subspan(block_size);
        return step(at, block);
      });
  }

  /// The command frame, then completes with R1, which comes within 8 bytes.
  static auto command(std::uint8_t cmd, std::uint32_t arg) -> async::sender
    auto {
    // CRC only matters for CMD0 and CMD8 before CRC checking is off.
    std::uint8_t const crc = cmd == go_idle_state  ? 0x95
                             : cmd == send_if_cond ? 0x87
                                                   : 0x01;
    return sealed(send(detail::to_bytes(filler, 0x40U | cmd, arg >> 24U,
                                        arg >> 16U, arg >> 8U, arg, crc)) |
                  async::seq(response()));
  }

  static auto response() -> async::sender auto {
    struct state {
      std::array<std::byte, 1> r1{};
      int                      reads = 0;

      [[nodiscard]] auto valid() const -> bool {
        return (detail::u8(r1[0]) & 0x80U) == 0;
      }
    };

    constexpr int max_reads = 8;
    return sealed(async::just(state{}) | async::let_value([](state &s) {
                    return detail::bus<Spi>.read(s.r1) |
                           async::repeat_until([&s] {
                             return ++s.reads == max_reads or s.valid();
                           }) |
                           async::let_value([&s] {
                             return check(s.valid(), Error::timeout);
                           }) |
                           async::then([&s] {
                             return detail::u8(s.r1[0]);
                           });
                  }));
  }

  /// The command, whose R1 must be 0.
  static auto expect_ok(std::uint8_t cmd, std::uint32_t arg) -> async::sender
    auto {
    return sealed(command(cmd, arg) | async::let_value([](std::uint8_t r1) {
                    return check(r1 == 0, Error::bus);
                  }));
  }

  static auto go_idle() -> async::sender auto {
    return sealed(selected(command(go_idle_state, 0)) |
                  async::let_value([](std::uint8_t r1) {
                    return check(r1 == idle, Error::absent);
                  }) |
                  async::transform_error([](Error) {
                    return Error::absent;
                  }));
  }

  /// CMD8, 2.7-3.6 V: only v2 cards know it, and echo the check pattern.
  static auto check_voltage() -> async::sender auto {
    constexpr std::uint8_t pattern = 0xAA;
    return sealed(
      selected(command(send_if_cond, 0x100U | pattern) |
               async::let_value([](std::uint8_t r1) {
                 v2 = (r1 & illegal) == 0;
                 return async::make_optional_sender(v2, [] {
                   return receive<4>() | async::let_value([](auto const &r7) {
                            return check((detail::u8(r7[2]) & 0xFU) == 1U and
                                           detail::u8(r7[3]) == pattern,
                                         Error::absent);
                          });
                 });
               })));
  }

  /// ACMD41: completes with whether the card has left idle. An error counts as
  /// not yet.
  static auto is_ready() -> async::sender auto {
    return sealed(
      selected(command(app_cmd, 0)) | async::let_value([](std::uint8_t) {
        constexpr std::uint32_t high_capacity = 0x4000'0000U;
        return selected(command(send_op_cond, v2 ? high_capacity : 0U));
      }) |
      async::then([](std::uint8_t r1) {
        return r1 == 0;
      }) |
      async::let_error([](Error) {
        return async::just(false);
      }));
  }

  static auto read_addressing() -> async::sender auto {
    return sealed(selected(expect_ok(read_ocr, 0) | async::seq(receive<4>())) |
                  async::then([](auto const &ocr) {
                    block_addressed = (detail::u8(ocr[0]) & 0x40U) != 0; // CCS
                  }));
  }

  static auto read_capacity() -> async::sender auto {
    return sealed(async::just(std::array<std::byte, 16>{}) |
                  async::let_value([](auto &csd) {
                    return selected(expect_ok(send_csd, 0) |
                                    async::seq(data_in(csd))) |
                           async::then([&csd] {
                             std::array<std::uint8_t, 16> c{};
                             std::ranges::transform(csd, c.begin(), detail::u8);
                             blocks = capacity(c);
                           });
                  }));
  }

  /// A data block: wait for the token, the bytes, then the 2 CRC bytes.
  static auto data_in(std::span<std::byte> out) -> async::sender auto {
    // No pause between the reads: the token comes within a millisecond or so.
    return sealed(receive<1>() | async::repeat_until([](auto const &b) {
                    return b[0] != std::byte{filler};
                  }) |
                  async::let_value([](auto const &b) {
                    return check(b[0] == std::byte{data_token},
                                 Error::bus); // else a data error token
                  }) |
                  async::seq(detail::bus<Spi>.read(out)) |
                  async::seq(receive<2>()) | async::then([](auto const &) {}));
  }

  static auto wait_ready() -> async::sender auto {
    return poll_until(receive<1>(), [](auto const &b) {
      return b[0] == std::byte{filler};
    });
  }
};

/// @}
} // namespace erworks::hal::device
