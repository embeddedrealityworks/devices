#pragma once

/// @defgroup i3g4250d I3G4250D gyroscope
/// I3G4250D three-axis gyroscope on 4-wire SPI (mode 3, up to 10 MHz;
/// STM32F3-Discovery MB1035E: SPI1, CS on PE3). Its control register is a
/// groov group; the samples are one six-byte burst.
///
/// @code
/// constexpr hal::pin<mcu::gpioe, 3> gyro_cs{};
/// // bus: a hal::spi in mode 3
/// using gyro = hal::device::i3g4250d<bus, gyro_cs>;
/// gyro::init(); // checks WHO_AM_I, 100 Hz, +-245 dps
/// gyro::rate(); // completes with counts of 8.75 mdps
/// @endcode
#include <hal/device/detail/bus.hpp>
#include <hal/device/detail/groov_bus.hpp>
#include <hal/error.hpp>
#include <hal/gpio.hpp>
#include <hal/sender.hpp>
#include <hal/sensor.hpp>
#include <hal/spi.hpp>

#include <async/concepts.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>
#include <groov/groov.hpp>

#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup i3g4250d
/// @{

namespace i3g4250d_detail {
  using u8 = std::uint8_t;

  template <typename Bus>
  using group =
    groov::group<"i3g4250d",
                 Bus,
                 // Data rate 100 Hz (DR 0, BW 0), powered, the three axes on.
                 groov::reg<"ctrl1",
                            u8,
                            0x20,
                            groov::w::replace,
                            groov::field<"dr", u8, 7, 6>,
                            groov::field<"bw", u8, 5, 4>,
                            groov::field<"pd", bool, 3, 3>,
                            groov::field<"axes", u8, 2, 0>>>;
} // namespace i3g4250d_detail

/// An I3G4250D: a hal::gyroscope.
/// @tparam Spi the bus, mode 3.
/// @tparam Cs the chip select pin.
template <spi_driver Spi, auto Cs>
struct i3g4250d {
  using bus = detail::st_spi_regs<Spi, Cs>;

  static constexpr auto regs = i3g4250d_detail::group<bus>{};

  /// Drives CS high; the pin and the SPI bus are the application's to set up.
  /// WHO_AM_I 0xD3 (else Error::bus: another chip), then powered at 100 Hz.
  static auto init() -> async::sender auto {
    using namespace groov::literals;
    constexpr std::uint8_t who_am_i = 0x0F, expected = 0xD3;
    return async::just_result_of([] {
             Cs.write(Level::high);
           }) |
           async::seq(detail::spi_read<Spi, Cs, 1>(
             detail::to_bytes(who_am_i | bus::read_bit))) |
           async::let_value([](auto const &id) {
             return check(detail::u8(id[0]) == expected, Error::bus);
           }) |
           async::seq(
             groov::write(regs("ctrl1.dr"_f = 0, "ctrl1.bw"_f = 0,
                               "ctrl1.pd"_f = true, "ctrl1.axes"_f = 7)));
  }

  /// Completes with the angular rate in counts of 8.75 mdps (+-245 dps, the
  /// reset range).
  static auto rate() -> async::sender auto {
    constexpr std::uint8_t out_x_l = 0x28;
    return bus::template burst<6>(out_x_l) | async::then([](auto const &b) {
             return detail::to_xyz(b);
           });
  }

  /// The angular rate, 8.75 m°/s a count at +-245 °/s: a hal::gyroscope.
  static auto angular_rate() -> async::sender auto {
    return rate() | async::then([](xyz const &r) {
             auto md = [](std::int32_t c) {
               return c * 875 / 100 *
                      (mp_units::si::milli<mp_units::si::degree> /
                       mp_units::si::second);
             };
             return vec3<mdeg_per_s>{md(r.x), md(r.y), md(r.z)};
           });
  }
};

/// @}
} // namespace erworks::hal::device
