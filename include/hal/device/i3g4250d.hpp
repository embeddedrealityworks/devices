#pragma once

/// @defgroup i3g4250d I3G4250D gyroscope
/// I3G4250D three-axis gyroscope on 4-wire SPI (mode 3, up to 10 MHz;
/// STM32F3-Discovery MB1035E: SPI1, CS on PE3). Its control register is a
/// groov group; the samples are one six-byte burst.
///
/// @code
/// constexpr hal::pin<mcu::gpioe, 3> gyro_cs{};
/// using gyro = hal::device::i3g4250d<hal::spi<mcu::spi1, {.max_speed = 10 * MHz,
///                                    .mode = hal::SpiMode::mode3}>, gyro_cs>;
/// gyro::init();                  // checks WHO_AM_I, 100 Hz, +-245 dps
/// auto w = gyro::rate();         // counts of 8.75 mdps
/// @endcode
#include <hal/device/detail/groov_bus.hpp>
#include <hal/error.hpp>
#include <hal/sensor.hpp>
#include <hal/spi.hpp>

#include <groov/groov.hpp>

#include <array>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup i3g4250d
/// @{

namespace i3g4250d_detail {
  using u8 = std::uint8_t;

  template <typename Bus>
  using group = groov::group<
    "i3g4250d", Bus,
    // Data rate 100 Hz (DR 0, BW 0), powered, the three axes on.
    groov::reg<"ctrl1", u8, 0x20, groov::w::replace,
               groov::field<"dr", u8, 7, 6>, groov::field<"bw", u8, 5, 4>,
               groov::field<"pd", bool, 3, 3>, groov::field<"axes", u8, 2, 0>>>;
} // namespace i3g4250d_detail

/// An I3G4250D: a hal::gyroscope.
/// @tparam Spi the bus, mode 3.
/// @tparam Cs the chip select pin.
template <spi_bus Spi, auto Cs>
struct i3g4250d {
  using bus = detail::st_spi_regs<Spi, Cs>;

  static constexpr auto regs = i3g4250d_detail::group<bus>{};

  /// CS idles high; the pin and the SPI bus are the application's to set up.
  /// WHO_AM_I 0xD3 (else Error::bus: another chip), then powered at 100 Hz.
  static auto init() -> result<> {
    using namespace groov::literals;
    Cs.write(true);
    std::array<std::uint8_t, 1> id{};
    if (auto r = bus::transfer(0x0F | bus::read_bit, {}, id); not r) {
      return r;
    }
    if (id[0] != 0xD3) {
      return std::unexpected(Error::bus);
    }
    return detail::sync(groov::write(regs("ctrl1.dr"_f = 0, "ctrl1.bw"_f = 0,
                                          "ctrl1.pd"_f = true,
                                          "ctrl1.axes"_f = 7)));
  }

  /// Angular rate in counts of 8.75 mdps (+-245 dps, the reset range).
  static auto rate() -> result<xyz> {
    std::array<std::uint8_t, 6> rx{};
    // OUT_X_L, read with auto-increment.
    if (auto r = bus::transfer(0x28 | bus::read_bit | bus::increment_bit, {},
                               rx);
        not r) {
      return std::unexpected(r.error());
    }
    return detail::to_xyz(rx);
  }

  /// The angular rate, 8.75 m°/s a count at +-245 °/s: a hal::gyroscope.
  static auto angular_rate(milliseconds) -> result<vec3<mdeg_per_s>> {
    return rate().transform([](xyz const &r) {
      auto md = [](std::int32_t c) {
        return c * 875 / 100 * (mp_units::si::milli<mp_units::si::degree> / mp_units::si::second);
      };
      return vec3<mdeg_per_s>{md(r.x), md(r.y), md(r.z)};
    });
  }
};

/// @}
} // namespace erworks::hal::device
