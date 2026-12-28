#pragma once

/// @defgroup stored_font Stored font
/// A font whose bitmap is in a hal::flash_memory (an I2C EEPROM, SPI flash...)
/// and not in the program: the TFTs' text() reads it a character at a time.
///
/// @code
/// using eeprom = hal::device::at24cxx<i2c, 64 * 1024, 128>;
/// // spleen_32x64, stored from address 0: its cell, and that it has Latin-1
/// constexpr hal::device::stored_font<eeprom> big{{32, 64, true}, 0};
/// lcd::text(0, 0, "12:30", lcd::white, lcd::black, 1, big);
/// @endcode
///
/// Nothing tells whether the font is there: text() draws what it reads.
#include <fonts/font.hpp>
#include <hal/flash.hpp>

#include <cstddef>
#include <cstdint>

namespace erworks::hal::device {
/// @addtogroup stored_font
/// @{

/// @tparam Memory where the bitmap is.
/// @tparam GlyphBytes the RAM for a character, taken twice: enough for the
/// largest font used with it (32x64 takes 256, 44x64 384). text() refuses a
/// larger one with Error::denied. Fonts of the same type share the code that
/// draws them.
template <flash_memory Memory, std::size_t GlyphBytes = 256>
struct stored_font {
  fonts::font   shape;       ///< The font without its bitmap.
  std::uint32_t address = 0; ///< The bitmap's first byte.
  /// Reads the next character while one is drawn. Only for a memory on another
  /// bus than the display: on the same one the transfers would mix.
  bool          own_bus = false;
};

/// @}
} // namespace erworks::hal::device
