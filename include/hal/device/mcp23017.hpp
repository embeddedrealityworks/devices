/**
 * @file mcp23017.hpp
 * @brief Header file for MCP23017 I/O expander driver.
 *
 * This file contains the declarations and definitions for the MCP23017 I/O
 * expander driver. It provides an interface to interact with the MCP23017 chip,
 * allowing for GPIO expansion in embedded systems.
 *
 * @author Arto Kitula
 * @date 2024-06-15
 */

#pragma once

#include <groov/groov.hpp>

namespace erworks::hal::drivers {

namespace mcp23017_detail {

  template <auto Addr>
  using iocon = groov::reg<"iocon",
                           std::uint8_t,
                           Addr,
                           groov::w::replace,
                           groov::field<"bank", bool, 7, 7, read_only>,
                           groov::field<"mirror", bool, 6, 6>,
                           groov::field<"seqop", bool, 5, 5>,
                           groov::field<"disslw", bool, 4, 4>,
                           groov::field<"odr", bool, 3, 3>,
                           groov::field<"intpol", bool, 1, 1>>;

}
} // namespace erworks::hal::drivers
