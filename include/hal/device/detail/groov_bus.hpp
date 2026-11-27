#pragma once

// Glue for device groov buses over a blocking hal bus: a bus result as a
// sender, and a groov write back as a result.
#include <hal/error.hpp>

#include <async/just.hpp>
#include <async/let_error.hpp>
#include <async/sync_wait.hpp>
#include <async/then.hpp>
#include <async/variant_sender.hpp>

namespace erworks::hal::device::detail {

// The value channel on success, the bus error on the error channel.
inline auto from_result(result<> r) {
  return async::make_variant_sender(
    r.has_value(), [] { return async::just(); },
    [e = r.error_or(Error::bus)] { return async::just_error(e); });
}

// A groov write as a result: the bus error, if any.
auto sync(async::sender auto &&s) -> result<> {
  auto r = static_cast<decltype(s) &&>(s) |
           async::then([] { return result<>{}; }) |
           async::let_error([](Error e) {
             return async::just(result<>{std::unexpected(e)});
           }) |
           async::sync_wait();
  return r ? stdx::get<0>(*r) : std::unexpected(Error::bus);
}

} // namespace erworks::hal::device::detail
