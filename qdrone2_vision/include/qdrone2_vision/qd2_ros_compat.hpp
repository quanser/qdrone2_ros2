// =============================================================================
// qd2_ros_compat.hpp
//
// Copy of qdrone_2/include/qdrone_2/qd2_ros_compat.hpp so qdrone2_vision builds on its own.
//
// Small shims so the QDrone 2 nodes build on ROS 2 Eloquent as well as Foxy+.
//
// Two differences between distros are hidden here:
//   * registering the "parameters about to be set" callback (the API name and
//     its return type changed between Dashing and Eloquent), and
//   * the RCLCPP_WARN_THROTTLE logging macro, which only exists from Foxy on.
// Header only; everything is resolved at compile time.
// =============================================================================
#pragma once

#include <chrono>
#include <memory>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace qd2 {
namespace compat_detail {
// Overload selection by tag dispatch: the public wrapper passes the literal 0 (an int). The first
// overload takes an int and is an exact match, but SFINAE removes it when N has no
// add_on_set_parameters_callback member. The second overload takes a long (needs a conversion,
// so it ranks lower) and is used only as the fallback on Dashing.
//
// Eloquent and later: add_on_set_parameters_callback returns a handle to keep alive.
// (Detected through the member pointer, not a call, so GCC does not warn about the
// unused [[nodiscard]] result inside decltype.)
// The returned OnSetParametersCallbackHandle::SharedPtr is converted to shared_ptr<void> so callers
// do not depend on the distro-specific handle type; destroying it unregisters the callback.
// How the SFINAE test reads: decltype((void)&N::add_on_set_parameters_callback, std::shared_ptr<void>())
// is a comma expression. If the member exists, the type is shared_ptr<void> and this overload is viable;
// if not, forming &N::add_on_set_parameters_callback fails during template argument substitution, which
// silently drops this overload instead of being a compile error.
template <class N, class F>
auto add_param_cb(N& n, F&& f, int)
    -> decltype((void)&N::add_on_set_parameters_callback, std::shared_ptr<void>()) {
  auto handle = n.add_on_set_parameters_callback(std::forward<F>(f));
  return handle;
}
// Dashing: a single callback set with set_on_parameters_set_callback.
// There is no handle on this distro (the node owns the callback), so nullptr is returned.
template <class N, class F>
std::shared_ptr<void> add_param_cb(N& n, F&& f, long) {
  n.set_on_parameters_set_callback(std::forward<F>(f));
  return nullptr;
}
}  // namespace compat_detail

// Register a "parameters about to be set" callback on any ROS 2 distro.
// Keep the returned pointer alive for as long as the callback should run.
//   n: the rclcpp::Node (or any class with the same parameter-callback API)
//   f: callable taking const std::vector<rclcpp::Parameter>& and returning
//      rcl_interfaces::msg::SetParametersResult. It runs in the executor thread that
//      services the set_parameters request (or in the thread calling set_parameter()).
template <class N, class F>
std::shared_ptr<void> add_parameters_callback(N& n, F&& f) {
  return compat_detail::add_param_cb(n, std::forward<F>(f), 0);
}
}  // namespace qd2

// RCLCPP_*_THROTTLE arrived in Foxy.
// Fallback for older distros: logs at most once every `ms` milliseconds per call site. The clock
// argument is accepted for signature compatibility but ignored; the steady clock is used instead
// (so the throttle also works with use_sim_time). The function-local static keeps the time of the
// last message for that call site. It is not synchronized, which is acceptable for a log throttle.
#ifndef RCLCPP_WARN_THROTTLE
#define RCLCPP_WARN_THROTTLE(logger, clock, ms, ...)                                   \
  do {                                                                                 \
    (void)(clock);                                                                     \
    static std::chrono::steady_clock::time_point qd2_throttle_last_{};                 \
    const auto qd2_throttle_now_ = std::chrono::steady_clock::now();                   \
    if (qd2_throttle_now_ - qd2_throttle_last_ >= std::chrono::milliseconds(ms)) {     \
      qd2_throttle_last_ = qd2_throttle_now_;                                          \
      RCLCPP_WARN(logger, __VA_ARGS__);                                                \
    }                                                                                  \
  } while (0)
#endif
