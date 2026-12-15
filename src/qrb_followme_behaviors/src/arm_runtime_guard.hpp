#pragma once

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/utsname.h>

#include <rclcpp/rclcpp.hpp>

namespace qrb_followme_behaviors {
namespace detail {

inline bool isArmMachine(const char *machine) noexcept {
  return machine != nullptr && (std::strcmp(machine, "aarch64") == 0 ||
                                std::strcmp(machine, "arm64") == 0 ||
                                std::strncmp(machine, "arm", 3) == 0);
}

inline bool isArmRuntime() noexcept {
  struct utsname system_info {};
  return uname(&system_info) == 0 && isArmMachine(system_info.machine);
}

inline void requireArmRuntime(const rclcpp::Logger &logger) {
  if (isArmRuntime()) {
    return;
  }

  RCLCPP_FATAL(logger, "Only Support ARM Arch Now");
  std::fflush(nullptr);
  std::_Exit(EXIT_FAILURE);
}

} // namespace detail
} // namespace qrb_followme_behaviors
