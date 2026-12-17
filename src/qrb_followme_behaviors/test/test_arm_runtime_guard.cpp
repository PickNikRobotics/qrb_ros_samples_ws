#include <gtest/gtest.h>

#include "arm_runtime_guard.hpp"

TEST(ArmRuntimeGuard, AcceptsArmMachineNames) {
  EXPECT_TRUE(qrb_followme_behaviors::detail::isArmMachine("aarch64"));
  EXPECT_TRUE(qrb_followme_behaviors::detail::isArmMachine("arm64"));
  EXPECT_TRUE(qrb_followme_behaviors::detail::isArmMachine("armv7l"));
}

TEST(ArmRuntimeGuard, RejectsNonArmAndUnknownMachineNames) {
  EXPECT_FALSE(qrb_followme_behaviors::detail::isArmMachine("x86_64"));
  EXPECT_FALSE(qrb_followme_behaviors::detail::isArmMachine("unknown"));
  EXPECT_FALSE(qrb_followme_behaviors::detail::isArmMachine(nullptr));
}
