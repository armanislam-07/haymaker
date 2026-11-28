#include <array>

#include <gtest/gtest.h>

TEST(BuildSmoke, RunsCpp17CodeThroughGoogleTest)
{
    constexpr std::array point{2, -3, 4};
    const auto [east, north, up] = point;

    EXPECT_EQ(east + north + up, 3);
}
