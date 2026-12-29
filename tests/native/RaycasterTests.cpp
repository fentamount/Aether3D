#include <gtest/gtest.h>
#include "aether/geometry/Raycaster.hpp"
#include "aether/ui/ThumbZone.hpp"
TEST(Raycaster, HitsFrontFaceOfAabb) {
    using namespace aether::geometry;
    const auto hit=intersectAabb({{0,0,3},{0,0,-1}},{{-1,-1,-1},{1,1,1}});
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->distance,2.0f,1e-5f);
    EXPECT_NEAR(hit->position.z,1.0f,1e-5f);
}
TEST(Raycaster, RejectsParallelRayOutsideSlab) {
    using namespace aether::geometry;
    EXPECT_FALSE(intersectAabb({{2,0,3},{0,0,-1}},{{-1,-1,-1},{1,1,1}}).has_value());
}
TEST(UI, PlacesRightHandedMenuInsideSafeArea) {
    const auto p=aether::ui::thumbFriendlyPlacement({1080,2400},true,32,120);
    EXPECT_GE(p.center.x,152.0f);
    EXPECT_LE(p.center.x,928.0f);
    EXPECT_GE(p.center.y,152.0f);
    EXPECT_LE(p.center.y,2248.0f);
}
