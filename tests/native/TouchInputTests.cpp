#include <gtest/gtest.h>
#include "aether/core/TouchInput.hpp"
TEST(TouchInput, FirstSinglePointerIsSelect) {
    aether::core::TouchInput input;
    const aether::core::Pointer p{0,20,30,1,0,0,false};
    EXPECT_EQ(input.update(&p,1,false).gesture,aether::core::Gesture::Select);
}
TEST(TouchInput, TwoPointersProducePinchScale) {
    aether::core::TouchInput input;
    const aether::core::Pointer a[2]={{0,0,0,1,0,0,false},{1,100,0,1,0,0,false}};
    input.update(a,2,false);
    const aether::core::Pointer b[2]={{0,0,0,1,0,0,false},{1,120,0,1,0,0,false}};
    const auto frame=input.update(b,2,false);
    EXPECT_EQ(frame.gesture,aether::core::Gesture::PinchZoom);
    EXPECT_NEAR(frame.scaleDelta,1.2f,1e-5f);
}
