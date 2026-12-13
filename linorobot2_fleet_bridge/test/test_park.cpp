#include <gtest/gtest.h>
#include <cmath>
#include "linorobot2_fleet_bridge/park.hpp"
using namespace fleet;
namespace {
// 4 m x 4 m room, 2.5 cm cells, walls on all four sides (x,y in [0,4]).
Grid room() {
  Grid g; g.res=0.025; g.width=g.height=160; g.ox=g.oy=0;
  g.data.assign(160*160,0);
  for(int i=0;i<160;++i) for(int t=0;t<2;++t) {
    g.data[t*160+i]=100; g.data[(159-t)*160+i]=100;      // y walls
    g.data[i*160+t]=100; g.data[i*160+159-t]=100;        // x walls
  }
  return g;  // inner wall faces at 0.05 and 3.95
}
const double PI=std::acos(-1.0);
}
TEST(Park, OpenSpotIsNotParking) {
  auto p=plan_park(room(),{2,2,0});
  EXPECT_EQ(p.mode,ParkMode::None);
}
TEST(Park, NoseToTheWallCreepsForwardFromAStagingPose) {
  // Facing +x toward the wall at x=3.95; front edge at 3.95-0.05 -> centre 3.625
  auto p=plan_park(room(),{3.625,2,0});
  ASSERT_EQ(p.mode,ParkMode::Nose);ASSERT_TRUE(p.ok)<<p.reason;
  EXPECT_NEAR(p.clearance[0],0.05,0.02);
  EXPECT_EQ(p.direction,1);
  EXPECT_LT(p.staging.x,p.final_pose.x);                 // staging behind the spot
  EXPECT_NEAR(p.final_pose.x-p.staging.x,p.creep,1e-9);
  EXPECT_GE(3.95-p.staging.x,0.40+0.0);                  // room to turn
}
TEST(Park, SideToTheWallDrivesAlongIt) {
  // Heading +x, wall on the LEFT (+y) at y=3.95: left edge 5 cm away -> centre y 3.625
  auto p=plan_park(room(),{2,3.625,0});
  ASSERT_EQ(p.mode,ParkMode::Side);ASSERT_TRUE(p.ok)<<p.reason;
  EXPECT_EQ(p.direction,1);
  EXPECT_LT(p.staging.x,2.0);                            // behind the spot along the wall
  EXPECT_LT(p.staging.y,3.625);                          // shifted AWAY from the wall...
  EXPECT_GE(3.95-p.staging.y,0.40);                      // ...far enough to turn there
  EXPECT_NEAR(p.lateral,p.staging.y-3.625,1e-9);
  auto right=plan_park(room(),{2,0.375,0});              // wall on the RIGHT: staging shifts to +y
  ASSERT_EQ(right.mode,ParkMode::Side);ASSERT_TRUE(right.ok)<<right.reason;
  EXPECT_GT(right.staging.y,0.375);
}
TEST(Park, BackToTheWallReversesAndKeepsTheBiggerGap) {
  // Heading +x, wall BEHIND at x=0.05: placed 5 cm off -> pushed out to 10 cm
  auto p=plan_park(room(),{0.375,2,0});
  ASSERT_EQ(p.mode,ParkMode::Back);ASSERT_TRUE(p.ok)<<p.reason;
  EXPECT_EQ(p.direction,-1);
  EXPECT_NEAR(p.final_pose.x-0.275-0.05,0.10,0.02);     // rear gap now ~10 cm
  EXPECT_GT(p.staging.x,p.final_pose.x);                 // staging in front; creep reverses
}
TEST(Park, NoseSpotTooCloseIsPulledBackToTheMinimumGap) {
  auto p=plan_park(room(),{3.66,2,0});                   // front edge 1.5 cm from the wall
  ASSERT_EQ(p.mode,ParkMode::Nose);ASSERT_TRUE(p.ok)<<p.reason;
  EXPECT_NEAR(3.95-(p.final_pose.x+0.275),0.05,0.02);
}
TEST(Park, SideSpotTooCloseIsRefusedWithAReason) {
  auto p=plan_park(room(),{2,3.66,0});
  EXPECT_EQ(p.mode,ParkMode::Side);EXPECT_FALSE(p.ok);
  EXPECT_NE(p.reason.find("minimum gap"),std::string::npos)<<p.reason;
}
TEST(Park, NoStagingRoomIsRefused) {
  // Narrow dead-end: walls 0.35 m either side of the lane -> nowhere to turn
  Grid g=room();
  for(int i=0;i<160;++i) for(int r:{int(1.60/0.025),int(2.40/0.025)}) g.data[r*160+i]=100;
  auto p=plan_park(g,{3.625,2,0});
  EXPECT_EQ(p.mode,ParkMode::Nose);EXPECT_FALSE(p.ok);
  EXPECT_NE(p.reason.find("staging"),std::string::npos)<<p.reason;
}
TEST(Park, HeadingIsRespected) {
  // Facing -y toward the wall at y=0.05 -> nose; staging is at larger y
  auto p=plan_park(room(),{2,0.375,-PI/2});
  ASSERT_EQ(p.mode,ParkMode::Nose);ASSERT_TRUE(p.ok)<<p.reason;
  EXPECT_GT(p.staging.y,p.final_pose.y);EXPECT_NEAR(p.staging.x,2,1e-9);
}

TEST(Park, LeavingASpotReversesTheWayIn) {
  // The bridge's unpark creeps to plan_park(here).staging in -direction.
  auto nose=plan_park(room(),{3.625,2,0});
  ASSERT_TRUE(nose.ok);EXPECT_EQ(-nose.direction,-1);          // nose-parked: reverse out
  EXPECT_LT(nose.staging.x,3.625);                              // ...to a pose behind it
  auto back=plan_park(room(),{0.425,2,0});                      // back-parked (10 cm gap)
  ASSERT_TRUE(back.ok);EXPECT_EQ(-back.direction,1);            // back-parked: drive forward out
  EXPECT_GT(back.staging.x,0.425);
  auto side=plan_park(room(),{2,3.625,0});
  ASSERT_TRUE(side.ok);EXPECT_EQ(-side.direction,-1);           // side-parked: reverse out...
  EXPECT_LT(side.staging.y,3.625);                              // ...merging away from the wall
  auto open_floor=plan_park(room(),{2,2,1.0});
  EXPECT_EQ(open_floor.mode,ParkMode::None);                    // not parked: no unpark
}

TEST(Unpark, ExitsTheWayAwayFromTheWallEvenIfTheMapOverlapsTheRobot) {
  // Nose-parked: reverse out to turning room.
  auto nose=plan_unpark(room(),{3.625,2,0});
  ASSERT_TRUE(nose.ok)<<nose.reason;EXPECT_EQ(nose.direction,-1);EXPECT_LT(nose.staging.x,3.625);
  // Back-parked: forward out.
  auto back=plan_unpark(room(),{0.425,2,0});
  ASSERT_TRUE(back.ok)<<back.reason;EXPECT_EQ(back.direction,1);
  // Side-parked (wall left): moves AND shifts away from the wall (-y).
  auto side=plan_unpark(room(),{2,3.625,0});
  ASSERT_TRUE(side.ok)<<side.reason;EXPECT_LT(side.staging.y,3.625);EXPECT_GE(3.95-side.staging.y,0.40);
  // Map overlaps the robot by 4 cm in front and on the left (the S4 case):
  // parking would refuse, leaving still finds a way out (reverse, away from both).
  auto here=Pose{3.665,3.665,0};
  EXPECT_FALSE(plan_park(room(),here).ok);
  auto out=plan_unpark(room(),here);
  ASSERT_TRUE(out.ok)<<out.reason;EXPECT_EQ(out.direction,-1);EXPECT_LT(out.staging.y,3.665);
  // Open floor: not parked.
  EXPECT_EQ(plan_unpark(room(),{2,2,0}).mode,ParkMode::None);
}
