#include <gtest/gtest.h>
#include <cmath>
#include "linorobot2_fleet_bridge/cart.hpp"
using namespace fleet;
namespace {
const double PI=std::acos(-1.0);
const Pt LIDAR{0.185,0};
// Synthetic 2-D scan from the lidar: round legs of radius r at `legs`, plus
// optional wall segments; returns points in scan order (robot frame).
// Only what the real /scan keeps: the area from 0.10 m behind the centre
// backwards (battery box) is masked.
std::vector<Pt> scan(const std::vector<Pt>& legs, double r=0.02, double wall_x=99) {
  std::vector<Pt> out;
  for(int i=0;i<1600;++i) {
    const double a=-PI+2*PI*i/1600, dx=std::cos(a), dy=std::sin(a);
    double best=8.0;
    for(const auto& l:legs) {   // ray-circle
      const double fx=LIDAR.x-l.x, fy=LIDAR.y-l.y, b=fx*dx+fy*dy, c=fx*fx+fy*fy-r*r, disc=b*b-c;
      if(disc>=0) {const double t=-b-std::sqrt(disc);if(t>0.05) best=std::min(best,t);}
    }
    if(dx>1e-9) {const double t=(wall_x-LIDAR.x)/dx;if(t>0) best=std::min(best,t);}
    if(best>=8.0) continue;
    const Pt p{LIDAR.x+best*dx,LIDAR.y+best*dy};
    if(p.x<=-0.10 && p.x>=-1.0 && std::abs(p.y)<=0.5) continue;   // battery-box mask
    out.push_back(p);
  }
  return out;
}
std::vector<Pt> cart_legs(Pose c, const CartParams& k) {
  std::vector<Pt> v;
  for(double sx:{1.0,-1.0}) for(double sy:{1.0,-1.0}) {
    const double x=sx*k.depth/2, y=sy*k.width/2;
    v.push_back({c.x+x*std::cos(c.yaw)-y*std::sin(c.yaw), c.y+x*std::sin(c.yaw)+y*std::cos(c.yaw)});
  }
  return v;
}
// What the bridge does: candidates, then the fit with the see-through check.
CartFix detect(const std::vector<Pt>& pts, Pose expected, const CartParams& k) {
  return fit_cart(leg_candidates(pts,LIDAR,k),expected,k,&pts,LIDAR);
}
}

TEST(Cart, FindsAllFourLegsFromTheStagingPose) {
  CartParams k;
  const Pose cart{1.0,0.02,0.03};                       // 1 m ahead, slightly off
  const auto legs=leg_candidates(scan(cart_legs(cart,k)),LIDAR,k);
  EXPECT_EQ(legs.size(),4u);
  const auto fix=detect(scan(cart_legs(cart,k)),{1.0,0,0},k);
  ASSERT_TRUE(fix.ok)<<fix.reason;
  EXPECT_EQ(fix.legs,4);
  EXPECT_NEAR(fix.pose.x,1.0,0.01);
  EXPECT_NEAR(fix.pose.y,0.02,0.005);
  EXPECT_NEAR(fix.pose.yaw,0.03,0.02);
}

TEST(Cart, CentredUnderTheCartTheFarLegsAloneGiveTheCentre) {
  CartParams k;
  const Pose cart{0.004,-0.006,0.01};                   // robot almost centred
  const auto pts=scan(cart_legs(cart,k));
  const auto legs=leg_candidates(pts,LIDAR,k);
  // Near legs (x = -0.32) are in the battery-box blind area: only the far pair.
  ASSERT_EQ(legs.size(),2u);
  for(const auto& l:legs) EXPECT_GT(l.x,0.2);
  const auto fix=detect(pts,{0,0,0},k);
  ASSERT_TRUE(fix.ok)<<fix.reason;
  EXPECT_EQ(fix.legs,2);
  EXPECT_NEAR(fix.pose.x,0.004,0.01);
  EXPECT_NEAR(fix.pose.y,-0.006,0.005);
}

// Robot 2.0: two lidars merged into 1440 bearings around base_footprint
// (scan_merger.yaml), body masked. The virtual origin is not a real lidar.
TEST(Cart, MergedScanOfTwoLidarsFitsTheCart) {
  CartParams k;k.depth=k.width=0.635;k.leg=0.035;
  const std::vector<std::vector<Pt>> mounts={{{0.2,0},{-0.2,0}},{{0.22,0.22},{-0.22,-0.22}}};
  for(const auto& lidars:mounts) for(double x:{1.0,0.6,0.3,0.0}) {
    const Pose cart{x,0.01,0.03};
    std::vector<double> bins(1440,INFINITY);
    for(const auto& o:lidars) for(int i=0;i<3200;++i) {
      const double a=-PI+2*PI*i/3200, dx=std::cos(a), dy=std::sin(a);
      double best=INFINITY;
      for(const auto& l:cart_legs(cart,k)) {
        const double fx=o.x-l.x, fy=o.y-l.y, b=fx*dx+fy*dy, disc=b*b-(fx*fx+fy*fy-0.0175*0.0175);
        if(disc>=0 && -b-std::sqrt(disc)>0.05) best=std::min(best,-b-std::sqrt(disc));
      }
      const Pt p{o.x+best*dx,o.y+best*dy};
      if(!std::isfinite(best) || cart_detail::inside_footprint(p,k)) continue;
      auto& bin=bins[std::lround((std::atan2(p.y,p.x)+PI)/(2*PI/1440))%1440];
      bin=std::min(bin,std::hypot(p.x,p.y));
    }
    std::vector<Pt> pts;
    for(int i=0;i<1440;++i) {
      const double a=-PI+i*2*PI/1440, nan=std::nan("");
      pts.push_back(std::isfinite(bins[i])?Pt{bins[i]*std::cos(a),bins[i]*std::sin(a)}:Pt{nan,nan});
    }
    const auto fix=fit_cart(leg_candidates(pts,{0,0},k),{x,0,0},k,&pts,{0,0});
    ASSERT_TRUE(fix.ok)<<fix.reason<<" at "<<x;
    EXPECT_EQ(fix.legs,4);                               // near legs stay visible under the cart
    EXPECT_NEAR(fix.pose.x,x,0.01);EXPECT_NEAR(fix.pose.y,0.01,0.005);EXPECT_NEAR(fix.pose.yaw,0.03,0.02);
  }
}

TEST(Cart, SquareCartHeadingSnapsToTheEntryDirection) {
  CartParams k;                                          // 0.64 x 0.64: 90 deg symmetric
  const Pose cart{1.0,0,PI/2+0.02};                      // same legs as yaw 0.02
  const auto fix=detect(scan(cart_legs(cart,k)),{1.0,0,0},k);
  ASSERT_TRUE(fix.ok)<<fix.reason;
  EXPECT_NEAR(fix.pose.yaw,0.02,0.02);
}

TEST(Cart, RectangularCartKeepsItsAxes) {
  CartParams k;k.depth=0.90;k.width=0.64;                // enter across the long side
  const Pose cart{1.2,0,0};
  const auto fix=detect(scan(cart_legs(cart,k)),{1.2,0,0},k);
  ASSERT_TRUE(fix.ok)<<fix.reason;
  EXPECT_NEAR(fix.pose.x,1.2,0.01);EXPECT_NEAR(fix.pose.yaw,0,0.02);
  // Expected heading 90 deg off: a 0.90 x 0.64 cart cannot be entered that way.
  EXPECT_FALSE(detect(scan(cart_legs(cart,k)),{1.2,0,PI/2},k).ok);
}

TEST(Cart, NoCartNoFix) {
  CartParams k;
  const auto pts=scan({{1.0,0.5}},0.02,2.0);             // one post and a wall
  const auto fix=detect(pts,{1.0,0,0},k);
  EXPECT_FALSE(fix.ok);EXPECT_FALSE(fix.reason.empty());
}

TEST(Cart, LookalikeLegsFarFromTheStationAreIgnored) {
  CartParams k;
  // A cart 0.8 m beside the station, a wall behind: its near legs must not
  // propose a cart at the station (the lidar sees the wall where the other
  // two legs would have to stand).
  const auto fix=detect(scan(cart_legs({1.0,0.8,0},k),0.02,2.5),{1.0,0,0},k);
  EXPECT_FALSE(fix.ok);
}

TEST(Cart, ClearanceSeesLegsBesideTheBodyAndIgnoresThemAhead) {
  CartParams k;
  const Pose cart{0,0,0};
  const auto pts=scan(cart_legs({0.0,0.0,0},k));
  const auto c=cart_clearance(pts,&cart,k);
  EXPECT_GT(c.front,1.0);                                // legs are not "in the lane"
  // Far legs at x=+0.32 are just past the body; nothing beside it.
  auto box=scan({{0.40,0.0}});                           // a box in the lane
  EXPECT_NEAR(cart_clearance(box,&cart,k).front,0.40-0.02-0.275,0.01);
  auto rub=scan({{0.15,0.275+0.02+0.006}});              // a leg 6 mm from the left side
  EXPECT_NEAR(cart_clearance(rub,nullptr,k).left,0.006,0.004);
}

TEST(Cart, CreepRefusesTheGateWhenNotLinedUp) {
  CartParams k;CartCreepParams c;
  const Pose cart{0,0,0};
  const double gate=cart_gate_along(k);
  // Lined up -> drives in.
  auto ok=cart_creep({gate+0.01,0.005,0.01},cart,0,1,true,false,k,c);
  EXPECT_FALSE(ok.misaligned);EXPECT_GT(ok.v,0);
  // 3 cm off at the gate -> refuse.
  auto off=cart_creep({gate+0.01,0.03,0},cart,0,1,true,false,k,c);
  EXPECT_TRUE(off.misaligned);EXPECT_EQ(off.v,0);
  // 5 deg off -> refuse.
  EXPECT_TRUE(cart_creep({gate+0.01,0,0.09},cart,0,1,true,false,k,c).misaligned);
  // 1.2 cm off AND 2 deg: the centre alone would pass, but the front corner
  // is 1.2 + 0.96 = 2.2 cm out -> refuse (would leave < 1 cm to a leg).
  EXPECT_TRUE(cart_creep({gate+0.01,0.012,0.035},cart,0,1,true,false,k,c).misaligned);
  EXPECT_FALSE(cart_creep({gate+0.01,0.004,0.035},cart,0,1,true,false,k,c).misaligned);
  // Before the gate, an offset is steered out, not refused.
  auto early=cart_creep({-1.0,0.04,0},cart,0,1,true,false,k,c);
  EXPECT_FALSE(early.misaligned);EXPECT_LT(early.w,0);   // left of the line -> turn right
}

TEST(Cart, CreepConvergesOntoTheAxisAndStopsOnTheCentre) {
  CartParams k;CartCreepParams c;
  const Pose cart{0,0,0};
  Pose r{-1.0,0.05,0.12};                                // 5 cm, 7 deg off at staging
  bool inside=false, done=false;
  for(int i=0;i<4000 && !done;++i) {                     // 20 Hz
    auto cmd=cart_creep(r,cart,0,1,true,inside,k,c);
    ASSERT_FALSE(cmd.misaligned)<<"at along "<<robot_in_cart(r,cart).along<<" lateral "<<robot_in_cart(r,cart).lateral;
    if(cmd.done) {done=true;break;}
    if(robot_in_cart(r,cart).along>=cart_gate_along(k)) inside=true;
    r.yaw+=cmd.w*0.05;r.x+=cmd.v*0.05*std::cos(r.yaw);r.y+=cmd.v*0.05*std::sin(r.yaw);
    // Past the gate the body corners must stay inside the legs' inner faces (0.30).
    if(inside) {EXPECT_LT(std::abs(r.y)+0.275*std::cos(r.yaw)+0.275*std::abs(std::sin(r.yaw)),0.30);}
  }
  ASSERT_TRUE(done);
  EXPECT_NEAR(r.x,0,0.01);EXPECT_NEAR(r.y,0,0.01);EXPECT_NEAR(r.yaw,0,0.03);
}

TEST(Cart, ReverseCreepBacksOutAlongTheAxis) {
  CartParams k;CartCreepParams c;
  Pose r{0,0.003,0.01};
  bool done=false;
  for(int i=0;i<4000 && !done;++i) {
    auto cmd=cart_creep(r,{0,0,0},-1.0,-1,false,true,k,c);
    if(cmd.done) {done=true;break;}
    EXPECT_LE(cmd.v,0);
    r.yaw+=cmd.w*0.05;r.x+=cmd.v*0.05*std::cos(r.yaw);r.y+=cmd.v*0.05*std::sin(r.yaw);
  }
  ASSERT_TRUE(done);EXPECT_NEAR(r.x,-1.0,0.01);EXPECT_LT(std::abs(r.y),0.01);
}

TEST(Cart, TwoDiagonalLegsAreNotEnough) {
  CartParams k;
  EXPECT_FALSE(fit_cart({{0.68,0.32},{1.32,-0.32}},{1.0,0,0},k).ok);
  EXPECT_TRUE(fit_cart({{1.32,0.32},{1.32,-0.32}},{1.0,0,0},k).ok);   // the far pair is
}

TEST(Cart, WideSearchFindsATurnedCartBesideTheRobot) {
  // As measured on the robot 2026-12-15: 0.635 m square cart, 3.5 cm legs,
  // centre 1.16 m to the right, turned ~21 deg. Ungated search (cart_check).
  CartParams k;k.depth=k.width=0.635;k.leg=0.035;
  const Pose cart{-0.13,-1.15,-1.21};
  CartParams wide=k;wide.gate_xy=3.0;wide.gate_yaw=PI;
  const auto fix=detect(scan(cart_legs(cart,k),0.0175),{0,0,0},wide);
  ASSERT_TRUE(fix.ok)<<fix.reason;
  EXPECT_EQ(fix.legs,4);
  EXPECT_NEAR(fix.pose.x,-0.13,0.01);EXPECT_NEAR(fix.pose.y,-1.15,0.01);
  // The normal 20 deg gate refuses it from a heading 21 deg off.
  EXPECT_FALSE(detect(scan(cart_legs(cart,k),0.0175),{-0.13,-1.15,-PI/2},k).ok);
}

TEST(Cart, MeasuredCartNeverLeavesLessThanTheGuardGapBesideTheBody) {
  // The real cart (0.635 m, 3.5 cm legs: 2.5 cm a side). From any staging
  // error Nav2 may leave (<= 0.16 m, <= 9 deg), with back-off retries, the
  // body must stay >= cart_min_side_gap_m (8 mm) from the legs' inner faces.
  CartParams k;k.depth=k.width=0.635;k.leg=0.035;CartCreepParams c;
  const double face=k.width/2-k.leg/2;
  for(double lat:{-0.16,-0.10,-0.06,-0.02,0.0,0.03,0.08,0.12,0.16}) for(double yaw:{-0.15,-0.05,0.0,0.08,0.15}) {
    Pose r{-1.0,lat,yaw};bool inside=false,back=false,done=false;int tries=0;double gap=1;
    for(int i=0;i<20000 && !done;++i) {
      auto cmd=back?cart_creep(r,{0,0,0},-1.0,-1,false,false,k,c):cart_creep(r,{0,0,0},0,1,true,inside,k,c);
      if(!back && cmd.misaligned) {ASSERT_LE(++tries,2)<<"refused from "<<lat<<","<<yaw;back=true;continue;}
      if(cmd.done) {if(back) {back=false;continue;} done=true;break;}
      if(!back && !inside && r.x>=cart_gate_along(k)) inside=true;
      r.yaw+=cmd.w*0.05;r.x+=cmd.v*0.05*std::cos(r.yaw);r.y+=cmd.v*0.05*std::sin(r.yaw);
      if(inside) gap=std::min(gap,face-(std::abs(r.y)+0.275*std::cos(r.yaw)+0.275*std::abs(std::sin(r.yaw))));
    }
    ASSERT_TRUE(done)<<"from "<<lat<<","<<yaw;
    EXPECT_GE(gap,0.008)<<"from "<<lat<<","<<yaw;
    EXPECT_NEAR(r.y,0,0.01);
  }
}
