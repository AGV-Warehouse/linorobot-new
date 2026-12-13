#include <gtest/gtest.h>
#include "linorobot2_fleet_bridge/runtime_policy.hpp"
using namespace fleet;
TEST(Heading, UnconstrainedTransitFollowsIncomingEdgeButParkingKeepsExplicitHeading) {
  const auto west=navigation_target({7,2,0},{4,2,0},false);
  EXPECT_DOUBLE_EQ(west.x,4); EXPECT_DOUBLE_EQ(west.y,2);
  EXPECT_NEAR(std::abs(west.yaw),std::acos(-1.0),1e-12);
  EXPECT_NEAR(navigation_target({4,2,0},{4,5,0},false).yaw,std::acos(-1.0)/2,1e-12);
  EXPECT_DOUBLE_EQ(navigation_target({7,2,0},{4,2,0},true).yaw,0);
  EXPECT_DOUBLE_EQ(navigation_target({4,2,0},{4,2,.5},false).yaw,.5);
}
TEST(Localization, OldMatchingPoseCannotCompleteANewRequest) {
  LocalizationConfirmation c;c.begin(10000000000LL,{1,2,0});
  c.observe(9000000000LL,{1,2,0},.01,.01,.01,.12);
  EXPECT_FALSE(c.confirmed(11000000000LL,11000000000LL,2));
  c.observe(11000000000LL,{1,2,0},.01,.01,.01,.12);
  EXPECT_FALSE(c.confirmed(9000000000LL,11000000000LL,2));
  EXPECT_TRUE(c.confirmed(11000000000LL,11000000000LL,2));
  EXPECT_FALSE(c.confirmed(14000000000LL,14000000000LL,2));
}
TEST(Localization, UncertainOrWrongPoseDoesNotConfirm) {
  LocalizationConfirmation c;c.begin(100,{1,2,0});
  c.observe(200,{1,2,0},.9,.01,.01,.12);EXPECT_FALSE(c.confirmed(200,200,2));
  c.observe(200,{8,2,0},.01,.01,.01,.12);EXPECT_FALSE(c.confirmed(200,200,2));
  c.observe(200,{1,2,1},.01,.01,.01,.12);EXPECT_FALSE(c.confirmed(200,200,2));
  c.observe(200,{1,2,0},.01,.01,.01,.12);EXPECT_TRUE(c.confirmed(200,200,2));
  c.begin(300,{1,2,0});EXPECT_FALSE(c.confirmed(400,400,2));
}

TEST(Localization, NomotionRequestDoesNotMakePreRequestScanFresh) {
  LocalizationConfirmation c;c.begin(62908000000LL,{-4,0,0});
  // The initial-pose response can arrive later while retaining an older scan stamp.
  c.observe(62900000000LL,{-4.0015,.0005,0},.01,.01,.01,.12);
  EXPECT_FALSE(c.confirmed(63100000000LL,63100000000LL,2));
  // A real subsequent AMCL estimate and TF must both advance after the request.
  c.observe(63200000000LL,{-4.0015,.0005,0},.01,.01,.01,.12);
  EXPECT_FALSE(c.confirmed(63100000000LL,63300000000LL,2));
  EXPECT_TRUE(c.confirmed(63300000000LL,63300000000LL,2));
}

TEST(Heading, KernelThetaRangeIncludesFieldRegressionAndPiBoundaries) {
  const double pi=std::acos(-1.0);
  for(const double angle:{3.1517887273207705,pi,-pi,pi+1e-9,-pi-1e-9}) {
    const auto wrapped=normalized_yaw(angle);
    EXPECT_GE(wrapped,-pi);EXPECT_LE(wrapped,pi);
    EXPECT_NEAR(normalized_yaw(wrapped-angle),0,1e-12);
    const double z=std::sin(angle/2),w=std::cos(angle/2);
    const auto yaw=quaternion_yaw(0,0,z,w);
    EXPECT_GE(yaw,-pi);EXPECT_LE(yaw,pi);
    EXPECT_NEAR(normalized_yaw(yaw-wrapped),0,1e-12);
    EXPECT_DOUBLE_EQ(yaw,quaternion_yaw(0,0,-z,-w));
  }
  EXPECT_LT(normalized_yaw(3.1517887273207705),0);
}
TEST(Localization, QuaternionSignAndWrappedPiPoseConfirmSameHeading) {
  const double yaw=3.1517887273207705,z=std::sin(yaw/2),w=std::cos(yaw/2);
  LocalizationConfirmation c;c.begin(100,{-4,0,normalized_yaw(yaw)});
  c.observe(200,{-4,0,quaternion_yaw(0,0,-z,-w)},.01,.01,.01,.12);
  EXPECT_TRUE(c.confirmed(200,200,2));
}
TEST(Rejoin, StartDecisionBands) {
  EXPECT_EQ(start_decision(0.05,0.12,0.6),StartDecision::AtNode);
  EXPECT_EQ(start_decision(0.12,0.12,0.6),StartDecision::AtNode);
  EXPECT_EQ(start_decision(0.159,0.12,0.6),StartDecision::Rejoin);   // the 2026-12-06 P-START case
  EXPECT_EQ(start_decision(0.6,0.12,0.6),StartDecision::Rejoin);
  EXPECT_EQ(start_decision(0.8,0.12,0.6),StartDecision::Reject);
  EXPECT_EQ(start_decision(std::nan(""),0.12,0.6),StartDecision::Reject);
  EXPECT_EQ(start_decision(0.3,0.12,0.12),StartDecision::Reject);     // rejoin disabled = old behaviour
  EXPECT_EQ(start_decision(4.8,0.12,5.0),StartDecision::Rejoin);      // auto-rejoin from anywhere
}
TEST(Rejoin, ApproachHeadingThetaThenSecondNodeThenRobotToNode) {
  const Pose robot{0,0,0}, node{1,0,0.7}, second{1,2,0};
  EXPECT_DOUBLE_EQ(approach_target(robot,node,true,&second).yaw,0.7);                  // node theta wins
  EXPECT_NEAR(approach_target(robot,node,false,&second).yaw,std::acos(-1.0)/2,1e-12);    // face the 2nd node
  EXPECT_NEAR(approach_target(robot,node,false,nullptr).yaw,0.0,1e-12);                  // along robot->node
  const auto t=approach_target(robot,node,false,&second);
  EXPECT_DOUBLE_EQ(t.x,1);EXPECT_DOUBLE_EQ(t.y,0);
}
TEST(LastNode, ReportedOnlyWhereTheRobotIsUnlessAnOrderRuns) {
  const Pose p1{-0.83,1.24,0}, at_p1{-0.80,1.20,0}, elsewhere{0.33,-0.41,0};
  EXPECT_TRUE(report_last_node(false,true,p1,at_p1,true,0.12));      // idle, standing on it
  EXPECT_FALSE(report_last_node(false,true,p1,elsewhere,true,0.12)); // idle, carried away: the 2026-12-11 bug
  EXPECT_FALSE(report_last_node(false,false,p1,at_p1,true,0.12));    // position unknown (old journal)
  EXPECT_FALSE(report_last_node(false,true,p1,at_p1,false,0.12));    // not localized
  EXPECT_TRUE(report_last_node(true,true,p1,elsewhere,true,0.12));   // mid-edge: VDA wants the last traversed node
}
