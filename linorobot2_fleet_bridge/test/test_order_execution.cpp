#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include "linorobot2_fleet_bridge/vda_actions.hpp"
#include "linorobot2_fleet_bridge/route_guard.hpp"
using namespace fleet;
Json sample() {return Json::parse(R"({"orderId":"o1","orderUpdateId":0,"nodes":[{"nodeId":"a","sequenceId":0,"released":true,"nodePosition":{"x":0,"y":0,"mapId":"map"},"actions":[]},{"nodeId":"b","sequenceId":2,"released":false,"nodePosition":{"x":2,"y":0,"mapId":"map"},"actions":[]}],"edges":[{"edgeId":"ab","sequenceId":1,"released":false,"startNodeId":"a","endNodeId":"b","actions":[]}]})");}
TEST(Orders, HorizonCannotExecute) {Journal j(":memory:");OrderBook b(j);b.cancel();b.accept(sample(),"map");b.complete();EXPECT_TRUE(b.next().is_null());}
TEST(Orders, FreshProcessRequiresReconciliationBeforeFirstOrder) {
  Journal j(":memory:");OrderBook b(j);EXPECT_TRUE(b.paused);EXPECT_TRUE(b.blocked);
  EXPECT_THROW(b.accept(sample(),"map"),std::invalid_argument);
  b.cancel();EXPECT_NO_THROW(b.accept(sample(),"map"));
}
TEST(Orders, RejectReusedVersion) {Journal j(":memory:");OrderBook b(j);b.cancel();auto o=sample();b.accept(o,"map");o["nodes"][1]["nodePosition"]["x"]=3;EXPECT_THROW(b.accept(o,"map"),std::invalid_argument);}
TEST(Orders, RejectFractionalNegativeAndOverflowSequences) {
  for(const auto bad:Json::array({-1,0.5,4294967296ULL})) {
    Journal j(":memory:");OrderBook b(j);b.cancel();auto o=sample();o["nodes"][0]["sequenceId"]=bad;
    EXPECT_THROW(b.accept(o,"map"),std::invalid_argument);
  }
}
TEST(Orders, RejectActionsAndWrongMap) {
  Journal j(":memory:");OrderBook b(j);b.cancel();auto o=sample();
  EXPECT_THROW(b.accept(o,"other"),std::invalid_argument);
  o["nodes"][0]["actions"].push_back({{"actionType","pick"}});
  EXPECT_THROW(b.accept(o,"map"),std::invalid_argument);
}
TEST(Orders, ExtendBaseBeforeReachingDecisionPoint) {
  Journal j(":memory:");OrderBook b(j);b.cancel();auto o=sample();
  o["nodes"][1]["released"]=true;o["edges"][0]["released"]=true;
  b.accept(o,"map");b.complete();
  auto update=o;update["orderUpdateId"]=1;
  update["nodes"]=Json::array({o["nodes"][1],{{"nodeId","c"},{"sequenceId",4},{"released",true},{"nodePosition",{{"x",4},{"y",0},{"mapId","map"}}},{"actions",Json::array()}}});
  update["edges"]=Json::array({{{"edgeId","bc"},{"sequenceId",3},{"released",true},{"startNodeId","b"},{"endNodeId","c"},{"actions",Json::array()}}});
  b.accept(update,"map");EXPECT_EQ(b.next()["nodeId"],"b");
  b.complete();EXPECT_EQ(b.next()["nodeId"],"c");
  EXPECT_NO_THROW(b.accept(update,"map"));
}
TEST(Route, RejectShortcutOutsideAuthorizedCapsule) {RouteGuard g(0.15);g.authorize({0,0,0},{2,0,0});EXPECT_TRUE(g.accepts({{0,0,0},{1,0.1,0},{2,0,0}}));EXPECT_FALSE(g.accepts({{0,0,0},{1,0.3,0},{2,0,0}}));g.revoke();EXPECT_FALSE(g.contains({1,0,0}));}
TEST(Route, ApproachLegUsesItsOwnCapsuleWidth) {
  // Edge corridor 0.15; a rejoin approach authorizes robot->node with 0.3.
  RouteGuard g(0.15);
  g.authorize({0,0,0},{0.5,0,0},0.3);
  EXPECT_TRUE(g.contains({0.25,0.25,0}));EXPECT_FALSE(g.contains({0.25,0.35,0}));
  g.authorize({0,0,0},{2,0,0});                      // next edge: back to the configured width
  EXPECT_FALSE(g.contains({1,0.25,0}));EXPECT_TRUE(g.contains({1,0.1,0}));
}
TEST(Route, PlannedPathCorridorFollowsTheRouteNotTheShortcut) {
  // L-shaped plan around a wall corner: (0,0)->(2,0)->(2,2).
  RouteGuard g(0.15);
  g.authorize_path({{0,0,0},{2,0,0},{2,2,0}},0.3);
  EXPECT_TRUE(g.contains({1,0.2,0}));    // along the first leg
  EXPECT_TRUE(g.contains({2.2,1,0}));    // along the second leg
  EXPECT_FALSE(g.contains({1,1,0}));     // the straight-line shortcut through the wall
  EXPECT_FALSE(g.contains({1,0.4,0}));   // outside the corridor
  g.authorize({0,0,0},{2,0,0});          // a normal edge afterwards: straight again
  EXPECT_FALSE(g.contains({2.2,1,0}));
  EXPECT_THROW(g.authorize_path({},0.3),std::invalid_argument);
  g.revoke();EXPECT_FALSE(g.contains({1,0,0}));
}
TEST(LastNode, PositionIsStoredAndSurvivesRestartButCancelDoesNotMoveIt) {
  const auto path=std::string(::testing::TempDir())+"last_node.sqlite";
  std::remove(path.c_str());
  {
    Journal j(path);OrderBook b(j);b.cancel();b.accept(sample(),"map");b.complete();  // reach "a" at (0,0)
    EXPECT_EQ(b.last_node,"a");EXPECT_TRUE(b.last_node_pose_known);
    EXPECT_DOUBLE_EQ(b.last_node_pose.x,0);EXPECT_TRUE(b.active());    // horizon node "b": order still active
    b.cancel();EXPECT_FALSE(b.active());EXPECT_EQ(b.last_node,"a");    // cancel ends it, keeps id+pose; reporting decides
  }
  Journal j(path);OrderBook restarted(j);                               // power cut / reboot
  EXPECT_EQ(restarted.last_node,"a");EXPECT_TRUE(restarted.last_node_pose_known);
  std::remove(path.c_str());
}
TEST(LastNode, JournalWithoutPositionIsUnknown) {
  Journal j(":memory:");
  j.put("execution",R"({"order":{},"lastMessage":{},"index":0,"actions":[],"lastNodeId":"P1","lastNodeSequenceId":2,"paused":true})");
  OrderBook b(j);EXPECT_EQ(b.last_node,"P1");EXPECT_FALSE(b.last_node_pose_known);
}
TEST(Route, DistanceToTheEdgeLineReportsHowFarAPlanStrays) {
  // The R5 failure (2026-12-11): plan bulged 0.27 m off the edge line, limit 0.15.
  RouteGuard g(0.15);
  EXPECT_TRUE(std::isinf(g.distance({0,0,0})));
  g.authorize({0,0,0},{0,2,0});
  EXPECT_NEAR(g.distance({0.27,1.0,0}),0.27,1e-12);EXPECT_NEAR(g.half_width(),0.15,1e-12);
  EXPECT_FALSE(g.accepts({{0,0,0},{0.27,1.0,0},{0,2,0}}));
  g.authorize_path({{0,0,0},{1,0,0}},0.3);EXPECT_NEAR(g.distance({0.5,0.2,0}),0.2,1e-12);
}
TEST(Orders, OldCompletedOrderNeverRunsAgain) {
  Journal j(":memory:");OrderBook b(j);b.cancel();auto o=sample();
  o["nodes"][1]["released"]=true;o["edges"][0]["released"]=true;
  b.accept(o,"map");b.complete();b.complete();
  auto second=o;second["orderId"]="second";b.accept(second,"map");b.complete();b.complete();
  EXPECT_THROW(b.accept(o,"map"),std::invalid_argument);
}

TEST(Orders, ReconciliationRejectsOldIntentAcrossRestart) {
  Journal journal(":memory:");const auto old=sample();
  {
    OrderBook book(journal);book.cancel();book.paused=false;book.accept(old,"map");
    book.blocked=true;book.paused=true;book.persist();
    EXPECT_THROW(book.accept(old,"map"),std::invalid_argument);
    // The reconcile service uses cancel before it explicitly clears pause.
    book.cancel();EXPECT_TRUE(book.paused);
    EXPECT_THROW(book.accept(old,"map"),std::invalid_argument);
  }
  OrderBook recovered(journal);
  EXPECT_TRUE(recovered.blocked);EXPECT_TRUE(recovered.paused);
  recovered.cancel();
  EXPECT_THROW(recovered.accept(old,"map"),std::invalid_argument);
  auto fresh=old;fresh["orderId"]="new-explicit-intent";
  EXPECT_NO_THROW(recovered.accept(fresh,"map"));
  EXPECT_TRUE(recovered.paused); // Admission alone never resumes execution.
}
