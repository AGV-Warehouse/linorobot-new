#pragma once
#include "linorobot2_fleet_bridge/route_guard.hpp"
#include <cmath>
#include <cstdint>
namespace fleet {
inline double normalized_yaw(double yaw) {
  return std::atan2(std::sin(yaw),std::cos(yaw));
}
// An unconstrained transit node must not silently request a world-east turn.
inline Pose navigation_target(Pose start, Pose target, bool heading_required) {
  if(!heading_required && std::hypot(target.x-start.x,target.y-start.y)>1e-9)
    target.yaw=std::atan2(target.y-start.y,target.x-start.x);
  return target;
}
inline double quaternion_yaw(double x,double y,double z,double w) {
  return normalized_yaw(std::atan2(2*(w*z+x*y),1-2*(y*y+z*z)));
}

// Order start: on the first node, near enough to drive onto it first
// (rejoin approach), or too far (reject).
enum class StartDecision { AtNode, Rejoin, Reject };
inline StartDecision start_decision(double distance, double arrival_tolerance, double rejoin_radius) {
  if(!std::isfinite(distance) || distance<0) return StartDecision::Reject;
  if(distance<=arrival_tolerance) return StartDecision::AtNode;
  if(distance<=rejoin_radius) return StartDecision::Rejoin;
  return StartDecision::Reject;
}
// Rejoin approach goal: the first node, arriving with the node's theta if it
// has one, else facing the second node (ready for the first edge), else along
// robot -> node.
inline Pose approach_target(Pose robot, Pose node, bool has_theta, const Pose* second) {
  if(has_theta) return node;
  if(second && std::hypot(second->x-node.x,second->y-node.y)>1e-9)
    node.yaw=std::atan2(second->y-node.y,second->x-node.x);
  else if(std::hypot(node.x-robot.x,node.y-robot.y)>1e-9)
    node.yaw=std::atan2(node.y-robot.y,node.x-robot.x);
  return node;
}

// lastNodeId to report. During an order VDA5050 wants the last TRAVERSED node
// even mid-edge, so it is kept. Idle, a node is only reported while the robot
// is within `tolerance` of it: after a cancel/reconcile, a reboot or being
// carried away, the old point would otherwise stick and the fleet server would
// place the robot there. "" = no node (sequence 0).
inline bool report_last_node(bool order_active, bool pose_known, Pose node, Pose robot,
                             bool robot_localized, double tolerance) {
  if(order_active) return true;
  return pose_known && robot_localized && std::hypot(node.x-robot.x,node.y-robot.y)<=tolerance;
}

// A matching old TF is not localization confirmation. Both AMCL and TF must
// advance past the request; AMCL must also report bounded uncertainty.
class LocalizationConfirmation {
  std::int64_t requested_=0, evidence_=0;
  Pose target_{};
public:
  void begin(std::int64_t requested, Pose target) {requested_=requested;target_=target;evidence_=0;}
  void observe(std::int64_t stamp, Pose pose, double variance_x, double variance_y,
               double variance_yaw, double tolerance) {
    const double yaw=std::atan2(std::sin(pose.yaw-target_.yaw),std::cos(pose.yaw-target_.yaw));
    if(stamp>requested_ && std::isfinite(variance_x) && std::isfinite(variance_y) && std::isfinite(variance_yaw) &&
       variance_x>=0 && variance_x<=0.25 && variance_y>=0 && variance_y<=0.25 &&
       variance_yaw>=0 && variance_yaw<=0.0685 &&
       std::hypot(pose.x-target_.x,pose.y-target_.y)<=tolerance && std::abs(yaw)<0.15)
      evidence_=stamp;
  }
  bool confirmed(std::int64_t transform_stamp, std::int64_t now, double max_age) const {
    return evidence_>requested_ && transform_stamp>=evidence_ && transform_stamp>requested_ &&
      now>=evidence_ && (now-evidence_)*1e-9<=max_age;
  }
};
}
