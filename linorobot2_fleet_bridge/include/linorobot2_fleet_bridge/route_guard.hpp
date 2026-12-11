#pragma once
#include <cmath>
#include <vector>

namespace fleet {
struct Pose { double x=0, y=0, yaw=0; };
// Centreline corridor. Width is for robot CENTRES after footprint/braking margin.
class RouteGuard {
public:
  explicit RouteGuard(double half_width): width_(half_width) {}
  // half_width <= 0: the configured edge corridor; otherwise this leg's own width
  // (the rejoin approach uses a robot->node capsule of its own width).
  void authorize(Pose start, Pose end, double half_width=-1);
  // Corridor of half_width around a planned path (polyline) instead of a
  // straight segment: long rejoin approaches follow the Nav2 plan around walls.
  void authorize_path(const std::vector<Pose>& path, double half_width);
  void revoke() { active_=false; path_.clear(); }
  bool contains(Pose point) const;
  double distance(Pose point) const;   // to the authorized line / path (inf if inactive)
  double half_width() const { return leg_width_; }
  bool accepts(const std::vector<Pose>& path) const;
  bool active() const { return active_; }
private:
  Pose start_, end_;
  double width_, leg_width_=0;
  std::vector<Pose> path_;  // non-empty = polyline corridor
  bool active_=false;
};
}
