#pragma once
// Parking UNDER a cart (pure geometry, no ROS -- unit-tested in core tests).
//
// The cart is four legs on a rectangle. The robot (0.55 m square) drives in
// NOSE FIRST through the gap between two legs and stops with its centre on the
// cart centre. The lidar sits 0.185 m ahead of the centre and cannot see
// behind ~0.10 m behind the centre (battery box, masked in /scan), so:
//   * the robot always enters forwards (it sees where it is going);
//   * once it is under the cart the NEAR legs are in that blind area, so the
//     final stop is placed from the FAR legs (cart depth is known).
//
// Frames: everything here is 2-D in one frame chosen by the caller. The
// bridge detects in base_footprint and keeps the cart pose in odom.
// Cart frame: origin = cart centre, +x = the entry direction (robot heading
// when parked), legs at (+-depth/2, +-width/2).
#include "linorobot2_fleet_bridge/route_guard.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace fleet {

struct Pt { double x=0, y=0; };

struct CartParams {
  double depth=0.64;      // leg centre spacing ALONG the entry direction (m)
  double width=0.64;      // leg centre spacing ACROSS it: the gap the robot passes
  double leg=0.04;        // leg cross-section as the lidar sees it (m)
  double match_tol=0.03;  // leg within this of a model corner = matched
  double cluster_gap=0.05;// consecutive scan points farther apart start a new cluster
  int min_points=3;       // clusters with fewer returns are noise
  double max_range=2.5;   // ignore returns beyond this (m)
  double gate_xy=0.30;    // a fit must be this close to the expected cart pose ...
  double gate_yaw=0.35;   // ... and this close in heading (rad)
  // Robot footprint (base_footprint at its centre).
  double half_length=0.275, half_width=0.275;
};

struct CartFix {
  bool ok=false;
  std::string reason;
  Pose pose{};            // cart centre + entry heading, in the input frame
  int legs=0;             // model corners matched by a seen leg
  double rms=0;           // fit residual (m)
  std::vector<Pt> seen;   // matched leg centres
};

namespace cart_detail {
constexpr double PI=3.14159265358979323846;
inline double wrap(double a) {return std::atan2(std::sin(a),std::cos(a));}
inline Pt to_frame(Pose f, Pt local) {  // local (in f) -> frame
  const double c=std::cos(f.yaw), s=std::sin(f.yaw);
  return {f.x+c*local.x-s*local.y, f.y+s*local.x+c*local.y};
}
inline Pt to_local(Pose f, Pt p) {      // frame -> local (in f)
  const double c=std::cos(f.yaw), s=std::sin(f.yaw), dx=p.x-f.x, dy=p.y-f.y;
  return {c*dx+s*dy, -s*dx+c*dy};
}
inline std::vector<Pt> corners(const CartParams& k) {
  return {{ k.depth/2, k.width/2},{ k.depth/2,-k.width/2},{-k.depth/2, k.width/2},{-k.depth/2,-k.width/2}};
}
inline bool square(const CartParams& k) {return std::abs(k.depth-k.width)<k.match_tol;}
// The rectangle looks the same rotated by pi (and pi/2 if square): pick the
// equivalent heading closest to the expected one.
inline double snap_yaw(double yaw, double expected, const CartParams& k) {
  const double step=square(k)?PI/2:PI;
  double best=yaw, err=std::abs(wrap(yaw-expected));
  for(int i=1;i<4;++i) {
    const double y=yaw+i*step, e=std::abs(wrap(y-expected));
    if(e<err) {best=y;err=e;}
  }
  return wrap(best);
}
inline bool inside_footprint(Pt p, const CartParams& k, double margin=0) {
  return std::abs(p.x)<=k.half_length+margin && std::abs(p.y)<=k.half_width+margin;
}
}  // namespace cart_detail

// a (+) b: pose b given in a's frame, expressed in a's parent frame.
inline Pose pose_compose(Pose a, Pose b) {
  const auto p=cart_detail::to_frame(a,{b.x,b.y});
  return {p.x,p.y,cart_detail::wrap(a.yaw+b.yaw)};
}
// b expressed in a's frame (a, b in the same frame).
inline Pose pose_relative(Pose a, Pose b) {
  const auto p=cart_detail::to_local(a,{b.x,b.y});
  return {p.x,p.y,cart_detail::wrap(b.yaw-a.yaw)};
}

// Leg-like clusters in one scan. `points` are in scan order, already in the
// robot frame (base_footprint); `sensor` is the lidar origin in that frame.
// Points on the robot itself are dropped. Leg centres are pushed back from
// the visible surface by part of the leg radius, along the sensor ray.
inline std::vector<Pt> leg_candidates(const std::vector<Pt>& points, Pt sensor, const CartParams& k) {
  using namespace cart_detail;
  std::vector<Pt> legs;
  std::vector<Pt> cluster;
  auto flush=[&]{
    if(static_cast<int>(cluster.size())>=k.min_points) {
      const double extent=std::hypot(cluster.back().x-cluster.front().x,cluster.back().y-cluster.front().y);
      if(extent<=k.leg+0.03) {
        Pt c{0,0};
        for(const auto& p:cluster) {c.x+=p.x;c.y+=p.y;}
        c.x/=cluster.size();c.y/=cluster.size();
        const double rx=c.x-sensor.x, ry=c.y-sensor.y, r=std::hypot(rx,ry);
        if(r>1e-6) {c.x+=rx/r*0.35*k.leg;c.y+=ry/r*0.35*k.leg;}
        legs.push_back(c);
      }
    }
    cluster.clear();
  };
  for(const auto& p:points) {
    if(!std::isfinite(p.x) || !std::isfinite(p.y) || std::hypot(p.x-sensor.x,p.y-sensor.y)>k.max_range ||
       inside_footprint(p,k)) {flush();continue;}
    if(!cluster.empty() && std::hypot(p.x-cluster.back().x,p.y-cluster.back().y)>k.cluster_gap) flush();
    cluster.push_back(p);
  }
  flush();
  return legs;
}

namespace cart_detail {
// Match model corners of `pose` to legs; returns matched (model, seen) pairs.
// `mask` gets bit i set for matched corner i (order of corners()).
inline int match(Pose pose, const std::vector<Pt>& legs, const CartParams& k,
                 std::vector<Pt>* model=nullptr, std::vector<Pt>* seen=nullptr, int* mask=nullptr) {
  int n=0;
  const auto cs=corners(k);
  if(mask) *mask=0;
  for(std::size_t i=0;i<cs.size();++i) {
    const auto at=to_frame(pose,cs[i]);
    double best=k.match_tol;const Pt* hit=nullptr;
    for(const auto& l:legs) {const double d=std::hypot(l.x-at.x,l.y-at.y);if(d<=best) {best=d;hit=&l;}}
    if(hit) {++n;if(model) model->push_back(cs[i]);if(seen) seen->push_back(*hit);if(mask) *mask|=1<<i;}
  }
  return n;
}
// Two legs on a DIAGONAL fit the cart at two very different headings: not
// enough on their own (corners 0/3 and 1/2 are diagonal).
inline bool diagonal_only(int n, int mask) {return n==2 && (mask==0b1001 || mask==0b0110);}
// Negative evidence: a corner the fit predicts but did not match, where the
// lidar sees THROUGH that spot (a return farther away on the same bearing),
// means there is no leg there -> the fit is wrong (e.g. two legs of a cart
// beside the station proposing a cart that would stand in empty floor).
inline bool contradicted(Pose pose, int mask, const std::vector<Pt>& points, Pt sensor, const CartParams& k) {
  const auto cs=corners(k);
  for(std::size_t i=0;i<cs.size();++i) {
    if(mask&(1<<i)) continue;
    const auto c=to_frame(pose,cs[i]);
    const double bc=std::atan2(c.y-sensor.y,c.x-sensor.x), rc=std::hypot(c.x-sensor.x,c.y-sensor.y);
    for(const auto& p:points) {
      if(!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
      const double bp=std::atan2(p.y-sensor.y,p.x-sensor.x);
      if(std::abs(wrap(bp-bc))>0.01) continue;   // ~0.6 deg
      if(std::hypot(p.x-sensor.x,p.y-sensor.y)>rc+k.leg+0.05) return true;
    }
  }
  return false;
}
// Least-squares rigid fit (2-D Procrustes) of model corners onto seen legs.
inline Pose procrustes(const std::vector<Pt>& model, const std::vector<Pt>& seen) {
  Pt mc{0,0}, sc{0,0};
  for(std::size_t i=0;i<model.size();++i) {mc.x+=model[i].x;mc.y+=model[i].y;sc.x+=seen[i].x;sc.y+=seen[i].y;}
  mc.x/=model.size();mc.y/=model.size();sc.x/=seen.size();sc.y/=seen.size();
  double cross=0, dot=0;
  for(std::size_t i=0;i<model.size();++i) {
    const double ax=model[i].x-mc.x, ay=model[i].y-mc.y, bx=seen[i].x-sc.x, by=seen[i].y-sc.y;
    cross+=ax*by-ay*bx;dot+=ax*bx+ay*by;
  }
  const double yaw=std::atan2(cross,dot), c=std::cos(yaw), s=std::sin(yaw);
  return {sc.x-(c*mc.x-s*mc.y), sc.y-(s*mc.x+c*mc.y), yaw};
}
}  // namespace cart_detail

// Fit the cart rectangle to leg candidates near `expected` (same frame).
// Every leg pair that matches a side or the diagonal proposes a pose; the
// proposal matching the most legs (then closest to `expected`) is refined by
// least squares. Two ADJACENT legs are enough (e.g. the far pair once under
// the cart): the expected pose decides which side of them the cart lies on.
// `points` (the scan the legs came from, same frame) and `sensor` enable the
// see-through check; pass nullptr to skip it.
inline CartFix fit_cart(const std::vector<Pt>& legs, Pose expected, const CartParams& k,
                        const std::vector<Pt>* points=nullptr, Pt sensor={0,0}) {
  using namespace cart_detail;
  CartFix fix;
  if(legs.size()<2) {fix.reason="fewer than 2 leg-like objects in view";return fix;}
  const double diag=std::hypot(k.depth,k.width), alpha=std::atan2(k.width,k.depth);
  std::vector<Pose> proposals;
  for(std::size_t i=0;i<legs.size();++i) for(std::size_t j=i+1;j<legs.size();++j) {
    const Pt a=legs[i], b=legs[j];
    const double d=std::hypot(b.x-a.x,b.y-a.y);
    if(d<1e-6) continue;
    const Pt u{(b.x-a.x)/d,(b.y-a.y)/d}, n{-u.y,u.x}, m{(a.x+b.x)/2,(a.y+b.y)/2};
    const double tol=1.5*k.match_tol;
    for(int s:{1,-1}) {
      if(std::abs(d-k.width)<=tol)   // a width side: the cart extends depth/2 along +-n
        proposals.push_back({m.x+s*k.depth/2*n.x, m.y+s*k.depth/2*n.y, std::atan2(s*n.y,s*n.x)});
      if(std::abs(d-k.depth)<=tol)   // a depth side: the cart extends width/2 along +-n
        proposals.push_back({m.x+s*k.width/2*n.x, m.y+s*k.width/2*n.y, std::atan2(u.y,u.x)});
      if(std::abs(d-diag)<=tol)      // a diagonal: centre is the midpoint
        proposals.push_back({m.x, m.y, std::atan2(u.y,u.x)-s*alpha});
    }
  }
  if(proposals.empty()) {fix.reason="no two legs at the cart's leg spacing";return fix;}
  int best_n=0;double best_err=std::numeric_limits<double>::infinity();Pose best{};
  for(auto p:proposals) {
    p.yaw=snap_yaw(p.yaw,expected.yaw,k);
    const double dxy=std::hypot(p.x-expected.x,p.y-expected.y), dyaw=std::abs(wrap(p.yaw-expected.yaw));
    if(dxy>k.gate_xy || dyaw>k.gate_yaw) continue;
    int mask=0;
    const int n=match(p,legs,k,nullptr,nullptr,&mask);
    if(diagonal_only(n,mask) || (points && contradicted(p,mask,*points,sensor,k))) continue;
    const double err=dxy/k.gate_xy+dyaw/k.gate_yaw;
    if(n>best_n || (n==best_n && err<best_err)) {best_n=n;best_err=err;best=p;}
  }
  if(best_n<2) {
    char m[160];std::snprintf(m,sizeof m,"no leg rectangle within %.2f m / %.0f deg of where the cart should be",
                              k.gate_xy,k.gate_yaw*180/PI);
    fix.reason=m;return fix;
  }
  for(int iter=0;iter<2;++iter) {   // refine: re-match, re-fit
    std::vector<Pt> model, seen;
    if(match(best,legs,k,&model,&seen)<2) break;
    auto refined=procrustes(model,seen);
    refined.yaw=snap_yaw(refined.yaw,expected.yaw,k);
    // Procrustes may return the rotated-equivalent frame; keep the centre.
    best=refined;
  }
  std::vector<Pt> model, seen;
  int mask=0;
  fix.legs=match(best,legs,k,&model,&seen,&mask);
  if(fix.legs<2 || diagonal_only(fix.legs,mask)) {fix.reason="fit diverged";return fix;}
  if(std::hypot(best.x-expected.x,best.y-expected.y)>k.gate_xy || std::abs(wrap(best.yaw-expected.yaw))>k.gate_yaw)
    {fix.reason="refined fit left the expected area";return fix;}
  double sq=0;
  for(std::size_t i=0;i<model.size();++i) {const auto at=to_frame(best,model[i]);sq+=std::pow(at.x-seen[i].x,2)+std::pow(at.y-seen[i].y,2);}
  fix.rms=std::sqrt(sq/model.size());fix.seen=seen;fix.pose=best;fix.ok=true;
  return fix;
}

// ---- The robot's own short-range guard (the Nav2 collision monitor is NOT in
// the loop while docking: it would stop for the legs, which are the target).
struct CartClearance {
  double front=std::numeric_limits<double>::infinity();  // non-leg return ahead of the nose, in the lane
  double left=std::numeric_limits<double>::infinity();   // closest return beside the body (incl. legs)
  double right=std::numeric_limits<double>::infinity();
};
// `points` in the robot frame; `cart` = fitted cart pose in the robot frame
// (its legs are excluded from the FRONT check only: they are beside the lane).
inline CartClearance cart_clearance(const std::vector<Pt>& points, const Pose* cart, const CartParams& k, double lane_margin=0.02) {
  using namespace cart_detail;
  CartClearance c;
  std::vector<Pt> legs;
  if(cart) for(const auto& m:corners(k)) legs.push_back(to_frame(*cart,m));
  for(const auto& p:points) {
    if(!std::isfinite(p.x) || !std::isfinite(p.y) || inside_footprint(p,k)) continue;
    if(std::abs(p.x)<=k.half_length) {               // beside the body
      if(p.y>0) c.left=std::min(c.left,p.y-k.half_width);
      else c.right=std::min(c.right,-p.y-k.half_width);
    } else if(p.x>k.half_length && std::abs(p.y)<=k.half_width+lane_margin) {
      bool leg=false;
      for(const auto& l:legs) if(std::hypot(p.x-l.x,p.y-l.y)<=k.leg/2+0.03) {leg=true;break;}
      if(!leg) c.front=std::min(c.front,p.x-k.half_length);
    }
  }
  return c;
}

// ---- Creep controller (one step). Robot and cart in the same frame.
struct CartCreepParams {
  double speed=0.03;         // m/s (forward in, reverse out)
  double lateral_tol=0.015;  // entry gate: widest body point's sideways offset at the leg line
  double yaw_tol=0.05;       // entry gate: |heading error| (rad, ~3 deg)
  double turn_outside=0.20;  // max |w| before the gate (rad/s)
  double turn_inside=0.04;   // max |w| past the gate: corners must not swing into a leg
  double stop_tol=0.005;     // along-axis distance counted as arrived
};
struct CartPose2 { double along=0, lateral=0, yaw_err=0; };  // robot in the cart frame
inline CartPose2 robot_in_cart(Pose robot, Pose cart) {
  using namespace cart_detail;
  const auto l=to_local(cart,{robot.x,robot.y});
  return {l.x,l.y,wrap(robot.yaw-cart.yaw)};
}
// Robot centre "along" at which the nose reaches the near legs (minus margin):
// the entry gate. Negative = before the cart centre.
inline double cart_gate_along(const CartParams& k, double margin=0.03) {
  return -(k.depth/2+k.leg/2+k.half_length+margin);
}
// How far the robot's widest point sticks out sideways past where a perfectly
// centred, straight robot would be: the centre offset PLUS the swing of the
// front corners from the heading error. This, not the centre offset alone,
// must fit in the gap beside the body (0.635 m cart: 2.5 cm a side; 1.5 cm
// sideways at 2.9 deg is 2.9 cm at the corner -- a leg strike).
inline double cart_corner_offset(const CartPose2& r, const CartParams& k) {
  const double s=std::abs(std::sin(r.yaw_err)), c=std::cos(r.yaw_err);
  return std::abs(r.lateral)+k.half_length*s+k.half_width*(1-c);
}
struct CartCmd {
  double v=0, w=0;
  bool done=false;           // reached goal_along
  bool misaligned=false;     // at the entry gate but not lined up: refuse to go in
};
// Drive along the cart's x axis to goal_along (0 = centred), forward (dir +1)
// or reverse (dir -1), steering onto the axis (pure pursuit on the line).
// `inside` = past the entry gate: turning is clamped hard.
inline CartCmd cart_creep(Pose robot, Pose cart, double goal_along, int dir, bool check_gate, bool inside,
                          const CartParams& k, const CartCreepParams& c) {
  using namespace cart_detail;
  CartCmd cmd;
  const auto r=robot_in_cart(robot,cart);
  const double remaining=dir>0?goal_along-r.along:r.along-goal_along;
  if(remaining<=c.stop_tol) {cmd.done=true;return cmd;}
  if(check_gate && !inside && r.along>=cart_gate_along(k) &&
     (cart_corner_offset(r,k)>c.lateral_tol || std::abs(r.yaw_err)>c.yaw_tol)) {cmd.misaligned=true;return cmd;}
  // Short lookahead: from 5 cm / 7 deg off at a 1 m staging pose the robot must
  // be within lateral_tol by the gate, only ~0.35 m later (unit test).
  const double look=std::clamp(remaining,0.10,0.15);
  const double offset=dir>0?std::atan2(-r.lateral,look):std::atan2(r.lateral,look);
  const double err=wrap(cart.yaw+offset-robot.yaw);
  const double wmax=inside?c.turn_inside:c.turn_outside;
  cmd.w=std::clamp(1.2*err,-wmax,wmax);
  cmd.v=dir*std::clamp(remaining*0.6,0.01,c.speed);
  return cmd;
}

}  // namespace fleet
