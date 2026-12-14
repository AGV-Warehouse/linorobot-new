#pragma once
// Parking next to a wall (pure geometry, no ROS -- unit-tested in core tests).
//
// A destination whose footprint is within `detect` of a mapped wall is a
// parking spot. A square robot cannot turn there (corner sweep 0.389 m >
// 0.275 m half-width + 5 cm gap), so it is reached in two moves:
//   1. normal navigation to a STAGING pose, already at the final heading, far
//      enough out to turn in place;
//   2. a slow CREEP onto the spot: straight forward (nose) / straight reverse
//      (back); for SIDE parking the lane beside the wall has no turning room
//      anywhere (0.325 m < 0.40 m), so staging is also shifted AWAY from the
//      wall and the creep merges into the lane while driving forward (pure
//      pursuit on the parking line). Corner check for that merge: at 10 cm off
//      the line with a 0.3 m lookahead the heading is ~18 deg and the corner
//      reaches 0.275*(cos+sin) = 0.346 m sideways while the wall is 0.425 m
//      away; both shrink together as the robot converges.
// The mode follows from which side of the footprint the wall is on.
#include "linorobot2_fleet_bridge/route_guard.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace fleet {

struct Grid {  // nav_msgs/OccupancyGrid without ROS
  int width=0, height=0;
  double res=0.05, ox=0, oy=0;
  std::vector<int8_t> data;
  bool empty() const { return data.empty() || width<=0 || height<=0; }
  // Occupied (>= 65) or off the map counts as blocked; unknown (-1) too.
  bool blocked(double x, double y) const {
    const int c=static_cast<int>(std::floor((x-ox)/res)), r=static_cast<int>(std::floor((y-oy)/res));
    if(c<0 || r<0 || c>=width || r>=height) return true;
    const int8_t v=data[static_cast<std::size_t>(r)*width+c];
    return v<0 || v>=65;
  }
};

enum class ParkMode { None, Nose, Side, Back };
inline const char* park_mode_name(ParkMode m) {
  return m==ParkMode::Nose?"nose":m==ParkMode::Side?"side":m==ParkMode::Back?"back":"none";
}

struct ParkParams {
  double half_length=0.275, half_width=0.275;  // footprint (square 0.55 m)
  double detect=0.15;          // footprint this close to a wall -> parking spot
  double min_gap=0.05;         // nose / side
  double min_gap_back=0.10;    // back: rear lidar view is masked (battery box)
  double stage_min=0.45, stage_max=0.90, stage_step=0.05;
  double turn_radius=0.40;     // must be free around the staging centre (corner sweep 0.389)
  double unpark_min=0.30;      // back out at least this far: the camera turn-stop zone (0.42 m)
                               // sees furniture the map misses, e.g. the couch at S4 (2026-12-13)
  double side_offset_step=0.05, side_offset_max=0.30;  // side: shift staging away from the wall
};

struct ParkPlan {
  ParkMode mode=ParkMode::None;
  bool ok=false;
  std::string reason;
  double clearance[4]={0,0,0,0};  // front, back, left, right (m, from the footprint edge)
  Pose final_pose{}, staging{};
  int direction=1;                // +1 forward creep, -1 reverse creep
  double creep=0;                 // staging -> final distance along the heading (m)
  double lateral=0;               // side: staging offset from the parking line (m, body +y)
};

namespace park_detail {
inline Pose body_to_map(Pose p, double bx, double by) {
  return {p.x+bx*std::cos(p.yaw)-by*std::sin(p.yaw), p.y+bx*std::sin(p.yaw)+by*std::cos(p.yaw), 0};
}
// Free distance from one footprint edge outward (min over samples along the edge), up to max.
inline double edge_clearance(const Grid& g, Pose p, int side, const ParkParams& k, double max) {
  // side: 0 front(+x) 1 back(-x) 2 left(+y) 3 right(-y), in the body frame
  const double ex=(side==0?k.half_length:side==1?-k.half_length:0), ey=(side==2?k.half_width:side==3?-k.half_width:0);
  const double nx=(side==0?1:side==1?-1:0), ny=(side==2?1:side==3?-1:0);
  const double tx=(side<2?0:1), ty=(side<2?1:0);
  const double span=(side<2?k.half_width:k.half_length);
  const double step=g.res*0.5;
  double best=max;
  for(int i=0;i<=8;++i) {
    const double t=-span+2*span*i/8.0;
    for(double d=0;d<best;d+=step) {
      const auto q=body_to_map(p,ex+nx*d+tx*t,ey+ny*d+ty*t);
      if(g.blocked(q.x,q.y)) {best=d;break;}
    }
  }
  return best;
}
inline bool footprint_free(const Grid& g, Pose p, const ParkParams& k) {
  const double step=g.res*0.5;
  for(double x=-k.half_length;x<=k.half_length+1e-9;x+=step)
    for(double y=-k.half_width;y<=k.half_width+1e-9;y+=step) {
      const auto q=body_to_map(p,x,y);
      if(g.blocked(q.x,q.y)) return false;
    }
  return true;
}
inline bool disc_free(const Grid& g, double cx, double cy, double r) {
  for(double x=-r;x<=r+1e-9;x+=g.res*0.5)
    for(double y=-r;y<=r+1e-9;y+=g.res*0.5)
      if(x*x+y*y<=r*r && g.blocked(cx+x,cy+y)) return false;
  return true;
}
}  // namespace park_detail

// Plan parking at `final_pose` (the destination node's pose, yaw = final heading).
// mode None = not near a wall: drive there normally.
inline ParkPlan plan_park(const Grid& g, Pose final_pose, const ParkParams& k=ParkParams()) {
  using namespace park_detail;
  ParkPlan plan;
  plan.final_pose=final_pose;
  if(g.empty()) {plan.reason="no map";return plan;}
  const double look=k.detect+0.05;
  for(int s=0;s<4;++s) plan.clearance[s]=edge_clearance(g,final_pose,s,k,look);
  const int nearest=static_cast<int>(std::min_element(plan.clearance,plan.clearance+4)-plan.clearance);
  if(plan.clearance[nearest]>k.detect) return plan;  // not a parking spot
  plan.mode=nearest==0?ParkMode::Nose:nearest==1?ParkMode::Back:ParkMode::Side;
  plan.direction=plan.mode==ParkMode::Back?-1:1;
  const double c=std::cos(final_pose.yaw), s=std::sin(final_pose.yaw);
  // Keep the minimum gap: nose/back can stop short along the heading; a side
  // spot cannot be fixed by a straight creep.
  if(plan.mode==ParkMode::Nose && plan.clearance[0]<k.min_gap) {
    const double back=k.min_gap-plan.clearance[0];
    plan.final_pose.x-=back*c;plan.final_pose.y-=back*s;
  } else if(plan.mode==ParkMode::Back && plan.clearance[1]<k.min_gap_back) {
    const double fwd=k.min_gap_back-plan.clearance[1];
    plan.final_pose.x+=fwd*c;plan.final_pose.y+=fwd*s;
  } else if(plan.mode==ParkMode::Side && plan.clearance[nearest]<k.min_gap) {
    char m[160];std::snprintf(m,sizeof m,"side parking spot is %.3f m from the wall, below the %.3f m minimum gap: move the point out",
                              plan.clearance[nearest],k.min_gap);
    plan.reason=m;return plan;
  }
  if(!footprint_free(g,plan.final_pose,k)) {plan.reason="robot footprint at the parking spot overlaps the map";return plan;}
  // Staging: back along the approach (and, for side parking, out from the
  // wall) until the robot can turn there and the lane to the spot is clear.
  const int wall_side=nearest==2?1:-1;  // side mode: +1 wall on the left
  const double off_max=plan.mode==ParkMode::Side?k.side_offset_max:0.0;
  for(double off=(plan.mode==ParkMode::Side?k.side_offset_step:0.0);off<=off_max+1e-9;off+=k.side_offset_step) {
    const double lat=plan.mode==ParkMode::Side?-wall_side*off:0.0;  // away from the wall
    for(double d=k.stage_min;d<=k.stage_max+1e-9;d+=k.stage_step) {
      Pose st=plan.final_pose;
      st.x+=-plan.direction*d*c-lat*s;st.y+=-plan.direction*d*s+lat*c;
      if(!disc_free(g,st.x,st.y,k.turn_radius)) continue;
      bool lane=true;
      for(double t=0;t<=1.0 && lane;t+=0.025) {  // interpolated poses staging -> spot
        Pose q{st.x+(plan.final_pose.x-st.x)*t,st.y+(plan.final_pose.y-st.y)*t,plan.final_pose.yaw};
        lane=footprint_free(g,q,k);
      }
      if(!lane) continue;
      plan.staging=st;plan.creep=d;plan.lateral=lat;plan.ok=true;return plan;
    }
  }
  char m[160];std::snprintf(m,sizeof m,"no staging spot within %.2f m with %.2f m turning room and a clear straight lane",
                            k.stage_max,k.turn_radius);
  plan.reason=m;return plan;
}

// Leaving a spot (unpark). Unlike parking, the START pose is where the robot
// physically is, so mapped cells inside its footprint are map error (seen on
// 2026-12-13: map clearance 0 front+left at S4 while the lidar measured 5.5 cm)
// and are ignored, and the exit lane is checked with a footprint shrunk by
// `slack` (map error near walls); the creep itself is guarded by the lidar
// collision monitor. Finds the shortest straight (or, beside a wall, merging)
// move, forward or reverse, to a pose with real turning room.
inline ParkPlan plan_unpark(const Grid& g, Pose here, const ParkParams& k=ParkParams(), double slack=0.06) {
  using namespace park_detail;
  ParkPlan plan;
  plan.final_pose=here;
  if(g.empty()) {plan.reason="no map";return plan;}
  const double look=k.detect+0.05;
  for(int s=0;s<4;++s) plan.clearance[s]=edge_clearance(g,here,s,k,look);
  const int nearest=static_cast<int>(std::min_element(plan.clearance,plan.clearance+4)-plan.clearance);
  if(plan.clearance[nearest]>k.detect) return plan;           // not parked
  plan.mode=nearest==0?ParkMode::Nose:nearest==1?ParkMode::Back:ParkMode::Side;
  const double c=std::cos(here.yaw), s=std::sin(here.yaw);
  ParkParams lane=k;lane.half_length-=slack;lane.half_width-=slack;
  auto in_start=[&](double x,double y) {                       // inside the robot's own footprint now
    const double bx=(x-here.x)*c+(y-here.y)*s, by=-(x-here.x)*s+(y-here.y)*c;
    return std::abs(bx)<=k.half_length && std::abs(by)<=k.half_width;
  };
  auto lane_free=[&](Pose q) {
    const double step=g.res*0.5;
    for(double x=-lane.half_length;x<=lane.half_length+1e-9;x+=step)
      for(double y=-lane.half_width;y<=lane.half_width+1e-9;y+=step) {
        const auto m=body_to_map(q,x,y);
        if(!in_start(m.x,m.y) && g.blocked(m.x,m.y)) return false;
      }
    return true;
  };
  // Away from the nearer end first; beside a wall also shift away from it.
  const int first=plan.clearance[0]<plan.clearance[1]?-1:1;
  std::vector<double> lats{0.0};
  const bool wall_left=plan.clearance[2]<=k.detect, wall_right=plan.clearance[3]<=k.detect;
  if(wall_left!=wall_right)
    for(double o=k.side_offset_step;o<=k.side_offset_max+1e-9;o+=k.side_offset_step) lats.push_back(wall_left?-o:o);
  for(int dir:{first,-first})
    for(double lat:lats)
      for(double d=k.unpark_min;d<=k.stage_max+1e-9;d+=k.stage_step) {
        Pose st{here.x+dir*d*c-lat*s,here.y+dir*d*s+lat*c,here.yaw};
        if(!disc_free(g,st.x,st.y,k.turn_radius)) continue;
        bool ok=true;
        for(double t=0.05;t<=1.0+1e-9 && ok;t+=0.05)
          ok=lane_free({here.x+(st.x-here.x)*t,here.y+(st.y-here.y)*t,here.yaw});
        if(!ok) continue;
        plan.staging=st;plan.direction=dir;plan.creep=d;plan.lateral=lat;plan.ok=true;return plan;
      }
  plan.reason="no straight way out to a spot with turning room within 0.90 m";
  return plan;
}

}  // namespace fleet
