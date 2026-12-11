#include "linorobot2_fleet_bridge/route_guard.hpp"
#include <algorithm>
#include <stdexcept>
#include <limits>
namespace fleet {
void RouteGuard::authorize(Pose start, Pose end, double half_width) {
  const double w=half_width>0 ? half_width : width_;
  if (!std::isfinite(w) || w<=0 || !std::isfinite(start.x) ||
      !std::isfinite(start.y) || !std::isfinite(end.x) || !std::isfinite(end.y))
    throw std::invalid_argument("Invalid route geometry");
  start_=start; end_=end; leg_width_=w; path_.clear(); active_=true;
}
namespace {
double segment_distance(Pose p, Pose a, Pose b) {
  const auto dx=b.x-a.x, dy=b.y-a.y, length2=dx*dx+dy*dy;
  const auto t=length2>1e-12 ? std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/length2,0.0,1.0) : 0.0;
  return std::hypot(p.x-a.x-t*dx,p.y-a.y-t*dy);
}
}
void RouteGuard::authorize_path(const std::vector<Pose>& path, double half_width) {
  if (path.empty() || !std::isfinite(half_width) || half_width<=0)
    throw std::invalid_argument("Invalid path corridor");
  for (auto p:path) if (!std::isfinite(p.x) || !std::isfinite(p.y)) throw std::invalid_argument("Invalid path corridor");
  path_=path; start_=path.front(); end_=path.back(); leg_width_=half_width; active_=true;
}
bool RouteGuard::contains(Pose p) const {
  if (!active_ || !std::isfinite(p.x) || !std::isfinite(p.y)) return false;
  if (!path_.empty()) {
    if (path_.size()==1) return std::hypot(p.x-path_[0].x,p.y-path_[0].y)<=leg_width_;
    for (std::size_t i=1;i<path_.size();++i) if (segment_distance(p,path_[i-1],path_[i])<=leg_width_) return true;
    return false;
  }
  const auto dx=end_.x-start_.x, dy=end_.y-start_.y, length2=dx*dx+dy*dy;
  const auto t=length2>1e-12 ? std::clamp(((p.x-start_.x)*dx+(p.y-start_.y)*dy)/length2,0.0,1.0) : 0.0;
  return std::hypot(p.x-start_.x-t*dx,p.y-start_.y-t*dy)<=leg_width_;
}
double RouteGuard::distance(Pose p) const {
  if (!active_) return std::numeric_limits<double>::infinity();
  if (path_.empty()) return segment_distance(p,start_,end_);
  if (path_.size()==1) return std::hypot(p.x-path_[0].x,p.y-path_[0].y);
  double best=std::numeric_limits<double>::infinity();
  for (std::size_t i=1;i<path_.size();++i) best=std::min(best,segment_distance(p,path_[i-1],path_[i]));
  return best;
}
bool RouteGuard::accepts(const std::vector<Pose>& path) const {
  if (path.empty()) return false;
  for (auto p:path) if (!contains(p)) return false;
  // The capsule is convex, so the straight segments joining accepted points stay inside it.
  return true;
}
}
