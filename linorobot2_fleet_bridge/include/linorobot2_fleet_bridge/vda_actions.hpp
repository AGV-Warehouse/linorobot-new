#pragma once
#include <nlohmann/json.hpp>
#include "linorobot2_fleet_bridge/execution_journal.hpp"
#include "linorobot2_fleet_bridge/route_guard.hpp"
namespace fleet {
using Json=nlohmann::json;
// Deliberately narrow VDA 2.0 profile: straight edges; node actions limited to node_actions.hpp.
// Validation and durable execution ownership live here, not in a demo Adapter.
class OrderBook {
public:
  explicit OrderBook(Journal& journal);
  void accept(const Json& order,const std::string& map_id);
  Json next() const;
  void complete();
  void cancel();
  void persist();
  Json snapshot() const;
  // Node actions of the last reached node that are not FINISHED/FAILED yet.
  Json pending_node_actions() const;
  Json actions=Json::array();
  Json order=Json::object();
  Json last_message=Json::object();
  std::size_t index=0;
  std::string last_node;
  unsigned last_sequence=0;
  // Where last_node is (from the order's nodePosition or initPosition), so the
  // state only reports it while the robot is actually there (reported_last_node).
  Pose last_node_pose{};
  bool last_node_pose_known=false;
  void set_last_node(const std::string& id,unsigned sequence,Pose pose);
  bool active() const;  // an order with nodes still to reach
  bool paused=true, blocked=false;
private:
  Journal& journal_;
};
}
