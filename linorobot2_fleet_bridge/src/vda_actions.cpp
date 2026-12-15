#include "linorobot2_fleet_bridge/vda_actions.hpp"
#include "linorobot2_fleet_bridge/node_actions.hpp"
#include <stdexcept>
#include <cmath>
#include <limits>
#include <algorithm>
namespace fleet {
OrderBook::OrderBook(Journal& journal):journal_(journal) {
  if(auto saved=journal_.get("execution")) {
    const auto j=Json::parse(*saved);
    order=j.at("order"); index=j.at("index"); actions=j.at("actions");
    last_message=j.value("lastMessage",order);
    last_node=j.at("lastNodeId"); last_sequence=j.at("lastNodeSequenceId");
    // Journals from before positions were stored: unknown -> never re-reported.
    if(j.contains("lastNodePose") && j.at("lastNodePose").is_array()) {
      const auto& p=j.at("lastNodePose");
      last_node_pose={p.at(0).get<double>(),p.at(1).get<double>(),0};last_node_pose_known=true;
    }
    blocked=!order.empty();
    for(auto& action:actions) if(action.at("actionStatus")=="RUNNING" || action.at("actionStatus")=="WAITING") {
      action["actionStatus"]="FAILED";action["resultDescription"]="Process restarted; execution outcome uncertain";
      journal_.put("action:"+action.at("actionId").get<std::string>(),action.dump());
    }
  }
  // Even previously-idle restarts need local reconciliation before motion.
  paused=true;blocked=true;
  persist();
}
void OrderBook::accept(const Json& incoming,const std::string& map_id) {
  auto fail=[](const std::string& why){throw std::invalid_argument(why);};
  auto sequence=[](const Json& value)->unsigned {
    if(!value.is_number_integer() || (!value.is_number_unsigned() && value.get<long long>()<0) ||
       value.get<std::uint64_t>()>std::numeric_limits<unsigned>::max()) throw std::invalid_argument("Invalid uint32 sequence");
    return value.get<unsigned>();
  };
  if(blocked) fail("Restart/failure requires local reconciliation");
  if(!incoming.contains("orderId") || !incoming["orderId"].is_string() || incoming["orderId"].get<std::string>().empty() ||
      !incoming.contains("orderUpdateId") || !incoming["orderUpdateId"].is_number_integer() || incoming["orderUpdateId"].get<long long>()<0) fail("Invalid order identity");
  const std::string id=incoming.at("orderId");
  if(id.size()>128) fail("Order ID too long");
  sequence(incoming.at("orderUpdateId"));
  if(journal_.get("cancelled:"+id)) fail("Cancelled order cannot be replayed");
  if(journal_.get("completed:"+id) && (order.empty() || order.at("orderId")!=id))
    fail("Previously completed order cannot be replayed after a different order");
  const auto& nodes=incoming.at("nodes"); const auto& edges=incoming.at("edges");
  if(!nodes.is_array() || nodes.empty() || nodes.size()>100 || !edges.is_array() || edges.size()+1!=nodes.size()) fail("Invalid graph size");
  if(sequence(nodes.front().at("sequenceId"))%2) fail("Node sequence must be even");
  bool horizon=false;
  for(std::size_t i=0;i<nodes.size();++i) {
    const auto& node=nodes[i]; const auto& pos=node.at("nodePosition");
    if(node.at("nodeId").get<std::string>().empty() || node.at("nodeId").get<std::string>().size()>128) fail("Invalid node ID");
    if(sequence(node.at("sequenceId"))!=sequence(nodes.front().at("sequenceId"))+2*i) fail("Nonconsecutive sequence");
    validate_node_actions(node.value("actions",Json::array()));
    for(const auto& a:node.value("actions",Json::array())) if(a.at("actionType")=="parkUnderCart") {
      // The cart centre is reached by docking, which needs a lead-in edge and the entry heading.
      if(i==0 || i+1!=nodes.size()) fail("parkUnderCart is only allowed on the order's last node (not the first)");
      if(!pos.contains("theta")) fail("parkUnderCart node needs theta (the entry heading)");
    }
    if(pos.at("mapId")!=map_id) fail("Wrong map");
    for(const auto* axis:{"x","y"}) if(!std::isfinite(pos.at(axis).get<double>())) fail("Nonfinite position");
    if(pos.contains("theta") && !std::isfinite(pos.at("theta").get<double>())) fail("Nonfinite heading");
    const bool released=node.at("released");
    if(horizon && released) fail("Released base after horizon");
    horizon=horizon || !released;
    if(i) {
      const auto& e=edges[i-1];
      if(e.at("edgeId").get<std::string>().empty() || e.at("edgeId").get<std::string>().size()>128) fail("Invalid edge ID");
      if(sequence(e.at("sequenceId"))!=sequence(node.at("sequenceId"))-1 ||
         e.at("startNodeId")!=nodes[i-1].at("nodeId") || e.at("endNodeId")!=node.at("nodeId") ||
         e.at("released").get<bool>()!=released) fail("Invalid edge connectivity/release");
      if(e.contains("trajectory") || !e.value("actions",Json::array()).empty() ||
         e.contains("orientation") || e.contains("direction") || e.contains("rotationDirection")) fail("Only straight unconstrained edges supported");
    }
  }
  if(!nodes.front().at("released").get<bool>()) fail("First node is not released");
  if(!order.empty() && order.at("orderId")==id) {
    const auto update=incoming.at("orderUpdateId").get<unsigned>();
    const auto current=order.at("orderUpdateId").get<unsigned>();
    if(update<current) fail("Outdated order update");
    if(update==current) {
      Json a=last_message,b=incoming; a.erase("headerId"); a.erase("timestamp"); b.erase("headerId"); b.erase("timestamp");
      if(a!=b) fail("Same update ID with different content");
      return;
    }
    const auto& previous=order.at("nodes");
    std::size_t last_released=0;
    for(std::size_t i=0;i<previous.size() && previous[i].at("released").get<bool>();++i) last_released=i;
    if(nodes.front().at("sequenceId")!=previous[last_released].at("sequenceId") ||
       nodes.front().at("nodeId")!=previous[last_released].at("nodeId") ||
       nodes.front().at("nodePosition")!=previous[last_released].at("nodePosition"))
      fail("Order update must stitch at the previous decision point");
    Json merged=incoming;
    merged["nodes"]=Json::array(); merged["edges"]=Json::array();
    for(std::size_t i=0;i<last_released;++i) merged["nodes"].push_back(previous[i]);
    for(const auto& n:nodes) merged["nodes"].push_back(n);
    const auto decision=previous[last_released].at("sequenceId").get<unsigned>();
    for(const auto& e:order.at("edges")) if(e.at("sequenceId").get<unsigned>()<decision) merged["edges"].push_back(e);
    for(const auto& e:edges) merged["edges"].push_back(e);
    order=merged;
  } else {
    if(!order.empty() && index<order.at("nodes").size()) fail("Active order must be cancelled first");
    if(nodes.front().at("sequenceId")!=0) fail("New order must start at sequence zero");
    if(!pending_node_actions().empty()) fail("Station actions of the previous order are still running");
    // Instant actions have their own lifetime; a new order must not erase a pending pause/cancel.
    // openTCS reuses destination action IDs across orders (Order_destination_action_<routeIndex>),
    // and a later update may add a node action with the ID of a finished one: forget the
    // previous order's node action results, and any with an ID of the new message.
    auto forget=[&](const Json& graph){
      for(const auto& node:graph) for(const auto& a:node.value("actions",Json::array()))
        actions.erase(std::remove_if(actions.begin(),actions.end(),[&](const Json& s){return s.at("actionId")==a.at("actionId");}),actions.end());
    };
    if(!order.empty()) forget(order.at("nodes"));
    forget(nodes);
    order=incoming; index=0;
  }
  // Every node action is reported as WAITING until the robot reaches its node.
  for(const auto& node:nodes) for(const auto& a:node.value("actions",Json::array()))
    if(std::none_of(actions.begin(),actions.end(),[&](const Json& s){return s.at("actionId")==a.at("actionId");}))
      actions.push_back({{"actionId",a.at("actionId")},{"actionType",a.at("actionType")},{"actionStatus","WAITING"},{"resultDescription",""}});
  last_message=incoming; persist();
}
Json OrderBook::pending_node_actions() const {
  // Actions of the node the robot reached last; motion waits until all are FINISHED/FAILED.
  Json pending=Json::array();
  if(order.empty() || index==0) return pending;
  for(const auto& a:order.at("nodes")[index-1].value("actions",Json::array()))
    for(const auto& s:actions) if(s.at("actionId")==a.at("actionId") && !terminal_status(s.at("actionStatus"))) {
      Json item=a;item["actionStatus"]=s.at("actionStatus");pending.push_back(item);
    }
  return pending;
}
Json OrderBook::next() const {
  if(order.empty() || index>=order.at("nodes").size() || !order.at("nodes")[index].at("released").get<bool>()) return nullptr;
  return order.at("nodes")[index];
}
void OrderBook::complete() {
  const auto node=next();
  if(node.is_null()) throw std::logic_error("No released node");
  const auto& p=node.at("nodePosition");
  set_last_node(node.at("nodeId"),node.at("sequenceId"),{p.at("x").get<double>(),p.at("y").get<double>(),0});
  ++index;
  if(index==order.at("nodes").size()) journal_.put("completed:"+order.at("orderId").get<std::string>(),"true");
  persist();
}
void OrderBook::cancel() {
  if(!order.empty()) journal_.put("cancelled:"+order.at("orderId").get<std::string>(),"true");
  order=Json::object(); index=0; blocked=false; persist();
}
void OrderBook::set_last_node(const std::string& id,unsigned sequence,Pose pose) {
  last_node=id;last_sequence=sequence;last_node_pose=pose;last_node_pose_known=true;
}
bool OrderBook::active() const {
  return !order.empty() && index<order.at("nodes").size();
}
void OrderBook::persist() { journal_.put("execution",snapshot().dump()); }
Json OrderBook::snapshot() const {
  return {{"order",order},{"lastMessage",last_message},{"index",index},{"actions",actions},{"lastNodeId",last_node},
    {"lastNodeSequenceId",last_sequence},{"paused",paused},
    {"lastNodePose",last_node_pose_known?Json::array({last_node_pose.x,last_node_pose.y}):Json()}};
}
}
