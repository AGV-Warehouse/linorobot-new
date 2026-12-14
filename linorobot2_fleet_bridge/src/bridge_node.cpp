#include "linorobot2_fleet_bridge/bridge_node.hpp"
#include "linorobot2_fleet_bridge/vda_state.hpp"
#include "linorobot2_fleet_bridge/vda_instant_actions.hpp"
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <regex>
#include <mqtt/async_client.h>
#include <vda5050_core/types/instant_actions.hpp>
namespace fleet {
namespace vt=vda5050_core::types;
namespace {
std::string environment(const char* name) {const auto* v=std::getenv(name);return v?v:"";}
std::string fault_category(const std::string& code) {
  if(code.rfind("MQTT",0)==0) return "transport";
  if(code.rfind("NAV",0)==0 || code=="ACTION_TIMEOUT") return "execution";
  if(code=="ORDER_REJECTED" || code=="ACTION_REJECTED" || code=="INGRESS_OVERFLOW" ||
     code=="PAYLOAD_TOO_LARGE" || code=="RETAINED_COMMAND_REJECTED" || code=="INVALID_MESSAGE") return "protocol";
  return "safety";
}
Pose node_pose(const Json& node) {const auto& p=node.at("nodePosition");return {p.at("x"),p.at("y"),p.value("theta",0.0)};}
}
BridgeNode::BridgeNode():Node("linorobot2_fleet_bridge"),tf_(get_clock()),listener_(tf_, this, false) {
  commissioned_=declare_parameter("commissioned",false);
  map_=declare_parameter("map_id",std::string("map"));
  serial_=declare_parameter("serial_number",std::string("AGV-01"));
  manufacturer_=declare_parameter("manufacturer",std::string("AGVWarehouse"));
  const std::regex topic_identity("[A-Za-z0-9_-]{1,64}");
  if(!std::regex_match(serial_,topic_identity) || !std::regex_match(manufacturer_,topic_identity))
    throw std::invalid_argument("Invalid MQTT manufacturer/serial identity");
  physical_height_=declare_parameter("physical_height_m",-1.0);
  max_age_=declare_parameter("sensor_max_age_s",2.0);
  tolerance_=declare_parameter("arrival_tolerance_m",0.12);
  max_speed_=declare_parameter("max_speed",0.05); max_turn_=declare_parameter("max_turn",0.25);
  max_acceleration_=declare_parameter("max_acceleration",0.05);
  max_deceleration_=declare_parameter("max_deceleration",0.1);
  initial_pose_covariance_xy_=declare_parameter("initial_pose_covariance_xy",0.25);
  initial_pose_covariance_yaw_=declare_parameter("initial_pose_covariance_yaw",0.0685);
  navigation_timeout_=declare_parameter("navigation_timeout_s",120.0);
  charging_timeout_=declare_parameter("charging_timeout_s",30.0);
  if(!std::isfinite(charging_timeout_) || charging_timeout_<=0) throw std::invalid_argument("Invalid charging timeout");
  const auto width=declare_parameter("centre_corridor_half_width",0.15);
  rejoin_radius_=declare_parameter("rejoin_radius_m",0.6);
  rejoin_corridor_=declare_parameter("rejoin_corridor_half_width_m",0.3);
  park_enable_=declare_parameter("park_enable",true);
  park_.detect=declare_parameter("park_detect_m",0.15);
  park_.min_gap=declare_parameter("park_min_gap_m",0.05);
  park_.min_gap_back=declare_parameter("park_min_gap_back_m",0.10);
  park_.unpark_min=declare_parameter("park_unpark_min_m",0.30);
  park_creep_speed_=declare_parameter("park_creep_speed",0.03);
  if(!std::isfinite(park_.detect+park_.min_gap+park_.min_gap_back+park_creep_speed_) || park_.min_gap<0.02 ||
     park_.min_gap_back<0.02 || park_.detect<park_.min_gap || park_creep_speed_<=0 || park_creep_speed_>0.05)
    throw std::invalid_argument("Invalid parking parameters");
  if(!std::isfinite(max_age_+tolerance_+width+max_speed_+max_turn_+navigation_timeout_+max_acceleration_+max_deceleration_+
                    initial_pose_covariance_xy_+initial_pose_covariance_yaw_) ||
     max_age_<=0 || tolerance_<=0 || width<=tolerance_ || max_speed_<=0 || max_turn_<=0 || navigation_timeout_<=0 ||
     max_acceleration_<=0 || max_deceleration_<=0 || initial_pose_covariance_xy_<=0 || initial_pose_covariance_yaw_<=0 ||
     !std::isfinite(rejoin_radius_+rejoin_corridor_) || rejoin_radius_<tolerance_ || rejoin_corridor_<=tolerance_)
    throw std::invalid_argument("Invalid motion/sensor limits");
  auto path=declare_parameter("journal_path",std::string(""));
  if(path.empty()) path=environment("HOME")+"/.ros/linorobot2_fleet/"+serial_+"/execution.sqlite";
  journal_=std::make_unique<Journal>(path); book_=std::make_unique<OrderBook>(*journal_);
  guard_=std::make_unique<RouteGuard>(width); nav_=std::make_unique<Nav2Executor>(*this,*guard_);
  output_=create_publisher<geometry_msgs::msg::Twist>("fleet/cmd_vel_authorized",10);
  nomotion_update_=create_client<std_srvs::srv::Empty>("request_nomotion_update");
  initial_pose_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose",10);
  auto qos=rclcpp::SensorDataQoS();
  localization_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("amcl_pose",qos,
    [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg){
      if(localize_action_.is_null() || msg->header.frame_id!="map") return;
      const auto stamp=rclcpp::Time(msg->header.stamp);
      const double age=(now()-stamp).seconds();
      if(age<0 || age>max_age_) return;
      const auto& p=msg->pose.pose;
      localization_confirmation_.observe(stamp.nanoseconds(),{p.position.x,p.position.y,
        quaternion_yaw(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w)},msg->pose.covariance[0],msg->pose.covariance[7],
        msg->pose.covariance[35],tolerance_);
    });
  odom_sub_=create_subscription<nav_msgs::msg::Odometry>("odom",qos,[this](nav_msgs::msg::Odometry::ConstSharedPtr msg){
    const auto age=(now()-rclcpp::Time(msg->header.stamp)).seconds();
    if(age < -0.5 || age>max_age_) return;
    robot_.vx=msg->twist.twist.linear.x;robot_.wz=msg->twist.twist.angular.z;robot_.velocity_at=RobotState::Clock::now();});
  battery_sub_=create_subscription<sensor_msgs::msg::BatteryState>("battery_state",qos,[this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg){
    const auto age=(now()-rclcpp::Time(msg->header.stamp)).seconds();
    if(age < -0.5 || age>max_age_) return;
    if(msg->present && std::isfinite(msg->percentage) && msg->percentage>=0 && msg->percentage<=1) {
      robot_.battery=100*msg->percentage; robot_.battery_at=RobotState::Clock::now();
      robot_.charging=msg->power_supply_status==sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
    } else robot_.battery.reset();
  });
  safety_sub_=create_subscription<std_msgs::msg::String>("fleet/safety_state",qos,[this](std_msgs::msg::String::ConstSharedPtr msg){
    try {
      const auto state=Json::parse(msg->data);
      const auto stop=state.at("eStop").get<std::string>();
      if(stop!="NONE" && stop!="AUTOACK" && stop!="MANUAL" && stop!="REMOTE") throw std::invalid_argument("Invalid eStop");
      robot_.field_violation=state.at("fieldViolation").get<bool>();robot_.e_stop=stop;
      robot_.safety_ok=stop=="NONE" && !robot_.field_violation;
      robot_.safety_at=RobotState::Clock::now();
    } catch(const std::exception&) {robot_.safety_ok=false;robot_.e_stop.clear();}
  });
  velocity_sub_=create_subscription<geometry_msgs::msg::Twist>("fleet/cmd_vel_requested",10,[this](geometry_msgs::msg::Twist::ConstSharedPtr msg){
    if(!creep_active_) publish_gated(*msg);  // while parking, the creep drives (Nav2 idle)
  });
  map_sub_=create_subscription<nav_msgs::msg::OccupancyGrid>("map",
    rclcpp::QoS(1).transient_local().reliable(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){
      Grid g;g.width=m->info.width;g.height=m->info.height;g.res=m->info.resolution;
      g.ox=m->info.origin.position.x;g.oy=m->info.origin.position.y;g.data.assign(m->data.begin(),m->data.end());
      map_grid_=std::move(g);
    });
  reconcile_=create_service<std_srvs::srv::Trigger>("fleet/reconcile",[this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
    response->success=commissioned_ && connected_ && transport_->connected() && localize_action_.is_null() &&
      robot_.ready(max_age_) && robot_.stopped() && !motion_busy();
    if(response->success) {
      creep_active_=creep_arrived_=creep_leaving_=unparked_ready_=false;unpark_order_id_.clear();
      const auto pending=book_->actions;
      fail_node_actions("Locally reconciled");
      for(const auto& a:pending) if(a.at("actionStatus")=="RUNNING") action_state(a.at("actionId"),a.at("actionType"),"FAILED","Locally reconciled");
      book_->cancel();book_->paused=false;explicit_pause_=false;book_->persist();error_.clear();log_event("audit","LOCAL_RECONCILED");}
    response->message=response->success?"Old order discarded locally; ready for a fresh order":"Commissioning, fresh sensors and stationary robot required";
  });
  charging_request_=create_publisher<std_msgs::msg::Bool>("fleet/charging_request",rclcpp::QoS(1).transient_local());
  operator_confirm_=create_service<std_srvs::srv::Trigger>("fleet/operator_confirm",[this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
    response->message=confirm_operator("");response->success=response->message.empty();
    if(response->success) response->message="Station action confirmed";
  });
  const auto broker=declare_parameter("mqtt_broker",std::string("ssl://localhost:8883"));
  transport_=std::make_shared<MqttTransport>(broker,"fleet-"+serial_);
  protocol_=vda5050_core::execution::ProtocolAdapter::make(transport_,"uagv","2.0.0",manufacturer_,serial_);
  vt::Connection will{};will.connection_state=vt::ConnectionState::CONNECTIONBROKEN;protocol_->set_will(will,1,true);
  transport_->set_connected_callback([this](auto){enqueue([this]{connected_=true;online_=false;log_event("transport","MQTT_CONNECTED");});});
  transport_->set_connection_lost_callback([this](auto){enqueue([this]{connected_=false;online_=false;stop_fault("MQTT_DISCONNECTED");});});
  transport_->set_fault_callback([this](auto code){enqueue([this,code]{stop_fault(code);});});
  // Validate with the pinned VDA types, but retain raw optional fields for profile rejection.
  const auto prefix="uagv/v2/"+manufacturer_+"/"+serial_+"/";
  transport_->subscribe(prefix+"order",[this](auto,auto payload){enqueue([this,payload]{
    Json raw;
    try{raw=Json::parse(payload);(void)raw.get<vt::Order>();receive_order(raw);}
    catch(const std::exception& e){log_rejection("ORDER_REJECTED",raw,e.what());stop_fault("ORDER_REJECTED",e.what());}});},0);
  transport_->subscribe(prefix+"instantActions",[this](auto,auto payload){enqueue([this,payload]{
    Json raw;
    try{raw=Json::parse(payload);validate_instant_actions(raw);receive_actions(raw);}
    catch(const std::exception& e){log_rejection("ACTION_REJECTED",raw,e.what());stop_fault("ACTION_REJECTED",e.what());}});},0);
  protocol_->connect(); connected_=protocol_->connected();
  timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{tick();});
  log_event("system","BRIDGE_STARTED",{{"profile","linorobot-straight/1.0"},{"commissioned",commissioned_}});
}
BridgeNode::~BridgeNode() {transport_->stop_callbacks();nav_->cancel();output_->publish(geometry_msgs::msg::Twist());
  transport_->set_connected_callback({});transport_->set_connection_lost_callback({});
  try{connection(false);protocol_->unsubscribe_all();protocol_->disconnect();}catch(...){} }
void BridgeNode::enqueue(std::function<void()> f) {std::lock_guard<std::mutex> lock(mutex_);
  if(callbacks_.size()<32) callbacks_.push_back(std::move(f));else callback_overflow_=true;}
void BridgeNode::log_event(const std::string& category,const std::string& code,const Json& fields) {
  Json value={{"component","fleet-bridge"},{"category",category},{"code",code},{"robotId",serial_},
    {"timestampUnixNs",now().nanoseconds()},{"orderId",book_->order.value("orderId",std::string(""))},{"fields",fields}};
  RCLCPP_INFO(get_logger(),"%s",value.dump().c_str());
}
void BridgeNode::log_rejection(const std::string& code,const Json& raw,const std::string& reason) {
  const auto id=raw.is_object()?raw.value("orderId",raw.value("headerId",Json()).dump()):std::string("unparsed");
  const auto update=raw.is_object()&&raw.contains("orderUpdateId")?raw.at("orderUpdateId").dump():std::string("");
  const auto key=code+"|"+id+"|"+update+"|"+reason;
  const auto t=now();
  if(key==last_reject_key_ && (t-last_reject_log_).seconds()<30.0) {++reject_repeats_;return;}
  log_event("protocol",code+"_REASON",{{"reason",reason},{"rejectedOrderId",id},{"orderUpdateId",update},
                                      {"repeatsSinceLastLog",reject_repeats_}});
  last_reject_key_=key;last_reject_log_=t;reject_repeats_=0;
}
std::string BridgeNode::not_ready_reason() const {
  std::vector<std::string> why;
  auto age=[](auto at){return std::chrono::duration<double>(RobotState::Clock::now()-at).count();};
  if(!commissioned_) why.push_back("not commissioned (commissioned: false)");
  if(!connected_) why.push_back("MQTT not connected");
  if(!localize_action_.is_null()) why.push_back("initPosition still running");
  if(!robot_.localized) why.push_back("no fresh map->base_footprint TF (stale odom->base_footprint or AMCL map->odom)");
  else if(age(robot_.pose_at)>max_age_) why.push_back("map->base_footprint TF stale");
  if(!robot_.battery) why.push_back("no valid battery_state");
  else if(age(robot_.battery_at)>max_age_) why.push_back("battery_state stale");
  if(robot_.e_stop.empty()) why.push_back("no valid fleet/safety_state");
  else if(!robot_.safety_ok) why.push_back("safety not OK (eStop "+robot_.e_stop+(robot_.field_violation?", field violation)":")"));
  else if(age(robot_.safety_at)>max_age_) why.push_back("fleet/safety_state stale");
  if(age(robot_.velocity_at)>max_age_) why.push_back("odom stale");
  std::string out;for(const auto& w:why) out+=(out.empty()?"":"; ")+w;
  return out.empty()?"ready":out;
}
void BridgeNode::stop_fault(const std::string& code,const std::string& detail) {
  output_->publish(geometry_msgs::msg::Twist());if(nav_->busy()) nav_->cancel();
  creep_active_=creep_arrived_=creep_leaving_=false;
  const bool changed=!book_->blocked || error_.empty();
  book_->blocked=true;book_->paused=true;
  // Preserve the first fault until reconciliation; avoid cascaded fault log storms.
  // Same latched code again (e.g. the server resending a rejected order):
  // keep the latch, but report the LATEST reason to the server.
  if(!changed && code==error_ && !detail.empty()) {error_detail_=detail;error_detail_for_=code;}
  if(changed) {error_=code;error_detail_=detail;error_detail_for_=code;logged_fault_=code;book_->persist();
    log_event(fault_category(code),code,detail.empty()?Json::object():Json{{"reason",detail}});}
}
void BridgeNode::connection(bool on) {
  vt::Connection c{};c.connection_state=on?vt::ConnectionState::ONLINE:vt::ConnectionState::OFFLINE;
  protocol_->publish(c,1,true);online_=on;
}
void BridgeNode::receive_order(const Json& order) {
  if(order.at("manufacturer")!=manufacturer_ || order.at("serialNumber")!=serial_ || order.at("version")!="2.0.0")
    throw std::invalid_argument("Order identity/version mismatch");
  if(!commissioned_ || !connected_ || !localize_action_.is_null() || !robot_.ready(max_age_))
    throw std::invalid_argument("Robot not commissioned/ready: "+not_ready_reason());
  if(std::any_of(book_->actions.begin(),book_->actions.end(),[](const auto& a){return a.at("actionType")=="cancelOrder" && a.at("actionStatus")=="RUNNING";}))
    throw std::invalid_argument("Cancellation must complete before a new order/update");
  if(order.at("nodes").empty()) throw std::invalid_argument("Empty order");
  for(const auto& node:order.at("nodes")) {
    const auto& position=node.at("nodePosition");
    for(const auto* field:{"allowedDeviationXY","allowedDeviationTheta"}) if(position.contains(field)) {
      const double value=position.at(field).get<double>();
      if(!std::isfinite(value) || value<(std::string(field)=="allowedDeviationXY"?tolerance_:0.15))
        throw std::invalid_argument("Node tolerance tighter than commissioned profile");
    }
  }
  for(const auto& edge:order.at("edges")) {
    for(const auto* key:{"maxSpeed","maxRotationSpeed"}) if(edge.contains(key) &&
      (!edge.at(key).is_number() || !std::isfinite(edge.at(key).get<double>()) || edge.at(key).get<double>()<=0))
      throw std::invalid_argument("Invalid edge speed limit");
    if(edge.contains("minHeight") || edge.contains("maxHeight"))
      throw std::invalid_argument("Height-constrained edges unsupported by this profile");
  }
  if(book_->order.empty()) {
    const auto start=node_pose(order.at("nodes").front());
    const double off=std::hypot(start.x-robot_.pose.x,start.y-robot_.pose.y);
    if(start_decision(off,tolerance_,rejoin_radius_)==StartDecision::Reject) {
      char msg[256];
      std::snprintf(msg,sizeof msg,"First node %s at (%.3f, %.3f) is %.3f m from the robot at (%.3f, %.3f); "
        "limit rejoin_radius_m %.3f",order.at("nodes").front().value("nodeId",std::string("?")).c_str(),
        start.x,start.y,off,robot_.pose.x,robot_.pose.y,rejoin_radius_);
      throw std::invalid_argument(msg);
    }
  }
  const bool fresh=book_->order.empty();
  book_->accept(order,map_);error_.clear();log_event("execution","ORDER_ACCEPTED",{{"orderUpdateId",order.at("orderUpdateId")}});
  if(fresh) {
    const auto start=node_pose(order.at("nodes").front());
    const double off=std::hypot(start.x-robot_.pose.x,start.y-robot_.pose.y);
    if(start_decision(off,tolerance_,rejoin_radius_)==StartDecision::Rejoin)
      log_event("execution","ORDER_REJOIN",{{"nodeId",order.at("nodes").front().value("nodeId",std::string(""))},{"distance",off}});
  }
}
void BridgeNode::action_state(const std::string& id,const std::string& type,const std::string& status,const std::string& reason,bool deadline) {
  if(status=="RUNNING" && deadline) action_deadlines_[id]=RobotState::Clock::now()+std::chrono::seconds(10);
  else action_deadlines_.erase(id);
  Json value={{"actionId",id},{"actionType",type},{"actionStatus",status},{"resultDescription",reason}};
  bool found=false;
  for(auto& action:book_->actions) if(action.at("actionId")==id) {action=value;found=true;break;}
  if(!found) book_->actions.push_back(value);
  if(book_->actions.size()>100) book_->actions.erase(book_->actions.begin());
  journal_->put("action:"+id,value.dump());book_->persist();
  log_event("execution","ACTION_STATE",{{"actionId",id},{"actionType",type},{"status",status}});
}
void BridgeNode::receive_actions(const Json& message) {
  if(message.at("manufacturer")!=manufacturer_ || message.at("serialNumber")!=serial_ || message.at("version")!="2.0.0")
    throw std::invalid_argument("Action identity/version mismatch");
  if(!message.at("actions").is_array() || message.at("actions").size()>100) throw std::invalid_argument("Action count exceeded");
  for(const auto& action:message.at("actions")) {
    const auto id=action.at("actionId").get<std::string>(), type=action.at("actionType").get<std::string>();
    if(id.empty() || id.size()>128 || type.size()>64) throw std::invalid_argument("Invalid action identity");
    const auto exists=std::find_if(book_->actions.begin(),book_->actions.end(),[&](const auto& a){return a.at("actionId")==id;});
    if(exists==book_->actions.end() && book_->actions.size()>=100) {
      const auto terminal=std::find_if(book_->actions.begin(),book_->actions.end(),[](const auto& a){return a.at("actionStatus")=="FINISHED" || a.at("actionStatus")=="FAILED";});
      if(terminal==book_->actions.end()) throw std::invalid_argument("Pending action capacity exceeded");
      book_->actions.erase(terminal);
    }
    if(auto saved=journal_->get("action:"+id)) {
      if(auto original=journal_->get("actionRequest:"+id); original && *original!=action.dump())
        throw std::invalid_argument("Action ID reused with different content");
      auto previous=Json::parse(*saved);
      if(previous.at("actionType")!=type) throw std::invalid_argument("Action ID reused with different type");
      if(previous.at("actionStatus")=="RUNNING" && !action_deadlines_.count(id)) {
        action_state(id,type,"FAILED","Process interrupted; inspect and reconcile before new intent");continue;
      }
      // Persistent terminal result or pending record; never execute it twice.
      bool found=false;for(auto& a:book_->actions) if(a.at("actionId")==id){a=previous;found=true;}
      if(!found) {book_->actions.push_back(previous);}
      continue;
    }
    journal_->put("actionRequest:"+id,action.dump());
    action_state(id,type,"RUNNING");
    try {
    if(type=="stateRequest") {action_state(id,type,"FINISHED");}
    else if(type=="factsheetRequest") {
      if(!std::isfinite(physical_height_) || physical_height_<=0) {
        action_state(id,type,"FAILED","Set measured physical_height_m before factsheet commissioning");continue;
      }
      vt::Factsheet facts{};
      facts.type_specification.series_name="linorobot2 straight-route profile";
      facts.type_specification.agv_kinematic=vt::AGVKinematic::DIFF;
      facts.type_specification.agv_class=vt::AGVClass::CARRIER;
      facts.type_specification.max_load_mass=0;
      facts.type_specification.localization_types={"NATURAL"};
      facts.type_specification.navigation_types={"AUTONOMOUS"};
      facts.physical_parameters.speed_max=max_speed_;
      facts.physical_parameters.angular_speed_max=max_turn_;
      facts.physical_parameters.acceleration_max=max_acceleration_;facts.physical_parameters.deceleration_max=max_deceleration_;
      facts.physical_parameters.width=0.55;facts.physical_parameters.length=0.55;
      facts.physical_parameters.height_min=physical_height_;facts.physical_parameters.height_max=physical_height_;
      facts.protocol_limits.max_array_lens.order_nodes=100;facts.protocol_limits.max_array_lens.order_edges=99;
      protocol_->publish(facts,0);action_state(id,type,"FINISHED");
    }
    else if(type=="startPause" || type=="cancelOrder") {
      if(type=="cancelOrder") {fail_node_actions("Order cancelled");creep_active_=creep_arrived_=creep_leaving_=unparked_ready_=false;}
      else explicit_pause_=true;
      book_->paused=true;nav_->cancel();book_->persist();
      // tick waits for real odometry to confirm stationary before FINISHED.
    } else if(type=="stopPause") {
      const bool pending_stop=std::any_of(book_->actions.begin(),book_->actions.end(),[](const auto& a){
        return a.at("actionStatus")=="RUNNING" && (a.at("actionType")=="startPause" || a.at("actionType")=="cancelOrder");});
      if(!commissioned_ || !connected_ || pending_stop || nav_->busy() || !robot_.stopped() ||
         !localize_action_.is_null() || !robot_.ready(max_age_) || book_->blocked) action_state(id,type,"FAILED","Reconciliation/fresh sensors and completed stop required");
      else {book_->paused=false;explicit_pause_=false;book_->persist();action_state(id,type,"FINISHED");}
    } else if(type=="initPosition") {
      if(nav_->busy() || !robot_.stopped() || !localize_action_.is_null() || !book_->next().is_null() ||
         std::chrono::duration<double>(RobotState::Clock::now()-robot_.velocity_at).count()>max_age_)
        {action_state(id,type,"FAILED","Fresh stationary odometry and no pending route required");continue;}
      Json params=Json::object();for(const auto& p:action.at("actionParameters")) {
        const auto key=p.at("key").get<std::string>();if(params.contains(key)) throw std::invalid_argument("Duplicate action parameter");
        params[key]=p.at("value");}
      if(params.at("mapId")!=map_){action_state(id,type,"FAILED","Wrong map");continue;}
      auto number=[](const Json& j){return j.is_string()?std::stod(j.get<std::string>()):j.get<double>();};
      localization_target_={number(params.at("x")),number(params.at("y")),number(params.at("theta"))};
      localization_id_=params.at("lastNodeId").get<std::string>();
      if(localization_id_.empty() || localization_id_.size()>128) throw std::invalid_argument("Invalid lastNodeId");
      if(!std::isfinite(localization_target_.x) || !std::isfinite(localization_target_.y) || !std::isfinite(localization_target_.yaw)) {action_state(id,type,"FAILED","Invalid pose");continue;}
      geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";pose.header.stamp=now();
      pose.pose.pose.position.x=localization_target_.x;pose.pose.pose.position.y=localization_target_.y;
      pose.pose.pose.orientation.z=std::sin(localization_target_.yaw/2);pose.pose.pose.orientation.w=std::cos(localization_target_.yaw/2);
      pose.pose.covariance[0]=initial_pose_covariance_xy_;pose.pose.covariance[7]=initial_pose_covariance_xy_;
      pose.pose.covariance[35]=initial_pose_covariance_yaw_;
      // AMCL can stamp its initial estimate with the scan preceding initialpose.
      // Request subsequent scans without movement; never relax stamp confirmation.
      nomotion_update_->prune_pending_requests();nomotion_pending_=false;
      next_nomotion_update_=RobotState::Clock::now()+std::chrono::milliseconds(200);
      localize_action_=action; localization_deadline_=RobotState::Clock::now()+std::chrono::seconds(10);
      localization_confirmation_.begin(rclcpp::Time(pose.header.stamp).nanoseconds(),localization_target_);initial_pose_->publish(pose);
    } else if(type=="operatorConfirm") {
      // Remote confirmation of a station action (portal -> openTCS -> instant action).
      std::string target;
      for(const auto& p:action.value("actionParameters",Json::array())) if(p.at("key")=="actionId")
        target=p.at("value").is_string()?p.at("value").get<std::string>():p.at("value").dump();
      const auto error=confirm_operator(target);
      action_state(id,type,error.empty()?"FINISHED":"FAILED",error);
    } else if(type=="stopCharging") {
      request_charging(false);  // tick finishes it once the battery stops reporting charging
    } else {action_state(id,type,"FAILED","Action unsupported by commissioned straight-route profile");}
    } catch(const std::exception& e) {action_state(id,type,"FAILED",e.what());}
  }
}
void BridgeNode::tick() {
  std::deque<std::function<void()>> work;
  bool overflow=false;
  {std::lock_guard<std::mutex> lock(mutex_);work.swap(callbacks_);overflow=callback_overflow_;callback_overflow_=false;}
  if(overflow) {work.clear();stop_fault("INGRESS_OVERFLOW");}
  for(auto& f:work) {try{f();}catch(const std::exception&){stop_fault("CALLBACK_FAILED");}}
  if(!connected_ || !transport_->connected()) {connected_=false;stop_fault("MQTT_DISCONNECTED");}
  if(nav_->busy() && RobotState::Clock::now()>navigation_deadline_) stop_fault("NAVIGATION_TIMEOUT");
  try {
    const auto transform=tf_.lookupTransform("map","base_footprint",tf2::TimePointZero);
    const auto tf_age=(now()-rclcpp::Time(transform.header.stamp)).seconds();
    if(tf_age>=-0.5 && tf_age<=max_age_) {
      transform_stamp_=rclcpp::Time(transform.header.stamp).nanoseconds();
      robot_.pose={transform.transform.translation.x,transform.transform.translation.y,
        quaternion_yaw(transform.transform.rotation.x,transform.transform.rotation.y,
          transform.transform.rotation.z,transform.transform.rotation.w)};
      robot_.pose_at=RobotState::Clock::now();robot_.localized=true;
    } else robot_.localized=false;
  }catch(const tf2::TransformException&) {robot_.localized=false;}
  const bool ready=commissioned_ && connected_ && robot_.ready(max_age_) && localize_action_.is_null();
  if(!ready || book_->paused || book_->blocked) {
    // Say WHICH input went stale/unsafe (e.g. odom TF frozen when the base link drops).
    if(motion_busy()) {if(!ready) stop_fault("SENSOR_OR_SAFETY_LOST",not_ready_reason());else if(nav_->busy()) nav_->cancel();}
    output_->publish(geometry_msgs::msg::Twist());
  }
  if(!localize_action_.is_null()) {
    if(nomotion_pending_ && RobotState::Clock::now()>=nomotion_response_deadline_) {
      nomotion_update_->prune_pending_requests();nomotion_pending_=false;
    }
    if(RobotState::Clock::now()<localization_deadline_ &&
       RobotState::Clock::now()>=next_nomotion_update_ && !nomotion_pending_ && nomotion_update_->service_is_ready()) {
      nomotion_pending_=true;
      nomotion_response_deadline_=RobotState::Clock::now()+std::chrono::seconds(1);
      next_nomotion_update_=RobotState::Clock::now()+std::chrono::milliseconds(500);
      nomotion_update_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>(),
        [this](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture){nomotion_pending_=false;});
    }
    const auto a=localize_action_;const auto id=a.at("actionId").get<std::string>();
    const double yaw_error=std::atan2(std::sin(robot_.pose.yaw-localization_target_.yaw),std::cos(robot_.pose.yaw-localization_target_.yaw));
    if(robot_.localized && localization_confirmation_.confirmed(transform_stamp_,now().nanoseconds(),max_age_) &&
       std::hypot(robot_.pose.x-localization_target_.x,robot_.pose.y-localization_target_.y)<=tolerance_ && std::abs(yaw_error)<0.15) {
      book_->set_last_node(localization_id_,book_->last_sequence,localization_target_);book_->persist();
      action_state(id,"initPosition","FINISHED");localize_action_=nullptr;
      nomotion_update_->prune_pending_requests();nomotion_pending_=false;
    } else if(RobotState::Clock::now()>localization_deadline_) {action_state(id,"initPosition","FAILED","Localization confirmation timed out");localize_action_=nullptr;
      nomotion_update_->prune_pending_requests();nomotion_pending_=false;}
  }
  if(robot_.ready(max_age_) && robot_.stopped() && !motion_busy()) {
    const auto actions=book_->actions;
    for(const auto& a:actions) if(a.at("actionStatus")=="RUNNING") {
      const auto type=a.at("actionType").get<std::string>();
      const auto pending=action_deadlines_.find(a.at("actionId").get<std::string>());
      if(pending==action_deadlines_.end() || robot_.velocity_at<=pending->second-std::chrono::seconds(10)) continue;
      if(type=="cancelOrder") {const bool blocked=book_->blocked;book_->cancel();book_->blocked=blocked;
        // Cancel ends the order; it is not a pause. Stay paused only if the
        // server sent startPause (and no stopPause since).
        book_->paused=explicit_pause_;book_->persist();action_state(a.at("actionId"),type,"FINISHED");
        if(!explicit_pause_) log_event("execution","CANCEL_DONE_UNPAUSED");}
      if(type=="startPause") action_state(a.at("actionId"),type,"FINISHED");
    }
  }
  for(const auto& a:book_->actions) if(a.at("actionStatus")=="RUNNING" && a.at("actionType")=="stopCharging" &&
     action_deadlines_.count(a.at("actionId").get<std::string>()) && !robot_.charging) action_state(a.at("actionId"),"stopCharging","FINISHED");
  const auto pending_actions=book_->actions;
  for(const auto& a:pending_actions) if(a.at("actionStatus")=="RUNNING") {
    const std::string id=a.at("actionId");const auto deadline=action_deadlines_.find(id);
    if(deadline!=action_deadlines_.end() && RobotState::Clock::now()>deadline->second) {
      action_state(id,a.at("actionType"),"FAILED","Physical confirmation deadline exceeded");stop_fault("ACTION_TIMEOUT");
    }
  }
  const bool station_busy=run_node_actions();
  if(creep_active_ || creep_arrived_) step_creep();
  if(ready && !book_->paused && !book_->blocked && !motion_busy() && !creep_arrived_ && !station_busy) {
    const auto target=book_->next();
    if(!target.is_null()) {
      auto pose=node_pose(target);
      if(book_->index==0) {
        // First node not reached yet: on it (and stopped) -> reached; within
        // rejoin_radius_ -> approach leg onto it (once per order); else blocked.
        const double off=std::hypot(pose.x-robot_.pose.x,pose.y-robot_.pose.y);
        const auto order_id=book_->order.value("orderId",std::string(""));
        const bool approached=!order_id.empty() && approach_order_id_==order_id;
        if(off<=tolerance_ && robot_.stopped()) book_->complete();
        else if(off<=tolerance_ && approached) {}  // approach arrived: wait until stopped
        else if(!approached && start_decision(off,tolerance_,rejoin_radius_)==StartDecision::Rejoin) {
          if(!maybe_unpark(target)) start_approach(target,off);
        }
        else {book_->blocked=true;error_=approached?"NAVIGATION_FAILED":"START_NODE_POSITION_CHANGED";book_->persist();}
      }
      else {
        const auto& edge=book_->order.at("edges")[book_->index-1];
        edge_speed_=std::min(max_speed_,edge.value("maxSpeed",max_speed_));
        edge_turn_=edge.value("rotationAllowed",true)?std::min(max_turn_,edge.value("maxRotationSpeed",max_turn_)):0.0;
        const auto start=node_pose(book_->order.at("nodes")[book_->index-1]);
        pose=navigation_target(start,pose,target.at("nodePosition").contains("theta"));
        if(maybe_unpark(target)) {}  // first leave the wall the robot is parked at
        else if(unparked_ready_ && book_->index+1<book_->order.at("nodes").size()) {
          // Just left a parking spot: the robot is at that spot's staging pose,
          // off the edge line -> follow the Nav2 plan (corridor around it) to
          // the next node, like a rejoin approach.
          unparked_ready_=false;
          guard_->authorize(robot_.pose,pose,rejoin_corridor_);
          navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(navigation_timeout_*1000));
          const bool heading_required=target.at("nodePosition").contains("theta");
          if(!nav_->start(pose,[this,pose,heading_required](bool ok){
              const double yaw_error=std::atan2(std::sin(pose.yaw-robot_.pose.yaw),std::cos(pose.yaw-robot_.pose.yaw));
              if(ok && robot_.ready(max_age_) && std::hypot(pose.x-robot_.pose.x,pose.y-robot_.pose.y)<=tolerance_ &&
                 (!heading_required || std::abs(yaw_error)<0.15)) book_->complete();
              else {book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_=nav_->failure().empty()?
                      "after leaving the parking spot: arrived off the node":"after leaving the parking spot: "+nav_->failure();
                    error_detail_for_=error_;book_->persist();}
            },rejoin_corridor_,[this](double length){
              navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(
                (navigation_timeout_+length/std::max(edge_speed_,1e-3))*1000));
            })) {guard_->revoke();stop_fault("NAV2_NOT_READY");}
        }
        else if(book_->index+1==book_->order.at("nodes").size() && start_park(target,start,pose)) {unparked_ready_=false;}  // parking handles it
        else {
        // Left a spot and this edge ends the order: plan from here and gate on a
        // corridor around the Nav2 plan, not the straight robot->node line (the
        // controller strays from that line while turning and the gate silently
        // zeroed cmd_vel: "no progress" leaving S4, 2026-12-13).
        double plan_corridor=0;
        if(unparked_ready_) {
          unparked_ready_=false;guard_->authorize(robot_.pose,pose,rejoin_corridor_);plan_corridor=rejoin_corridor_;
        } else
        guard_->authorize(start,pose);
        if(!guard_->contains(robot_.pose)) {book_->blocked=true;error_="OUTSIDE_AUTHORIZED_ROUTE";book_->persist();}
        else {if(charging_requested_) request_charging(false);
        navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(navigation_timeout_*1000));
        const bool heading_required=target.at("nodePosition").contains("theta");
        if(!nav_->start(pose,[this,pose,heading_required](bool ok){
          const double yaw_error=std::atan2(std::sin(pose.yaw-robot_.pose.yaw),std::cos(pose.yaw-robot_.pose.yaw));
          if(ok && robot_.ready(max_age_) && std::hypot(pose.x-robot_.pose.x,pose.y-robot_.pose.y)<=tolerance_ &&
             (!heading_required || std::abs(yaw_error)<0.15)) book_->complete();
          else {book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_=nav_->failure().empty()?
                  "arrived off the node or sensors stale":nav_->failure();error_detail_for_=error_;book_->persist();}
        },plan_corridor,[this](double length){
          navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(
            (navigation_timeout_+length/std::max(edge_speed_,1e-3))*1000));
        })) {guard_->revoke();stop_fault("NAV2_NOT_READY");}}
        }
      }
    }
  }
  if(error_!=logged_fault_) {logged_fault_=error_;
    log_event(fault_category(error_),error_.empty()?"FAULT_CLEARED":error_,
              (!error_.empty() && error_detail_for_==error_ && !error_detail_.empty())?Json{{"reason",error_detail_}}:Json::object());}
  if(connected_ && ++state_ticks_%20==0) {
    // VDA 2.0 requires numeric battery/safety fields. Do not publish fabricated healthy values.
    if(robot_.battery && !robot_.e_stop.empty()) {if(!online_) connection(true);publish_state();}
  }
}
void BridgeNode::publish_gated(const geometry_msgs::msg::Twist& request) {
  // The one cmd_vel gate: Nav2's requests and the parking creep both pass here.
  geometry_msgs::msg::Twist out;
  const bool permit=commissioned_ && connected_ && transport_->connected() && localize_action_.is_null() &&
    !book_->paused && !book_->blocked && (nav_->executing() || creep_active_) && robot_.ready(max_age_);
  Pose projected=robot_.pose;
  const double braking=std::abs(request.linear.x)*0.5 + request.linear.x*request.linear.x/0.2;
  projected.x+=std::copysign(braking,request.linear.x)*std::cos(projected.yaw);
  projected.y+=std::copysign(braking,request.linear.x)*std::sin(projected.yaw);
  if(permit && std::isfinite(request.linear.x) && std::isfinite(request.angular.z) && guard_->contains(projected)) {
    out.linear.x=std::clamp(request.linear.x,-edge_speed_,edge_speed_);
    out.angular.z=std::clamp(request.angular.z,-edge_turn_,edge_turn_);
  }
  output_->publish(out);
}
bool BridgeNode::start_park(const Json& node,Pose start,Pose target) {
  // Returns false when the node is not a parking spot (drive there normally).
  if(!park_enable_ || map_grid_.empty()) return false;
  const auto plan=plan_park(map_grid_,target,park_);
  if(plan.mode==ParkMode::None) return false;
  const auto id=node.value("nodeId",std::string(""));
  if(!plan.ok) {
    book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_="parking at "+id+": "+plan.reason;
    error_detail_for_=error_;book_->persist();return true;
  }
  creep_plan_=plan;creep_node_=id;
  log_event("execution","PARK_PLANNED",{{"nodeId",id},{"mode",park_mode_name(plan.mode)},
    {"clearance",{{"front",plan.clearance[0]},{"back",plan.clearance[1]},{"left",plan.clearance[2]},{"right",plan.clearance[3]}}},
    {"staging",{plan.staging.x,plan.staging.y,plan.staging.yaw}},{"creep",plan.creep},{"lateral",plan.lateral}});
  // Leg 1: normal navigation to the staging pose, following the planned route.
  guard_->authorize(start,plan.staging);
  if(charging_requested_) request_charging(false);
  navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(navigation_timeout_*1000));
  if(!nav_->start(plan.staging,[this,id](bool ok){
      const auto& st=creep_plan_.staging;
      const double yaw_error=std::atan2(std::sin(st.yaw-robot_.pose.yaw),std::cos(st.yaw-robot_.pose.yaw));
      if(ok && robot_.ready(max_age_) && std::hypot(st.x-robot_.pose.x,st.y-robot_.pose.y)<=tolerance_ && std::abs(yaw_error)<0.15) {
        // Leg 2: the creep onto the spot (side: merging into the lane).
        begin_creep(creep_plan_.final_pose,creep_plan_.direction,creep_plan_.creep,creep_plan_.lateral,id,false);
        log_event("execution","PARK_STAGED",{{"nodeId",id}});
      } else {
        book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_="parking at "+id+": "+
          (nav_->failure().empty()?std::string("did not reach the staging pose (")+
           std::to_string(std::hypot(st.x-robot_.pose.x,st.y-robot_.pose.y)).substr(0,5)+" m, "+
           std::to_string(std::abs(yaw_error)).substr(0,5)+" rad off"+(robot_.ready(max_age_)?"":", sensors stale")+")":nav_->failure());
        error_detail_for_=error_;book_->persist();
      }
    },rejoin_corridor_,[this](double length){
      navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(
        (navigation_timeout_+length/std::max(edge_speed_,1e-3))*1000));
    })) {guard_->revoke();stop_fault("NAV2_NOT_READY");}
  return true;
}
void BridgeNode::begin_creep(Pose goal,int direction,double distance,double lateral,const std::string& node,bool leaving) {
  creep_goal_=goal;creep_dir_=direction;creep_leaving_=leaving;creep_node_=node;
  guard_->authorize(robot_.pose,goal,std::max(rejoin_corridor_,std::abs(lateral)+0.15));
  edge_speed_=std::min(max_speed_,park_creep_speed_);edge_turn_=std::min(max_turn_,0.25);
  creep_active_=true;creep_arrived_=false;
  creep_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(
    ((distance+std::abs(lateral))/park_creep_speed_*2.0+15.0)*1000));
}
bool BridgeNode::maybe_unpark(const Json& next_node) {
  // Before the first motion of an order: if the robot is standing at a wall it
  // cannot turn there, so first creep back out the way it came in (to the
  // spot's staging pose). Checked once per order. True = handled (creep started
  // or order blocked); false = drive normally.
  const auto oid=book_->order.value("orderId",std::string(""));
  if(oid.empty() || unpark_order_id_==oid) return false;
  unpark_order_id_=oid;
  if(!park_enable_ || map_grid_.empty()) return false;
  const auto here=plan_unpark(map_grid_,robot_.pose,park_);
  if(here.mode==ParkMode::None) return false;
  if(!here.ok) {
    book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_="leaving the parking spot: "+here.reason;
    error_detail_for_=error_;book_->persist();return true;
  }
  if(charging_requested_) request_charging(false);
  begin_creep(here.staging,here.direction,here.creep,here.lateral,next_node.value("nodeId",std::string("")),true);
  log_event("execution","UNPARK_STARTED",{{"wall",park_mode_name(here.mode)},
    {"staging",{here.staging.x,here.staging.y,here.staging.yaw}},{"direction",here.direction},
    {"distance",here.creep},{"lateral",here.lateral}});
  return true;
}
void BridgeNode::step_creep() {
  const auto target=book_->next();
  if(target.is_null() || target.value("nodeId",std::string(""))!=creep_node_) {  // order changed / cancelled
    creep_active_=creep_arrived_=creep_leaving_=false;guard_->revoke();return;
  }
  const auto& f=creep_goal_;
  const double c=std::cos(f.yaw), s=std::sin(f.yaw);
  const double dx=robot_.pose.x-f.x, dy=robot_.pose.y-f.y;
  const double along=dx*c+dy*s, lateral=-dx*s+dy*c;            // robot in the goal's frame
  const double remaining=-creep_dir_*along;                     // distance still to go
  if(creep_arrived_ && creep_leaving_) {                        // out of the spot: normal driving next
    if(!robot_.stopped()) return;
    creep_arrived_=false;creep_leaving_=false;guard_->revoke();unparked_ready_=true;
    log_event("execution","UNPARKED",{{"offset",std::hypot(dx,dy)}});
    return;
  }
  if(creep_arrived_) {                                          // stopped on the spot -> node reached
    if(!robot_.stopped()) return;
    creep_arrived_=false;guard_->revoke();
    const auto now_clear=plan_park(map_grid_,robot_.pose,park_);
    log_event("execution","PARK_ARRIVED",{{"nodeId",creep_node_},{"mode",park_mode_name(creep_plan_.mode)},
      {"offset",std::hypot(dx,dy)},{"clearance",{{"front",now_clear.clearance[0]},{"back",now_clear.clearance[1]},
      {"left",now_clear.clearance[2]},{"right",now_clear.clearance[3]}}}});
    if(std::hypot(dx,dy)<=tolerance_) book_->complete();
    else {book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_="parking: stopped off the spot";
          error_detail_for_=error_;book_->persist();}
    return;
  }
  if(RobotState::Clock::now()>creep_deadline_) {
    stop_fault("NAVIGATION_FAILED",creep_leaving_?"leaving the parking spot did not finish in time (blocked by the collision monitor?)":
               "parking creep did not reach the spot in time (blocked by the collision monitor?)");return;
  }
  if(book_->paused || book_->blocked) return;                   // tick already publishes zero
  geometry_msgs::msg::Twist cmd;
  if(remaining<=0.01) {                                         // there: stop, then confirm stationary
    creep_active_=false;creep_arrived_=true;publish_gated(cmd);output_->publish(cmd);return;
  }
  // Pure pursuit on the parking line; lookahead shrinks near the spot.
  const double look=std::clamp(remaining,0.15,0.30);
  const double offset=creep_dir_>0?std::atan2(-lateral,look):std::atan2(lateral,look);
  const double err=std::atan2(std::sin(f.yaw+offset-robot_.pose.yaw),std::cos(f.yaw+offset-robot_.pose.yaw));
  cmd.linear.x=creep_dir_*park_creep_speed_;
  cmd.angular.z=std::clamp(1.2*err,-0.25,0.25);
  publish_gated(cmd);
}
void BridgeNode::start_approach(const Json& node,double distance) {
  unparked_ready_=false;  // the approach itself plans from wherever the robot is
  // Approach leg onto the first node. Same Nav2Executor as an edge: the cmd_vel
  // gate authorizes it like an edge (executing() + guard), pause/cancel/sensor
  // age/e-stop/collision monitor all apply. Only the corridor differs: once the
  // planner returns a route, the guard becomes a corridor of
  // rejoin_corridor_half_width_m around THAT route (so rejoin_radius_m can be
  // metres: the robot drives around walls, never through them). Before the
  // plan exists nothing moves (the gate requires following).
  const auto& nodes=book_->order.at("nodes");
  const auto node_at=node_pose(node);
  const bool has_theta=node.at("nodePosition").contains("theta");
  Pose second{};const bool has_second=nodes.size()>1;
  if(has_second) second=node_pose(nodes[1]);
  const auto goal=approach_target(robot_.pose,node_at,has_theta,has_second?&second:nullptr);
  const auto& edges=book_->order.at("edges");
  const Json first_edge=edges.empty()?Json::object():edges[0];
  edge_speed_=std::min(max_speed_,first_edge.value("maxSpeed",max_speed_));
  // Turning onto the node is the point of the approach, so the first edge's
  // rotationAllowed=false does not apply here; its maxRotationSpeed does.
  edge_turn_=std::min(max_turn_,first_edge.value("maxRotationSpeed",max_turn_));
  approach_order_id_=book_->order.value("orderId",std::string(""));
  guard_->authorize(robot_.pose,goal,rejoin_corridor_);
  log_event("execution","APPROACH_STARTED",{{"nodeId",node.value("nodeId",std::string(""))},{"distance",distance}});
  if(charging_requested_) request_charging(false);
  navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>(navigation_timeout_*1000));
  if(!nav_->start(goal,[this,goal,id=node.value("nodeId",std::string(""))](bool ok){
    if(ok && robot_.ready(max_age_) && std::hypot(goal.x-robot_.pose.x,goal.y-robot_.pose.y)<=tolerance_)
      log_event("execution","APPROACH_ARRIVED",{{"nodeId",id}});  // tick() marks it reached once stopped
    else {book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_=nav_->failure().empty()?
            "approach arrived off the node or sensors stale":"approach: "+nav_->failure();error_detail_for_=error_;book_->persist();}
  },rejoin_corridor_,[this,id=node.value("nodeId",std::string(""))](double length){
    // Follow the Nav2 plan (a straight line from far away crosses walls); allow
    // the travel time on top of navigation_timeout_s for long approaches.
    const double travel=length/std::max(edge_speed_,1e-3);
    navigation_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>((navigation_timeout_+travel)*1000));
    log_event("execution","APPROACH_PLANNED",{{"nodeId",id},{"pathLength",length},{"timeoutS",navigation_timeout_+travel}});
  })) {guard_->revoke();stop_fault("NAV2_NOT_READY");}
}
bool BridgeNode::run_node_actions() {
  const auto pending=book_->pending_node_actions();
  if(pending.empty()) return false;
  if(book_->blocked) return true;  // a fault holds the station; reconcile fails its actions
  // Station actions run one after another; motion waits until all are FINISHED/FAILED.
  const auto& a=pending.front();
  const std::string id=a.at("actionId"), type=a.at("actionType"), status=a.at("actionStatus");
  const auto kind=action_kind(type);
  const auto clock=RobotState::Clock::now();
  const bool charger=kind==ActionKind::StartCharging || kind==ActionKind::StopCharging;
  if(status=="WAITING") {
    if(charger) {request_charging(kind==ActionKind::StartCharging);
      charging_deadlines_[id]=clock+std::chrono::milliseconds(static_cast<int>(charging_timeout_*1000));}
    action_state(id,type,"RUNNING",needs_operator(kind)?"Waiting for operator confirmation":"",false);
    if(needs_operator(kind)) log_event("execution","OPERATOR_CONFIRM_REQUIRED",{{"actionId",id},{"actionType",type}});
  } else if(charger) {
    if(!charging_deadlines_.count(id)) charging_deadlines_[id]=clock+std::chrono::milliseconds(static_cast<int>(charging_timeout_*1000));
    const bool done=kind==ActionKind::StartCharging?robot_.charging:!robot_.charging;
    if(done) {charging_deadlines_.erase(id);action_state(id,type,"FINISHED","",false);}
    else if(clock>charging_deadlines_[id]) {
      charging_deadlines_.erase(id);
      if(kind==ActionKind::StartCharging) request_charging(false);
      action_state(id,type,"FAILED","Charger did not confirm within the charging timeout",false);
      log_event("execution","CHARGER_NOT_CONFIRMED",{{"actionId",id}});
    }
  }
  return true;
}
std::string BridgeNode::confirm_operator(const std::string& target) {
  for(const auto& a:book_->pending_node_actions()) {
    if(a.at("actionStatus")!="RUNNING" || !needs_operator(action_kind(a.at("actionType")))) continue;
    if(!target.empty() && a.at("actionId")!=target) continue;
    action_state(a.at("actionId"),a.at("actionType"),"FINISHED","Confirmed by operator",false);
    log_event("audit","OPERATOR_CONFIRMED",{{"actionId",a.at("actionId")},{"actionType",a.at("actionType")}});
    return "";
  }
  return "No station action is waiting for confirmation";
}
void BridgeNode::fail_node_actions(const std::string& reason) {
  if(book_->order.empty()) return;
  for(const auto& node:book_->order.at("nodes")) for(const auto& a:node.value("actions",Json::array()))
    for(const auto& s:Json(book_->actions)) if(s.at("actionId")==a.at("actionId") && !terminal_status(s.at("actionStatus"))) {
      charging_deadlines_.erase(a.at("actionId").get<std::string>());
      action_state(a.at("actionId"),a.at("actionType"),"FAILED",reason,false);
    }
}
void BridgeNode::request_charging(bool on) {
  std_msgs::msg::Bool message;message.data=on;charging_request_->publish(message);charging_requested_=on;
  log_event("execution",on?"CHARGING_REQUESTED":"CHARGING_RELEASED");
}
void BridgeNode::publish_state() {
  const bool report=report_last_node(book_->active(),book_->last_node_pose_known,book_->last_node_pose,
                                     robot_.pose,robot_.localized,tolerance_);
  Json nodes=Json::array(),edges=Json::array();
  if(!book_->order.empty()) {
    const auto& all=book_->order.at("nodes");
    for(std::size_t i=book_->index;i<all.size();++i) nodes.push_back({{"nodeId",all[i].at("nodeId")},{"sequenceId",all[i].at("sequenceId")},{"released",all[i].at("released")}});
    for(const auto& edge:book_->order.at("edges")) if(edge.at("sequenceId").get<unsigned>()>book_->last_sequence)
      edges.push_back({{"edgeId",edge.at("edgeId")},{"sequenceId",edge.at("sequenceId")},{"released",edge.at("released")}});
  }
  Json errors=Json::array();
  if(!error_.empty() || !robot_.ready(max_age_) || !commissioned_ || book_->blocked)
    errors.push_back({{"errorType",error_.empty()?"ROBOT_NOT_READY":error_},{"errorLevel","FATAL"},
      // Why, for the fleet server/portal (VDA5050 errorDescription).
      {"errorDescription",!error_.empty()?(error_detail_for_==error_ && !error_detail_.empty()?error_detail_:error_):
        (book_->blocked?"Blocked after (re)start: run fleet/reconcile on the robot":not_ready_reason())}});
  Json state={{"orderId",book_->order.value("orderId",std::string(""))},{"orderUpdateId",book_->order.value("orderUpdateId",0)},
    {"lastNodeId",report?book_->last_node:std::string("")},{"lastNodeSequenceId",report?book_->last_sequence:0u},
    {"nodeStates",nodes},{"edgeStates",edges},{"driving",!robot_.stopped()}, {"paused",book_->paused},
    {"actionStates",book_->actions},{"batteryState",{{"batteryCharge",*robot_.battery},{"charging",robot_.charging}}},
    {"operatingMode","AUTOMATIC"},{"errors",errors},
    {"safetyState",{{"eStop",robot_.e_stop},{"fieldViolation",robot_.field_violation}}},
    {"agvPosition",{{"positionInitialized",robot_.localized && robot_.ready(max_age_)},{"x",robot_.pose.x},{"y",robot_.pose.y},{"theta",normalized_yaw(robot_.pose.yaw)},{"mapId",map_}}},
    {"velocity",{{"vx",robot_.vx},{"vy",0},{"omega",robot_.wz}}}};
  try {protocol_->publish(state_from_payload(std::move(state)),0);}catch(const std::exception& e){RCLCPP_ERROR(get_logger(),"State serialization: %s",e.what());}
}
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {auto node=std::make_shared<fleet::BridgeNode>();rclcpp::spin(node);node.reset();}
  catch(const std::exception& e){fprintf(stderr,"Fleet bridge: %s\n",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
