#include "linorobot2_fleet_bridge/bridge_node.hpp"
#include "linorobot2_fleet_bridge/vda_state.hpp"
#include "linorobot2_fleet_bridge/vda_instant_actions.hpp"
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <regex>
#include <limits>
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
  cart_motion_enable_=declare_parameter("cart_motion_enable",false);
  cart_.depth=declare_parameter("cart_depth_m",0.64);
  cart_.width=declare_parameter("cart_width_m",0.64);
  cart_.leg=declare_parameter("cart_leg_m",0.04);
  cart_entry_distance_=declare_parameter("cart_entry_distance_m",1.0);
  cart_creep_.lateral_tol=declare_parameter("cart_lateral_tol_m",0.015);
  cart_creep_.yaw_tol=declare_parameter("cart_yaw_tol_rad",0.05);
  cart_creep_.speed=declare_parameter("cart_speed",0.03);
  cart_center_tol_=declare_parameter("cart_center_tol_m",0.02);
  cart_retries_max_=declare_parameter("cart_retries",2);
  cart_check_distance_=declare_parameter("cart_check_distance_m",1.0);
  cart_min_side_gap_=declare_parameter("cart_min_side_gap_m",0.008);
  cart_front_stop_=declare_parameter("cart_front_stop_m",0.06);
  {
    const double gap=cart_.width-cart_.leg-2*cart_.half_width;  // free space beside the body, both sides
    if(!std::isfinite(cart_.depth+cart_.width+cart_.leg+cart_entry_distance_+cart_creep_.lateral_tol+cart_creep_.yaw_tol+
                      cart_creep_.speed+cart_center_tol_+cart_check_distance_+cart_min_side_gap_+cart_front_stop_) ||
       cart_.leg<=0 || cart_.depth<=cart_.leg || gap<=2*cart_min_side_gap_ || cart_creep_.lateral_tol<=0 ||
       cart_creep_.lateral_tol>gap/2-cart_min_side_gap_ || cart_creep_.yaw_tol<=0 || cart_creep_.speed<=0 || cart_creep_.speed>0.05 ||
       cart_center_tol_<=0 || cart_retries_max_<0 || cart_min_side_gap_<=0 || cart_front_stop_<=0 ||
       cart_entry_distance_<-cart_gate_along(cart_)+0.2)
      throw std::invalid_argument("Invalid cart parameters (does the robot fit between the legs? entry distance past the gate?)");
  }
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
    if(!creep_active_ && !cart_moving()) publish_gated(*msg);  // while parking/docking, the bridge drives (Nav2 idle)
  });
  // Same /scan the collision monitor uses (battery box masked): the cart
  // detector and the docking guard see what the robot can actually see.
  scan_sub_=create_subscription<sensor_msgs::msg::LaserScan>("scan",qos,[this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg){
    scan_=msg;scan_at_=RobotState::Clock::now();++scan_seq_;});
  cart_cmd_=create_publisher<geometry_msgs::msg::Twist>("cmd_vel",10);
  cart_pose_pub_=create_publisher<geometry_msgs::msg::PoseStamped>("fleet/cart_pose",10);
  cart_check_=create_service<std_srvs::srv::Trigger>("fleet/cart_check",[this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
    // Detection only, never moves: where is the cart relative to the robot, and
    // would the entry gate let it in from here?
    response->message=cart_check_report();response->success=response->message.rfind("CART",0)==0;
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
      creep_active_=creep_arrived_=creep_leaving_=unparked_ready_=false;unpark_order_id_.clear();cart_halt();cart_holds_last_node_=false;cart_action_id_.clear();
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
  creep_active_=creep_arrived_=creep_leaving_=false;cart_halt();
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
      if(type=="cancelOrder") {fail_node_actions("Order cancelled");creep_active_=creep_arrived_=creep_leaving_=unparked_ready_=false;cart_halt();}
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
    if(cart_moving()) cart_cmd_->publish(geometry_msgs::msg::Twist());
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
  if(cart_moving()) step_cart();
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
  for(const auto& a:node.value("actions",Json::array()))   // in front of a cart: drive there normally, then dock
    if(a.value("actionType",std::string(""))=="parkUnderCart") return false;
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
  if(maybe_exit_cart(next_node)) return true;  // under a cart: back straight out first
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
// ---- Parking under a cart (cart.hpp) -------------------------------------
namespace {
const char* cart_phase_name(int p) {
  static const char* names[]={"idle","acquire","enter","backoff","settle","exit"};
  return names[p];
}
Pose transform_pose(const geometry_msgs::msg::TransformStamped& t) {
  const auto& q=t.transform.rotation;
  return {t.transform.translation.x,t.transform.translation.y,quaternion_yaw(q.x,q.y,q.z,q.w)};
}
std::string fmt(const char* f,double a,double b=0,double c=0,double d=0,double e=0,double g=0) {
  char m[256];std::snprintf(m,sizeof m,f,a,b,c,d,e,g);return m;
}
}
void BridgeNode::block_navigation(const std::string& why) {
  book_->blocked=true;error_="NAVIGATION_FAILED";error_detail_=why;error_detail_for_=error_;book_->persist();
}
void BridgeNode::cart_set_phase(CartPhase phase) {
  if(phase==cart_phase_) return;
  cart_phase_=phase;cart_phase_at_=RobotState::Clock::now();
  if(phase!=CartPhase::Idle)
    log_event("execution","CART_PHASE",{{"nodeId",cart_node_},{"phase",cart_phase_name(static_cast<int>(phase))},{"retries",cart_retries_}});
}
void BridgeNode::cart_halt() {
  if(cart_phase_==CartPhase::Idle) return;
  if(cart_moving() && cart_cmd_) cart_cmd_->publish(geometry_msgs::msg::Twist());
  cart_phase_=CartPhase::Idle;cart_have_=false;cart_inside_=false;
}
void BridgeNode::cart_drive(double v,double w) {
  // The docking cmd_vel gate: the same conditions as publish_gated (pause,
  // fault, fresh sensors, e-stop/field violation, authorized corridor), but
  // published straight to cmd_vel, bypassing the velocity smoother and the
  // collision monitor. Speed is capped at the docking creep.
  geometry_msgs::msg::Twist out;
  const bool permit=commissioned_ && connected_ && transport_->connected() && localize_action_.is_null() &&
    !book_->paused && !book_->blocked && cart_moving() && robot_.ready(max_age_) && guard_->contains(robot_.pose);
  if(permit && std::isfinite(v) && std::isfinite(w)) {
    out.linear.x=std::clamp(v,-cart_creep_.speed,cart_creep_.speed);
    out.angular.z=std::clamp(w,-cart_creep_.turn_outside,cart_creep_.turn_outside);
  }
  cart_cmd_->publish(out);
}
bool BridgeNode::cart_view(CartView& view) {
  const auto scan=scan_;
  if(!scan || std::chrono::duration<double>(RobotState::Clock::now()-scan_at_).count()>0.5) {view.reason="no fresh /scan";return false;}
  Pose laser{}, odom_base{};
  try {
    laser=transform_pose(tf_.lookupTransform("base_footprint",scan->header.frame_id,tf2::TimePointZero));
    const auto t=tf_.lookupTransform("odom","base_footprint",tf2::TimePointZero);
    const double age=(now()-rclcpp::Time(t.header.stamp)).seconds();
    if(age<-0.5 || age>max_age_) {view.reason="odom->base_footprint TF stale";return false;}
    odom_base=transform_pose(t);
  } catch(const tf2::TransformException& e) {view.reason=std::string("TF: ")+e.what();return false;}
  view.sensor={laser.x,laser.y};view.odom_base=odom_base;view.points.clear();
  view.points.reserve(scan->ranges.size());
  const double c=std::cos(laser.yaw), s=std::sin(laser.yaw);
  for(std::size_t i=0;i<scan->ranges.size();++i) {
    const double r=scan->ranges[i];
    if(!std::isfinite(r) || r<scan->range_min || r>scan->range_max) {
      view.points.push_back({std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::quiet_NaN()});continue;
    }
    const double a=scan->angle_min+i*scan->angle_increment, lx=r*std::cos(a), ly=r*std::sin(a);
    view.points.push_back({laser.x+c*lx-s*ly,laser.y+s*lx+c*ly});
  }
  return true;
}
CartFix BridgeNode::cart_detect(const CartView& view, Pose expected_base, double gate_xy, double gate_yaw) const {
  CartParams k=cart_;
  if(gate_xy>0) k.gate_xy=gate_xy;
  if(gate_yaw>0) k.gate_yaw=gate_yaw;
  return fit_cart(leg_candidates(view.points,view.sensor,k),expected_base,k,&view.points,view.sensor);
}
void BridgeNode::start_cart(const Json& node,const std::string& action_id) {
  // The robot has reached (and stopped on) the node in front of the cart.
  const auto id=node.value("nodeId",std::string(""));
  cart_node_=id;cart_action_id_=action_id;cart_retries_=0;cart_have_=false;cart_inside_=false;
  const auto at=node_pose(node);
  cart_expected_=pose_compose(at,{cart_entry_distance_,0,0});
  cart_holds_last_node_=true;
  Json params=Json::array();
  for(const auto& a:node.value("actions",Json::array()))
    if(a.value("actionId",std::string(""))==action_id) params=a.value("actionParameters",Json::array());
  log_event("execution","CART_PLANNED",{{"nodeId",id},{"node",{at.x,at.y,at.yaw}},
    {"expectedCart",{cart_expected_.x,cart_expected_.y,cart_expected_.yaw}},{"actionParameters",params}});
  // Corridor: from here through the cart centre (and back out for retries).
  guard_->authorize(pose_compose(at,{-0.3,0,0}),pose_compose(cart_expected_,{0.3,0,0}),rejoin_corridor_);
  if(charging_requested_) request_charging(false);
  cart_deadline_=RobotState::Clock::now()+std::chrono::seconds(6);
  cart_set_phase(CartPhase::Acquire);
}
void BridgeNode::cart_finish_action(const std::string& status,const std::string& reason) {
  if(cart_action_id_.empty()) return;
  for(const auto& a:book_->actions) if(a.at("actionId")==cart_action_id_ && !terminal_status(a.at("actionStatus")))
    {action_state(cart_action_id_,"parkUnderCart",status,reason,false);break;}
  cart_action_id_.clear();
}
bool BridgeNode::maybe_exit_cart(const Json& next_node) {
  // At the start of an order: is the robot standing under a cart (its centre
  // within a few cm of a fitted cart centre)? Then back straight out along the
  // cart axis, the way it came in, before normal driving.
  CartView view;
  if(!cart_view(view)) return false;
  const auto fix=cart_detect(view,{0,0,0},0.12,0.35);
  if(!fix.ok) return false;
  const auto r=robot_in_cart({0,0,0},fix.pose);
  if(std::abs(r.along)>0.12 || std::abs(r.lateral)>0.08) return false;
  if(!cart_motion_enable_) {block_navigation("the robot is under a cart and cart_motion_enable is false: drive it out by hand");return true;}
  cart_node_=next_node.value("nodeId",std::string(""));
  cart_odom_=pose_compose(view.odom_base,fix.pose);cart_have_=true;cart_inside_=true;
  cart_last_fix_=RobotState::Clock::now();cart_fix_legs_=fix.legs;cart_retries_=0;
  const Pose out=pose_compose(robot_.pose,{-cart_entry_distance_,0,0});
  guard_->authorize(robot_.pose,out,rejoin_corridor_);
  if(charging_requested_) request_charging(false);
  cart_deadline_=RobotState::Clock::now()+std::chrono::milliseconds(static_cast<int>((cart_entry_distance_/cart_creep_.speed*2.5+20)*1000));
  log_event("execution","CART_EXIT_STARTED",{{"along",r.along},{"lateral",r.lateral},{"legs",fix.legs}});
  cart_set_phase(CartPhase::Exit);
  return true;
}
void BridgeNode::step_cart() {
  const auto clock=RobotState::Clock::now();
  if(cart_phase_==CartPhase::Exit) {   // leaving: belongs to the order's next node
    const auto target=book_->next();
    if(target.is_null() || target.value("nodeId",std::string(""))!=cart_node_) {cart_halt();guard_->revoke();return;}
  } else {                             // docking: belongs to the running parkUnderCart action
    bool running=false;
    for(const auto& a:book_->actions) if(a.at("actionId")==cart_action_id_ && a.at("actionStatus")=="RUNNING") running=true;
    if(!running) {cart_halt();guard_->revoke();return;}   // cancelled / reconciled
  }
  auto fail=[&](const std::string& why){
    const bool exiting=cart_phase_==CartPhase::Exit;
    const auto text=(exiting?std::string("leaving the cart: "):"parking under the cart at "+cart_node_+": ")+why;
    cart_drive(0,0);cart_halt();guard_->revoke();
    if(!exiting) cart_finish_action("FAILED",why);
    block_navigation(text);
  };
  if(clock>cart_deadline_) {
    fail(cart_phase_==CartPhase::Acquire?"no cart found ahead of the node within 6 s (cart_check shows what the lidar sees)":"did not finish in time");return;
  }
  CartView view;
  if(!cart_view(view)) {fail(view.reason);return;}
  // Update the cart estimate from each new scan (odom frame: AMCL corrections
  // cannot move the goal mid-entry).
  if(scan_seq_!=cart_scan_used_) {
    cart_scan_used_=scan_seq_;
    Pose expected;double gx=-1, gy=-1;
    if(cart_have_) {expected=pose_relative(view.odom_base,cart_odom_);gx=0.08;gy=0.15;}
    else expected=pose_relative(robot_.pose,cart_expected_);    // ~entry distance ahead of the node
    const auto fix=cart_detect(view,expected,gx,gy);
    if(fix.ok) {
      const auto measured=pose_compose(view.odom_base,fix.pose);
      if(!cart_have_) cart_odom_=measured;
      else {
        const double a=0.4;
        cart_odom_.x+=a*(measured.x-cart_odom_.x);cart_odom_.y+=a*(measured.y-cart_odom_.y);
        cart_odom_.yaw=std::atan2(std::sin(cart_odom_.yaw+a*std::sin(measured.yaw-cart_odom_.yaw)),
                                  std::cos(cart_odom_.yaw+a*std::sin(measured.yaw-cart_odom_.yaw)));
      }
      cart_have_=true;cart_last_fix_=clock;cart_fix_legs_=fix.legs;
      geometry_msgs::msg::PoseStamped p;p.header.frame_id="odom";p.header.stamp=now();
      p.pose.position.x=cart_odom_.x;p.pose.position.y=cart_odom_.y;
      p.pose.orientation.z=std::sin(cart_odom_.yaw/2);p.pose.orientation.w=std::cos(cart_odom_.yaw/2);
      cart_pose_pub_->publish(p);
    }
    if(cart_have_) {
      const auto in_base=pose_relative(view.odom_base,cart_odom_);
      cart_clear_=cart_clearance(view.points,&in_base,cart_);
    } else cart_clear_=cart_clearance(view.points,nullptr,cart_);
  }
  if(book_->paused || book_->blocked) {cart_drive(0,0);return;}
  const auto r=cart_have_?robot_in_cart(view.odom_base,cart_odom_):CartPose2{};
  const double since_fix=std::chrono::duration<double>(clock-cart_last_fix_).count();
  // Own short-range guard (forward moves only: the rear is the lidar's blind
  // area; reversing retraces the lane the robot just drove in through).
  auto guard_ok=[&](bool forward){
    // Ahead: stop margin while driving; near the end only "is it beyond where
    // the nose will stop (+1.5 cm)" -- a low crossbar past the far legs is fine.
    const double ahead_limit=std::min(cart_front_stop_,std::max(0.0,-r.along)+0.015);
    if(forward && cart_clear_.front<ahead_limit) {fail(fmt("obstacle %.1f cm ahead in the cart lane",cart_clear_.front*100));return false;}
    const double side=std::min(cart_clear_.left,cart_clear_.right);
    if(side<cart_min_side_gap_) {
      fail(fmt("%.0f mm from ",side*1000)+(cart_inside_?"a cart leg":"an obstacle")+" on the "+
           (cart_clear_.left<cart_clear_.right?"left":"right")+" side: stopped before touching");
      return false;
    }
    return true;
  };
  switch(cart_phase_) {
  case CartPhase::Acquire: {
    cart_drive(0,0);
    // Let Nav2's smoother/collision monitor go quiet before driving cmd_vel directly.
    if(std::chrono::duration<double>(clock-cart_phase_at_).count()<1.5 || !robot_.stopped()) return;
    if(!cart_have_ || cart_fix_legs_<3) return;   // first lock wants 3+ legs (all 4 are in view from staging)
    const auto found=pose_relative(cart_expected_,pose_compose(robot_.pose,pose_relative(view.odom_base,cart_odom_)));
    log_event("execution","CART_FOUND",{{"nodeId",cart_node_},{"legs",cart_fix_legs_},{"offsetFromExpected",{found.x,found.y,found.yaw}},
      {"lateral",r.lateral},{"yawErr",r.yaw_err},{"along",r.along}});
    cart_inside_=false;
    cart_deadline_=clock+std::chrono::milliseconds(static_cast<int>(((cart_entry_distance_+0.5)/cart_creep_.speed*(cart_retries_max_+1)*2.5+30)*1000));
    cart_set_phase(CartPhase::Enter);
    return;
  }
  case CartPhase::Enter: {
    if(since_fix>1.5) {fail("lost sight of the cart legs");return;}
    if(!guard_ok(true)) return;
    const auto cmd=cart_creep(view.odom_base,cart_odom_,0,1,true,cart_inside_,cart_,cart_creep_);
    if(cmd.misaligned) {
      cart_drive(0,0);
      if(cart_retries_<cart_retries_max_) {
        ++cart_retries_;
        log_event("execution","CART_REALIGN",{{"nodeId",cart_node_},{"lateral",r.lateral},{"yawErr",r.yaw_err},{"retry",cart_retries_}});
        cart_set_phase(CartPhase::Backoff);
      } else fail(fmt("not lined up at the legs after %.0f tries (lateral %.1f cm, heading %.1f deg; need %.1f cm / %.1f deg)",
                      cart_retries_+1.0,r.lateral*100,r.yaw_err*57.2958,cart_creep_.lateral_tol*100,cart_creep_.yaw_tol*57.2958));
      return;
    }
    if(!cart_inside_ && r.along>=cart_gate_along(cart_)) {
      cart_inside_=true;
      log_event("execution","CART_GATE_PASSED",{{"nodeId",cart_node_},{"lateral",r.lateral},{"yawErr",r.yaw_err}});
    }
    if(cmd.done) {cart_drive(0,0);cart_set_phase(CartPhase::Settle);return;}
    cart_drive(cmd.v,cmd.w);
    return;
  }
  case CartPhase::Backoff: {
    const auto cmd=cart_creep(view.odom_base,cart_odom_,-cart_entry_distance_,-1,false,false,cart_,cart_creep_);
    if(!guard_ok(false)) return;
    if(cmd.done) {cart_drive(0,0);if(robot_.stopped()) cart_set_phase(CartPhase::Enter);return;}
    cart_drive(cmd.v,cmd.w);
    return;
  }
  case CartPhase::Settle: {
    cart_drive(0,0);
    if(!robot_.stopped() || std::chrono::duration<double>(clock-cart_phase_at_).count()<1.0) return;
    if(since_fix>1.0) {fail("no fresh leg fix to confirm the final position");return;}
    log_event("execution","CART_PARKED",{{"nodeId",cart_node_},{"along",r.along},{"lateral",r.lateral},
      {"yawErrDeg",r.yaw_err*57.2958},{"legs",cart_fix_legs_},{"clearanceLeft",cart_clear_.left},{"clearanceRight",cart_clear_.right}});
    if(std::abs(r.along)>cart_center_tol_ || std::abs(r.lateral)>cart_center_tol_) {
      fail(fmt("stopped %.1f cm along / %.1f cm sideways off the cart centre (limit %.1f cm)",r.along*100,r.lateral*100,cart_center_tol_*100));
      return;
    }
    cart_halt();guard_->revoke();
    cart_finish_action("FINISHED",fmt("Parked under the cart: %.1f cm along, %.1f cm sideways off centre",r.along*100,r.lateral*100));
    return;
  }
  case CartPhase::Exit: {
    if(!guard_ok(false)) return;
    const bool inside=r.along>cart_gate_along(cart_);
    const auto cmd=cart_creep(view.odom_base,cart_odom_,-cart_entry_distance_,-1,false,inside,cart_,cart_creep_);
    if(cmd.done) {
      cart_drive(0,0);
      if(!robot_.stopped()) return;
      log_event("execution","CART_EXITED",{{"along",r.along},{"lateral",r.lateral}});
      cart_halt();guard_->revoke();unparked_ready_=true;cart_holds_last_node_=false;
      return;
    }
    cart_drive(cmd.v,cmd.w);
    return;
  }
  default: return;
  }
}
std::string BridgeNode::cart_check_report() {
  CartView view;
  if(!cart_view(view)) return "NO FIX: "+view.reason;
  // Under a cart (centre on the robot)? Else expect one straight ahead.
  auto fix=cart_detect(view,{0,0,0},0.12,0.35);
  bool under=fix.ok && std::hypot(fix.pose.x,fix.pose.y)<0.12;
  bool nearby=false;
  if(!under) fix=cart_detect(view,{cart_check_distance_,0,0});
  if(!under && !fix.ok) {
    // Anywhere in view (no pose/heading gate): the most legs win, then the
    // nearest. Reports where the cart is and how to draw its fleet node.
    const auto wide=cart_detect(view,{0,0,0},3.0,cart_detail::PI);
    if(wide.ok && wide.legs>=3) {fix=wide;nearby=true;}
  }
  const auto clear=cart_clearance(view.points,fix.ok?&fix.pose:nullptr,cart_);
  const auto side=fmt("clearance left %.1f cm, right %.1f cm, lane ahead %.2f m",clear.left*100,clear.right*100,
                      std::min(clear.front,9.99));
  if(!fix.ok) {
    log_event("execution","CART_CHECK",{{"ok",false},{"reason",fix.reason}});
    return "NO FIX: "+fix.reason+fmt(" (looked %.2f m ahead; cart %.2f x %.2f m, legs %.0f mm). ",cart_check_distance_,
                                     cart_.depth,cart_.width,cart_.leg*1000)+side;
  }
  if(nearby) {
    // Entry heading = the cart axis closest to the robot->cart bearing; the
    // fleet node goes on the cart centre with that theta (map frame).
    const double bearing=std::atan2(fix.pose.y,fix.pose.x);
    const double step=std::abs(cart_.depth-cart_.width)<cart_.match_tol?cart_detail::PI/2:cart_detail::PI;
    double entry=fix.pose.yaw;
    for(int i=1;i<4;++i) if(std::abs(cart_detail::wrap(fix.pose.yaw+i*step-bearing))<std::abs(cart_detail::wrap(entry-bearing)))
      entry=cart_detail::wrap(fix.pose.yaw+i*step);
    const auto centre=pose_compose(robot_.pose,{fix.pose.x,fix.pose.y,entry});
    const auto in_map=pose_compose(centre,{-cart_entry_distance_,0,0});   // where the parkUnderCart node goes
    log_event("execution","CART_CHECK",{{"ok",true},{"nearby",true},{"legs",fix.legs},{"rmsM",fix.rms},
      {"cart",{fix.pose.x,fix.pose.y,fix.pose.yaw}},{"map",{in_map.x,in_map.y,in_map.yaw}}});
    return std::string("CART NEARBY")+fmt(": centre %.2f m ahead, %.2f m left (%.2f m away); %.0f legs, fit rms %.1f mm. ",
        fix.pose.x,fix.pose.y,std::hypot(fix.pose.x,fix.pose.y),fix.legs,fix.rms*1000)+
      fmt("Node to dock from (parkUnderCart goes there): map x %.3f, y %.3f, theta %.3f rad (%.0f deg), ",
          in_map.x,in_map.y,in_map.yaw,in_map.yaw*57.2958)+
      fmt("%.2f m in front of the cart centre (map %.3f, %.3f), entering from the robot's side. ",cart_entry_distance_,centre.x,centre.y)+side+". Nothing moved.";
  }
  const auto r=robot_in_cart({0,0,0},fix.pose);
  const bool aligned=std::abs(r.lateral)<=cart_creep_.lateral_tol && std::abs(r.yaw_err)<=cart_creep_.yaw_tol;
  geometry_msgs::msg::PoseStamped p;p.header.frame_id="base_footprint";p.header.stamp=now();
  p.pose.position.x=fix.pose.x;p.pose.position.y=fix.pose.y;
  p.pose.orientation.z=std::sin(fix.pose.yaw/2);p.pose.orientation.w=std::cos(fix.pose.yaw/2);
  cart_pose_pub_->publish(p);
  log_event("execution","CART_CHECK",{{"ok",true},{"under",under},{"legs",fix.legs},{"rmsM",fix.rms},
    {"cart",{fix.pose.x,fix.pose.y,fix.pose.yaw}},{"lateral",r.lateral},{"yawErr",r.yaw_err}});
  return std::string("CART ")+(under?"OVERHEAD":"AHEAD")+
    fmt(": centre %.3f m ahead, %.3f m left, heading %.1f deg; %.0f legs, fit rms %.1f mm. ",fix.pose.x,fix.pose.y,
        fix.pose.yaw*57.2958,fix.legs,fix.rms*1000)+
    fmt("Robot vs cart axis: lateral %.1f cm, heading %.1f deg -> ",r.lateral*100,r.yaw_err*57.2958)+
    (aligned?"lined up for the gate. ":"NOT lined up (the creep steers before the legs; gate needs ")+
    (aligned?std::string(""):fmt("%.1f cm / %.1f deg). ",cart_creep_.lateral_tol*100,cart_creep_.yaw_tol*57.2958))+side+
    ". Nothing moved.";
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
  if(kind==ActionKind::ParkUnderCart) {
    // Reached the node in front of the cart: the action IS the docking. It
    // runs (no 10 s deadline) until step_cart finishes or fails it.
    if(status=="WAITING") {
      if(!cart_motion_enable_) {action_state(id,type,"FAILED","cart_motion_enable is false (detection-only commissioning)",false);return true;}
      if(!robot_.ready(max_age_) || !robot_.stopped()) return true;  // wait until stopped on the node
      action_state(id,type,"RUNNING","Docking under the cart",false);
      start_cart(book_->order.at("nodes")[book_->index-1],id);
    } else if(!cart_moving() || cart_action_id_!=id) {
      action_state(id,type,"FAILED","Docking interrupted (bridge restart?): reconcile",false);
    }
    return true;
  }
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
  const bool report=cart_holds_last_node_ || report_last_node(book_->active(),book_->last_node_pose_known,book_->last_node_pose,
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
