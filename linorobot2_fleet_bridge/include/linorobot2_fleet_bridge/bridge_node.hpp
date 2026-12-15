#pragma once
#include <deque>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vda5050_core/execution/protocol_adapter.hpp>
#include "linorobot2_fleet_bridge/nav2_executor.hpp"
#include "linorobot2_fleet_bridge/robot_state.hpp"
#include "linorobot2_fleet_bridge/vda_actions.hpp"
#include "linorobot2_fleet_bridge/node_actions.hpp"
#include "linorobot2_fleet_bridge/mqtt_transport.hpp"
#include "linorobot2_fleet_bridge/runtime_policy.hpp"
#include "linorobot2_fleet_bridge/park.hpp"
#include "linorobot2_fleet_bridge/cart.hpp"
namespace fleet {
class BridgeNode: public rclcpp::Node {
public:
  BridgeNode();
  ~BridgeNode() override;
private:
  std::unique_ptr<Journal> journal_;
  std::unique_ptr<OrderBook> book_;
  std::unique_ptr<RouteGuard> guard_;
  std::unique_ptr<Nav2Executor> nav_;
  std::shared_ptr<vda5050_core::execution::ProtocolAdapter> protocol_;
  std::shared_ptr<MqttTransport> transport_;
  RobotState robot_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr localization_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr output_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reconcile_;
  // Station actions: a physical button (or the portal via VDA instant action) confirms.
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr operator_confirm_;
  // Charger request for the robot's charging contacts (the sim models the charger).
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr charging_request_;
  bool charging_requested_=false;
  std::map<std::string,RobotState::Clock::time_point> charging_deadlines_;
  double charging_timeout_=30;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr nomotion_update_;
  RobotState::Clock::time_point next_nomotion_update_{}, nomotion_response_deadline_{};
  bool nomotion_pending_=false;
  std::mutex mutex_;
  std::deque<std::function<void()>> callbacks_;
  bool callback_overflow_=false;
  std::string map_, serial_, manufacturer_, error_;
  bool commissioned_=false, connected_=false, online_=false;
  Json localize_action_=nullptr;
  RobotState::Clock::time_point localization_deadline_{};
  Pose localization_target_{};
  LocalizationConfirmation localization_confirmation_;
  std::int64_t transform_stamp_=0;
  RobotState::Clock::time_point navigation_deadline_{};
  double navigation_timeout_=120;
  unsigned state_ticks_=0;
  std::string logged_fault_;
  std::map<std::string,RobotState::Clock::time_point> action_deadlines_;
  std::string localization_id_;
  // Rejoin: orders whose first node is within rejoin_radius_ (but beyond
  // tolerance_) start with an approach leg onto that node.
  double rejoin_radius_=0.6, rejoin_corridor_=0.3;
  std::string approach_order_id_;  // orderId whose approach leg has been started
  // A server startPause (not a cancelOrder) is what keeps the robot paused: a
  // finished cancelOrder restores this instead of leaving paused=true forever
  // (2026-12-11: robot sat paused, no error, after a cancel + new order).
  bool explicit_pause_=false;
  // Parking next to a wall (park.hpp): the order's final node, when its
  // footprint is within park_.detect of a mapped wall, is reached by driving
  // to a staging pose and then creeping in. The creep is driven here, through
  // the same cmd_vel gate as Nav2 (publish_gated).
  Grid map_grid_;
  ParkParams park_;
  bool park_enable_=true;
  double park_creep_speed_=0.03;
  bool creep_active_=false, creep_arrived_=false;
  ParkPlan creep_plan_;
  std::string creep_node_;
  // Current creep: drive along the line through creep_goal_ (its heading) in
  // creep_dir_ until on it. Parking: goal = spot. Leaving a spot (unpark): goal
  // = that spot's staging pose, direction reversed, then normal navigation.
  Pose creep_goal_{};
  int creep_dir_=1;
  bool creep_leaving_=false;
  std::string unpark_order_id_;   // order for which "am I parked?" was checked
  bool unparked_ready_=false;     // left a spot: next leg starts off the edge line
  bool maybe_unpark(const Json& next_node);
  void begin_creep(Pose goal,int direction,double distance,double lateral,const std::string& node,bool leaving);
  RobotState::Clock::time_point creep_deadline_{};
  // Parking UNDER a cart (cart.hpp): an order's last node carrying a
  // parkUnderCart action stands ~1 m in front of a cart, facing it (e.g. the
  // openTCS point linked to the cart location). The robot drives there
  // normally; the action then docks: finds the cart ahead, nose-first creep
  // steered on the lidar-measured cart axis, refusing to pass the legs unless
  // lined up, stopping on the centre placed from the far legs. While docking,
  // commands go straight to cmd_vel (the Nav2 collision monitor would stop for
  // the legs, which are the target) behind this node's own short-range guard.
  enum class CartPhase {Idle, Acquire, Enter, Backoff, Settle, Exit};
  CartParams cart_;
  CartCreepParams cart_creep_;
  bool cart_motion_enable_=false;
  double cart_entry_distance_=1.0, cart_center_tol_=0.02, cart_check_distance_=1.0;
  double cart_min_side_gap_=0.008, cart_front_stop_=0.06;
  int cart_retries_max_=2, cart_retries_=0;
  CartPhase cart_phase_=CartPhase::Idle;
  std::string cart_node_;
  Pose cart_expected_{};         // map: where the action expects the cart centre (node + entry distance ahead)
  std::string cart_action_id_;   // the running parkUnderCart node action
  // Docked from (or under a cart reached from) the order's last node: keep
  // reporting that node as lastNodeId although the robot is ~1 m past it.
  bool cart_holds_last_node_=false;
  Pose cart_odom_{};             // odom: filtered measured cart pose
  bool cart_have_=false, cart_inside_=false;
  int cart_fix_legs_=0;
  CartClearance cart_clear_{};
  RobotState::Clock::time_point cart_last_fix_{}, cart_deadline_{}, cart_phase_at_{};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  RobotState::Clock::time_point scan_at_{};
  std::uint64_t scan_seq_=0, cart_scan_used_=0;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cart_cmd_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cart_pose_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cart_check_;
  struct CartView {std::string reason; std::vector<Pt> points; Pt sensor; Pose odom_base;};
  bool cart_moving() const {return cart_phase_!=CartPhase::Idle;}
  bool cart_view(CartView& view);                      // latest /scan in base_footprint + odom->base
  CartFix cart_detect(const CartView& view, Pose expected_base, double gate_xy=-1, double gate_yaw=-1) const;
  void start_cart(const Json& node,const std::string& action_id);
  void cart_finish_action(const std::string& status,const std::string& reason);
  bool maybe_exit_cart(const Json& next_node);
  void step_cart();
  void cart_set_phase(CartPhase phase);
  void cart_drive(double v,double w);
  void cart_halt();
  void block_navigation(const std::string& why);
  std::string cart_check_report();
  bool motion_busy() const {return nav_->busy() || creep_active_ || cart_moving();}
  void publish_gated(const geometry_msgs::msg::Twist& request);
  void step_creep();
  bool start_park(const Json& node,Pose start,Pose target);
  double max_age_=2, tolerance_=0.12, max_speed_=0.05, max_turn_=0.25;
  double max_acceleration_=0.05, max_deceleration_=0.1;
  double initial_pose_covariance_xy_=0.25, initial_pose_covariance_yaw_=0.0685;
  double physical_height_=-1;
  double edge_speed_=0.05, edge_turn_=0.25;
  void enqueue(std::function<void()> callback);
  void tick();
  void receive_order(const Json& order);
  void start_approach(const Json& node,double distance);
  void receive_actions(const Json& actions);
  void publish_state();
  void connection(bool online);
  void stop_fault(const std::string& code,const std::string& detail="");
  // Rejections are logged with their reason (never silently): distinct
  // (code, orderId, updateId, reason) at once, identical repeats summarised
  // every 30 s with a count, since a fleet server may resend every second.
  void log_rejection(const std::string& code,const Json& raw,const std::string& reason);
  std::string not_ready_reason() const;
  std::string error_detail_, error_detail_for_, last_reject_key_;  // detail is only valid while error_==error_detail_for_
  rclcpp::Time last_reject_log_{0,0,RCL_ROS_TIME};
  unsigned reject_repeats_=0;
  void log_event(const std::string& category,const std::string& code,const Json& fields=Json::object());
  void action_state(const std::string& id,const std::string& type,const std::string& status,const std::string& reason="",bool deadline=true);
  // Starts/advances typed actions of the last reached node; true while they still block motion.
  bool run_node_actions();
  // Finishes the station action waiting for an operator; returns an error text or "".
  std::string confirm_operator(const std::string& action_id);
  void fail_node_actions(const std::string& reason);
  void request_charging(bool on);
};
}
