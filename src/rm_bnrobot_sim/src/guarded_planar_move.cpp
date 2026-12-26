// Simulator-only velocity owner. Watchdog runs INSIDE Gazebo, not in a relay.
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <chrono>
#include <mutex>
#include <cmath>

namespace rm_sim {
class GuardedPlanarMove : public gazebo::ModelPlugin {
  using Steady = std::chrono::steady_clock;
  gazebo::physics::ModelPtr model_;
  gazebo_ros::Node::SharedPtr node_;
  gazebo::event::ConnectionPtr update_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_, manual_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lease_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_, reset_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr mode_;
  std::mutex mutex_;
  geometry_msgs::msg::Twist command_;
  Steady::time_point received_{}, leased_{}, published_{};
  bool manual_mode_{false}, latched_{false}, permit_{false};
  double last_sim_{-1.};
  bool live_lease() const {
    return permit_ && std::chrono::duration<double>(Steady::now()-leased_).count()<.5;
  }
  void clear() { command_ = geometry_msgs::msg::Twist(); received_ = {}; }
  void hold() {
    latched_=true; permit_=false; clear();
    model_->SetLinearVel(ignition::math::Vector3d::Zero);
    model_->SetAngularVel(ignition::math::Vector3d::Zero);
  }
  void command(const geometry_msgs::msg::Twist & msg, bool manual) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (manual != manual_mode_ || latched_) return;
    if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.linear.y) ||
        !std::isfinite(msg.angular.z) || std::hypot(msg.linear.x,msg.linear.y) > .71 ||
        std::abs(msg.angular.z) > 1.) { latched_ = true; clear(); return; }
    command_ = msg; received_ = Steady::now();
  }
public:
  ~GuardedPlanarMove() override { update_.reset(); }
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model; node_ = gazebo_ros::Node::Get(sdf);
    nav_ = node_->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",10,
      [this](geometry_msgs::msg::Twist::SharedPtr m){command(*m,false);});
    manual_ = node_->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel_manual",10,
      [this](geometry_msgs::msg::Twist::SharedPtr m){command(*m,true);});
    lease_ = node_->create_subscription<std_msgs::msg::Bool>("/semantic_navigation/motion_lease",10,
      [this](std_msgs::msg::Bool::SharedPtr m){std::lock_guard<std::mutex> l(mutex_);
        permit_=m->data; leased_=Steady::now();});
    odom_=node_->create_publisher<nav_msgs::msg::Odometry>("/odom",10);
    status_=node_->create_publisher<std_msgs::msg::String>("/motion_guard/status",rclcpp::QoS(1).transient_local());
    stop_=node_->create_service<std_srvs::srv::Trigger>("/motion_guard/estop",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> r){
        std::lock_guard<std::mutex> l(mutex_); latched_=true; clear();
        r->success=true; r->message="stop latched; inspect status stopped after physics update";});
    reset_=node_->create_service<std_srvs::srv::Trigger>("/motion_guard/reset",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> r){
        std::lock_guard<std::mutex> l(mutex_);
        r->success=model_->WorldLinearVel().Length()<.02 && model_->WorldAngularVel().Length()<.02 && !live_lease();
        if(r->success){latched_=false;clear();}
        r->message=r->success?"reset; requires fresh commands":"must be stopped and navigation lease released";});
    mode_=node_->create_service<std_srvs::srv::SetBool>("/motion_guard/manual_mode",
      [this](std::shared_ptr<std_srvs::srv::SetBool::Request> q,std::shared_ptr<std_srvs::srv::SetBool::Response> r){
        std::lock_guard<std::mutex> l(mutex_);
        r->success=!live_lease() && model_->WorldLinearVel().Length()<.02 && model_->WorldAngularVel().Length()<.02;
        if(r->success){manual_mode_=q->data;permit_=false;clear();}
        r->message=r->success?"mode changed; fresh command required":"cancel navigation first";});
    update_=gazebo::event::Events::ConnectWorldUpdateBegin(std::bind(&GuardedPlanarMove::update,this));
  }
  void update() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) {
      hold(); return;
    }
    try {
    auto now=Steady::now();
    double sim=model_->GetWorld()->SimTime().Double();
    if(last_sim_>=0 && sim<last_sim_){latched_=true;clear();permit_=false;}
    last_sim_=sim;
    bool fresh=std::chrono::duration<double>(now-received_).count()<.3;
    bool leased=permit_ && std::chrono::duration<double>(now-leased_).count()<.5;
    // Multiple command publishers or multiple task executors are an ownership fault.
    bool unique=node_->count_publishers(manual_mode_ ? manual_->get_topic_name() : nav_->get_topic_name()) == 1 &&
      (manual_mode_ || node_->count_publishers("/semantic_navigation/motion_lease")==1);
    bool allowed=!latched_ && fresh && unique && (manual_mode_ || leased);
    auto pose=model_->WorldPose();
    double yaw=pose.Rot().Yaw(), vx=allowed?command_.linear.x:0., vy=allowed?command_.linear.y:0.;
    // Match gazebo_ros_planar_move: this is a planar kinematic simulator,
    // so an accumulated vertical velocity must not prevent stop acknowledgement.
    model_->SetLinearVel(ignition::math::Vector3d(std::cos(yaw)*vx-std::sin(yaw)*vy,
        std::sin(yaw)*vx+std::cos(yaw)*vy,0.));
    model_->SetAngularVel(ignition::math::Vector3d(0,0,allowed?command_.angular.z:0.));
    if(std::chrono::duration<double>(now-published_).count()<.05) return;
    published_=now;
    nav_msgs::msg::Odometry od;
    od.header.stamp=node_->now(); od.header.frame_id="odom";od.child_frame_id="base_link";
    od.pose.pose.position.x=pose.Pos().X(); od.pose.pose.position.y=pose.Pos().Y();od.pose.pose.position.z=pose.Pos().Z();
    od.pose.pose.orientation.x=pose.Rot().X();od.pose.pose.orientation.y=pose.Rot().Y();
    od.pose.pose.orientation.z=pose.Rot().Z();od.pose.pose.orientation.w=pose.Rot().W();
    od.twist.twist.linear.x=vx;od.twist.twist.linear.y=vy;od.twist.twist.angular.z=allowed?command_.angular.z:0.;
    odom_->publish(od);
    bool stopped=model_->WorldLinearVel().Length()<.02 && model_->WorldAngularVel().Length()<.02;
    std_msgs::msg::String status;
    status.data=std::string("{\"latched\":")+(latched_?"true":"false")+
      ",\"allowed\":"+(allowed?"true":"false")+",\"manual_mode\":"+(manual_mode_?"true":"false")+
      ",\"stopped\":"+(stopped?"true":"false")+",\"unique_owner\":"+(unique?"true":"false")+"}";
    status_->publish(status);
    } catch (const std::exception & error) {
      // Shutdown can race with graph queries or publication after the context
      // check. Never unwind through Gazebo's physics loop or retain motion.
      hold();
      if (rclcpp::ok(node_->get_node_base_interface()->get_context())) {
        gzerr << "Motion guard stopped after ROS failure: " << error.what() << "\n";
      }
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(GuardedPlanarMove)
}
