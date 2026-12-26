#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace rm_semantic_navigation {
// Input already expires per-record TTL; this consumer also detects producer loss.
class SemanticRiskLayer : public nav2_costmap_2d::Layer {
  using Steady = std::chrono::steady_clock;
  std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr grid_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;
  Steady::time_point received_{};
  double last_ros_{-1.};
public:
  void onInitialize() override {
    auto node = node_.lock();
    if (!node) throw std::runtime_error("risk layer lifecycle node expired");
    declareParameter("enabled", rclcpp::ParameterValue(true));
    node->get_parameter(name_+".enabled", enabled_);
    current_ = !enabled_;
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/semantic_risk/grid", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr grid) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto & q = grid->info.origin.orientation;
        if (grid->header.frame_id != "map" || grid->info.width == 0 || grid->info.height == 0 ||
            grid->info.width > 4000000 / grid->info.height ||
            grid->data.size() != size_t(grid->info.width)*grid->info.height ||
            !std::isfinite(grid->info.resolution) || grid->info.resolution <= 0. ||
            !std::isfinite(grid->info.origin.position.x) || !std::isfinite(grid->info.origin.position.y) ||
            !std::isfinite(q.z) || !std::isfinite(q.w) || std::abs(q.x)+std::abs(q.y)>1e-5 ||
            std::abs(q.z*q.z+q.w*q.w-1.)>1e-3 ||
            std::any_of(grid->data.begin(), grid->data.end(), [](int v){return v<0 || v>100;})) {
          grid_.reset(); current_ = false; return;
        }
        grid_ = grid; received_ = Steady::now();
      }, options);
  }
  void reset() override { // Clearing costmaps must not erase still-live semantic constraints.
    current_ = false;
  }
  bool isClearable() override { return false; }
  void updateBounds(double, double, double, double *min_x, double *min_y,
                    double *max_x, double *max_y) override {
    if (!enabled_) return;
    // Recompose all cells every update, so removed/moved/expired risks leave no ghosts.
    auto *map = layered_costmap_->getCostmap();
    *min_x = std::min(*min_x, map->getOriginX());
    *min_y = std::min(*min_y, map->getOriginY());
    *max_x = std::max(*max_x, map->getOriginX()+map->getSizeInCellsX()*map->getResolution());
    *max_y = std::max(*max_y, map->getOriginY()+map->getSizeInCellsY()*map->getResolution());
  }
  void updateCosts(nav2_costmap_2d::Costmap2D &master, int x0, int y0, int x1, int y1) override {
    if (!enabled_) {current_ = true; return;}
    std::lock_guard<std::mutex> lock(mutex_);
    double now = clock_->now().seconds();
    if (last_ros_ >= 0. && now < last_ros_-.01) grid_.reset();
    last_ros_ = now;
    double stamp = grid_ ? rclcpp::Time(grid_->header.stamp).seconds() : 0.;
    current_ = grid_ && now-stamp >= -.5 && now-stamp <= 1. &&
      std::chrono::duration<double>(Steady::now()-received_).count() <= 1.;
    if (!current_) return;
    geometry_msgs::msg::TransformStamped transform;
    bool transformed = layered_costmap_->getGlobalFrameID() != "map";
    if (transformed) {
      try {transform = tf_->lookupTransform("map",layered_costmap_->getGlobalFrameID(),tf2::TimePointZero);}
      catch (const tf2::TransformException &) {current_ = false; return;}
      if (now-rclcpp::Time(transform.header.stamp).seconds()>1.) {current_=false;return;}
    }
    const auto &info = grid_->info;
    const auto &q = info.origin.orientation;
    double angle = std::atan2(2*q.w*q.z,1-2*q.z*q.z), c=std::cos(angle),s=std::sin(angle);
    for (int y=y0; y<y1; ++y) for (int x=x0; x<x1; ++x) {
      double wx,wy; master.mapToWorld(x,y,wx,wy);
      if (transformed) {
        geometry_msgs::msg::PointStamped p,out;
        p.point.x=wx;p.point.y=wy;tf2::doTransform(p,out,transform);
        wx=out.point.x;wy=out.point.y;
      }
      double dx=wx-info.origin.position.x,dy=wy-info.origin.position.y;
      int gx=std::floor((c*dx+s*dy)/info.resolution),gy=std::floor((-s*dx+c*dy)/info.resolution);
      if(gx<0 || gy<0 || gx>=int(info.width) || gy>=int(info.height)) continue;
      int value=grid_->data[size_t(gy)*info.width+gx];
      unsigned char old=master.getCost(x,y);
      // Never turn unknown space into known/free space or lower geometric costs.
      if (value==0 || old==nav2_costmap_2d::NO_INFORMATION) continue;
      unsigned char cost=value==100 ? nav2_costmap_2d::LETHAL_OBSTACLE : std::min(252, value*252/98);
      master.setCost(x,y,std::max(old,cost));
    }
  }
};
}
PLUGINLIB_EXPORT_CLASS(rm_semantic_navigation::SemanticRiskLayer, nav2_costmap_2d::Layer)
