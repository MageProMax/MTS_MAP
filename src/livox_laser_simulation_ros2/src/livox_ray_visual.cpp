// Gazebo client rendering for the actual non-repeating Livox CSV scan rays.
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/rendering/rendering.hh>
#include <gazebo/rendering/DynamicLines.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <chrono>
#include <mutex>

namespace gazebo {
class LivoxRayVisual : public GUIPlugin {
  using Clock=std::chrono::steady_clock;
public:
  LivoxRayVisual() {setFixedSize(0,0);}
  void Load(sdf::ElementPtr) override {
    connection_=event::Events::ConnectPreRender(std::bind(&LivoxRayVisual::Render,this));
    gzmsg << "Livox actual ray visualization GUI loaded" << std::endl;
  }
  ~LivoxRayVisual() override {
    connection_.reset();subscriber_.reset();
    if (node_) node_->Fini();
  }
private:
  void Receive(ConstPointCloudPtr &message) {
    if (message->points_size()>20000 || message->points_size()%2) return;
    std::lock_guard<std::mutex> lock(mutex_);
    pending_=message;received_=Clock::now();
  }
  void Render() {
    auto camera=gui::get_active_camera();
    auto scene=camera ? camera->GetScene() : rendering::ScenePtr();
    if (!scene || !scene->Initialized()) return;
    if (!visual_) {
      visual_.reset(new rendering::Visual("livox_actual_scan_rays",scene->WorldVisual()));
      visual_->Load();visual_->SetVisibilityFlags(GZ_VISIBILITY_GUI);
      lines_=visual_->CreateDynamicLine(rendering::RENDERING_LINE_LIST);
      lines_->setMaterial("Gazebo/Green");
      node_.reset(new transport::Node());node_->Init(scene->Name());
      subscriber_=node_->Subscribe("/livox/lidar/ray_visual",&LivoxRayVisual::Receive,this);
      gzmsg << "Livox actual ray visualization subscribed in scene " << scene->Name() << std::endl;
    }
    boost::shared_ptr<const msgs::PointCloud> message;
    bool stale;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      message.swap(pending_);stale=Clock::now()-received_>std::chrono::seconds(1);
    }
    if (!message && !stale) return;
    if (!message && lines_->GetPointCount()==0) return;
    lines_->Clear();
    if (message) {
      for (const auto &point:message->points())
        lines_->AddPoint(ignition::math::Vector3d(point.x(),point.y(),point.z()));
      if (!logged_ && message->points_size()>0) {
        gzmsg << "Livox actual ray visualization: " << message->points_size()/2 << " rays rendered" << std::endl;
        logged_=true;
      }
    }
    lines_->Update();
  }
  std::mutex mutex_;
  boost::shared_ptr<const msgs::PointCloud> pending_;
  Clock::time_point received_{};
  transport::NodePtr node_;
  transport::SubscriberPtr subscriber_;
  event::ConnectionPtr connection_;
  rendering::VisualPtr visual_;
  rendering::DynamicLines *lines_=nullptr;
  bool logged_=false;
};
GZ_REGISTER_GUI_PLUGIN(LivoxRayVisual)
}
