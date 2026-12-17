// Simulated powered rollers on the receiving decks. No robot commands or pose resets.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <algorithm>
#include <array>
#include <mutex>
#include <string>

namespace gazebo {
class WarehouseOutfeed : public WorldPlugin {
  using Trigger = std_srvs::srv::Trigger;
  struct Deck {
    rclcpp::Service<Trigger>::SharedPtr service;
    bool requested = false;
    physics::ModelPtr carton;
    int count = 0;
    int step = 0;
    double deadline = 0.;
  };
  std::array<Deck, 3> decks_;
  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  std::mutex guard_;
  event::ConnectionPtr update_;

 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    node_ = gazebo_ros::Node::Get(sdf);
    for (int i=0; i<3; ++i) {
      decks_[i].service = node_->create_service<Trigger>(
          std::string("/warehouse_sim/outfeed/")+char('A'+i),
          [this,i](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            std::lock_guard<std::mutex> lock(guard_);
            auto &d = decks_[i];
            response->success = !d.requested && !d.carton && d.count < 8;
            if (response->success) d.requested = true;
          });
    }
    update_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &) { tick(); });
  }

 private:
  void tick() {
    std::lock_guard<std::mutex> lock(guard_);
    for (int i=0; i<3; ++i) {
      auto &d = decks_[i];
      const double y = 4.*(i-1);
      if (d.requested) {
        d.requested = false;
        for (const auto &m : world_->Models()) {
          if (m->GetName().rfind("stock_",0)!=0) continue;
          const auto p=m->WorldPose().Pos();
          if (std::hypot(p.X()+6.69,p.Y()-y)<.08 && std::abs(p.Z()-.78)<.035) {
            d.carton=m;
            d.step=0;
            d.deadline=world_->SimTime().Double()+10.;
            break;
          }
        }
      }
      if (!d.carton) continue;
      const auto p=d.carton->WorldPose().Pos();
      d.carton->SetAngularVel({0.,0.,0.});
      const double lane=y+(d.count-3.5)*.09;
      // Cross the free centre of the table, then enter the selected rear slot.
      const double x = d.step==0 ? -6.40 : -6.08;
      const double dx=x-p.X(), dy=lane-p.Y();
      const double distance=std::hypot(dx,dy);
      if (world_->SimTime().Double()>d.deadline || std::abs(p.Z()-.78)>.035) {
        d.carton.reset();
      } else if (distance<.005) {
        d.carton->SetLinearVel({0.,0.,0.});
        if (++d.step==2) {
          ++d.count;
          d.carton.reset();
        }
      } else {
        const double gain=std::min(6.,.22/distance);
        d.carton->SetLinearVel({dx*gain,dy*gain,0.});
      }
    }
  }
};
GZ_REGISTER_WORLD_PLUGIN(WarehouseOutfeed)
}
