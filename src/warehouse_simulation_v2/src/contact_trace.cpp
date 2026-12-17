// Passive diagnostic only. The grasp plugin owns the contact counters.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <fstream>
#include <iomanip>
#include <map>

namespace gazebo {
class WarehouseContactTrace : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    trace_.open(sdf->Get<std::string>("output"));
    if (!trace_) {
      gzerr << "Cannot open warehouse contact trace\n";
      return;
    }
    trace_ << "sim_s\trobot_collision\tother_collision\tx\ty\tz" << std::endl;
    connection_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &) { capture(); });
  }

 private:
  void capture() {
    auto manager = world_->Physics()->GetContactManager();
    const double now = world_->SimTime().Double();
    for (unsigned i = 0; i < manager->GetContactCount(); ++i) {
      const auto *contact = manager->GetContact(i);
      if (!contact || !contact->count) continue;
      auto a = contact->collision1;
      auto b = contact->collision2;
      if (a->GetModel()->GetName().compare(0, 5, "robot") != 0) std::swap(a, b);
      const auto &other = b->GetModel()->GetName();
      if (a->GetModel()->GetName().compare(0, 5, "robot") != 0 ||
          a->GetModel() == b->GetModel() || other == "ground_plane" ||
          other == "warehouse_floor" || other.compare(0, 6, "stock_") == 0) continue;
      auto pair = std::make_pair(a->GetScopedName(), b->GetScopedName());
      auto last = seen_.find(pair);
      if (last == seen_.end() || now - last->second > .2) {
        const auto &p = contact->positions[0];
        trace_ << std::fixed << std::setprecision(5) << now << '\t' << pair.first << '\t'
               << pair.second << '\t' << p.X() << '\t' << p.Y() << '\t' << p.Z() << std::endl;
      }
      seen_[pair] = now;
    }
  }

  physics::WorldPtr world_;
  std::ofstream trace_;
  std::map<std::pair<std::string, std::string>, double> seen_;
  event::ConnectionPtr connection_;
};
GZ_REGISTER_WORLD_PLUGIN(WarehouseContactTrace)
}
