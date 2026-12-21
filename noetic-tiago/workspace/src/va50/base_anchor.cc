#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo {
class VA50BaseAnchor : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr) override {
    world_ = world;
    update_ = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &) { Anchor(); });
  }

 private:
  void Anchor() {
    if (joint_ || world_->SimTime().Double() < 0.5) return;
    auto robot = world_->ModelByName("tiago");
    if (!robot) return;
    auto base = robot->GetLink("base_footprint");
    if (!base) return;
    joint_ = world_->Physics()->CreateJoint("fixed", robot);
    joint_->SetName("va50_test_base_anchor");
    joint_->Load(physics::LinkPtr(), base, ignition::math::Pose3d::Zero);
    joint_->Init();
    std::cerr << "[VA50] TIAGo base fixed to the Gazebo world for pushing tests\n";
  }

  physics::WorldPtr world_;
  physics::JointPtr joint_;
  event::ConnectionPtr update_;
};
GZ_REGISTER_WORLD_PLUGIN(VA50BaseAnchor)
}
