#include <cmath>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class FactoryShuttle : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    link_ = model->GetLink();
    start_ = link_->WorldPose().Pos();
    travel_ = sdf->Get<ignition::math::Vector3d>("travel");
    const double period = sdf->Get<double>("period");
    if (!(period > 0)) {
      gzerr << "Factory shuttle needs a positive period\n";
      return;
    }
    omega_ = 2.0 * M_PI / period;
    update_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo & info) {
        // Use elapsed simulation time even when loading a saved world snapshot.
        if (epoch_ < 0 || info.simTime.Double() < epoch_) {
          epoch_ = info.simTime.Double();
        }
        const double dt = link_->GetWorld()->Physics()->GetMaxStepSize();
        const double phase = omega_ * (info.simTime.Double() - epoch_ + dt);
        const auto target = start_ + travel_ * (0.5 - 0.5 * std::cos(phase));
        link_->SetLinearVel((target - link_->WorldPose().Pos()) / dt);
      });
  }

  void Reset() override { epoch_ = -1; }

private:
  physics::LinkPtr link_;
  ignition::math::Vector3d start_, travel_;
  double omega_{0};
  double epoch_{-1};
  event::ConnectionPtr update_;
};
GZ_REGISTER_MODEL_PLUGIN(FactoryShuttle)
}  // namespace gazebo
