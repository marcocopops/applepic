// Rolling resistance of the apples on the ground: the default engine of Gazebo (DART) has none.
//
// Same model as the training (MuJoCo, condim 6): a torque against the rotation, at most
//   rolling * N for the part around horizontal axes, torsional * N around the vertical one,
// with N the weight of the apple across the ground (a finger pressing on it is not counted), and both coefficients in metres. Below this limit the torque holds the
// apple still, so an apple at rest on a gentle slope stays there. Nothing is applied to an apple that does not touch the ground.
//
// The ground is a plane, the apples are made of spheres.
//
// World plugin: <prefix> of the apple models, <ground> model, <rolling>, <torsional>.
#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

namespace applepic
{
using gz::math::Vector3d;
namespace gzs = gz::sim;
namespace components = gz::sim::components;

class RollingResistance : public gzs::System, public gzs::ISystemConfigure, public gzs::ISystemPreUpdate
{
  struct Apple
  {
    gzs::Link link;
    std::vector<std::pair<Vector3d, double>> balls;      // centre in the link, radius
    double mass{0};
    double inertia{0};      // about the contact point
    Vector3d holding;       // part of the torque that remembers the load, so that nothing creeps on a slope
  };

  public: void Configure(const gzs::Entity &_world, const std::shared_ptr<const sdf::Element> &_sdf,
                         gzs::EntityComponentManager &_ecm, gzs::EventManager &) override
  {
    this->prefix = _sdf->Get<std::string>("prefix", "apple_").first;
    this->ground = _sdf->Get<std::string>("ground", "ground").first;
    this->rolling = _sdf->Get<double>("rolling", 0.0).first;
    this->torsional = _sdf->Get<double>("torsional", 0.0).first;
    if (auto gravity = _ecm.ComponentData<components::Gravity>(_world))
      this->gravity = *gravity;
  }

  public: void PreUpdate(const gzs::UpdateInfo &_info, gzs::EntityComponentManager &_ecm) override
  {
    if (_info.paused || _info.dt <= std::chrono::steady_clock::duration::zero())
      return;
    if (_info.iterations % 20 == 0 || this->apples.empty())
      this->FindApples(_ecm);
    const double dt = std::chrono::duration<double>(_info.dt).count();

    for (auto it = this->apples.begin(); it != this->apples.end();)
    {
      if (!_ecm.HasEntity(it->first))
      {
        it = this->apples.erase(it);
        continue;
      }
      this->Brake(it->second, dt, _ecm);
      ++it;
    }
  }

  private: void FindApples(gzs::EntityComponentManager &_ecm)
  {
    std::vector<gzs::Entity> found;
    _ecm.Each<components::Model, components::Name>(
      [&](const gzs::Entity &_entity, const components::Model *, const components::Name *_name)
      {
        if (_name->Data() == this->ground)
        {
          const auto pose = gzs::worldPose(_entity, _ecm);
          this->origin = pose.Pos();
          this->normal = pose.Rot().RotateVector(Vector3d::UnitZ);
        }
        else if (_name->Data().rfind(this->prefix, 0) == 0 && !this->apples.count(_entity))
          found.push_back(_entity);
        return true;
      });
    for (auto entity : found)
    {
      Apple apple;
      auto links = gzs::Model(entity).Links(_ecm);
      if (links.empty())
        continue;
      apple.link = gzs::Link(links.front());
      auto inertial = apple.link.WorldInertial(_ecm);
      for (auto collision : apple.link.Collisions(_ecm))
      {
        auto geometry = _ecm.Component<components::Geometry>(collision);
        auto pose = _ecm.Component<components::Pose>(collision);
        if (geometry && pose && geometry->Data().SphereShape())
          apple.balls.emplace_back(pose->Data().Pos(), geometry->Data().SphereShape()->Radius());
      }
      if (!inertial || apple.balls.empty())
        continue;
      apple.mass = inertial->MassMatrix().Mass();
      const auto moments = inertial->MassMatrix().PrincipalMoments();
      apple.inertia = (moments.X() + moments.Y() + moments.Z()) / 3;
      apple.link.EnableVelocityChecks(_ecm);
      this->apples.emplace(entity, apple);
    }
  }

  /// Lowest point of the apple when it touches the ground, nothing otherwise. Computed from its spheres: reading the contacts of Gazebo
  /// for thirty apples costs a third of the speed of the simulation.
  private: std::optional<Vector3d> Touch(const Apple &_apple, const gz::math::Pose3d &_link) const
  {
    std::optional<Vector3d> lowest;
    double least = TOUCHING;
    for (const auto &ball : _apple.balls)
    {
      const Vector3d centre = _link.CoordPositionAdd(ball.first);
      const double gap = this->normal.Dot(centre - this->origin) - ball.second;
      if (gap < least)
      {
        least = gap;
        lowest = centre - this->normal * ball.second;
      }
    }
    return lowest;
  }

  private: void Brake(Apple &_apple, double _dt, gzs::EntityComponentManager &_ecm) const
  {
    auto pose = _apple.link.WorldPose(_ecm);
    auto spin = _apple.link.WorldAngularVelocity(_ecm);
    auto point = pose ? this->Touch(_apple, *pose) : std::nullopt;
    if (!spin || !point)
    {
      _apple.holding = Vector3d::Zero;
      return;
    }
    const double force = _apple.mass * std::abs(this->gravity.Dot(this->normal));
    // Torque that would stop the apple in a few steps, plus the one that already balances its load.
    const double lever = (pose->Pos() - *point).Length();
    const double inertia = _apple.inertia + _apple.mass * lever * lever;
    const Vector3d braking = *spin * (-0.2 * inertia / _dt);
    _apple.holding += *spin * (-0.02 * inertia / _dt);
    const Vector3d wanted = _apple.holding + braking;
    const Vector3d torque = this->Limited(wanted, force);
    if (torque != wanted)
      _apple.holding = this->Limited(_apple.holding, force);
    _apple.link.AddWorldWrench(_ecm, Vector3d::Zero, torque);
  }

  private: Vector3d Limited(const Vector3d &_torque, double _force) const
  {
    const double roll = std::hypot(_torque.X(), _torque.Y());
    const double scale = roll > this->rolling * _force ? this->rolling * _force / roll : 1.0;
    const double most = this->torsional * _force;
    return {_torque.X() * scale, _torque.Y() * scale, std::clamp(_torque.Z(), -most, most)};
  }

  private: std::string prefix, ground;
  private: static constexpr double TOUCHING{0.001};      // m
  private: double rolling{0}, torsional{0};
  private: Vector3d gravity{0, 0, -9.8}, origin{0, 0, 0}, normal{0, 0, 1};
  private: std::map<gzs::Entity, Apple> apples;
};
}  // namespace applepic

GZ_ADD_PLUGIN(applepic::RollingResistance, gz::sim::System, applepic::RollingResistance::ISystemConfigure,
              applepic::RollingResistance::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(applepic::RollingResistance, "applepic::RollingResistance")
