#include <chrono>
#include <cmath>
#include <gz/math/Box.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <mutex>
#include <queue>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Plane.hh>
#include <sdf/Sphere.hh>

namespace gazebo_actor_tracker
{
  struct PoseSnapshot {
    gz::math::Vector3d position;
    std::chrono::steady_clock::duration time;
  };

  class ActorTrackerBearingPlugin : public gz::sim::System,
                                    public gz::sim::ISystemConfigure,
                                    public gz::sim::ISystemUpdate
  {
  public:
    void Configure(const gz::sim::Entity& _entity,
                   const std::shared_ptr<const sdf::Element>& _sdf,
                   gz::sim::EntityComponentManager& _ecm,
                   gz::sim::EventManager& _eventMgr) override
    {
      this->actorEntity = _entity;

      if (_sdf->HasElement("actor_name")) {
        this->actorName = _sdf->Get<std::string>("actor_name");
      } else {
        this->actorName = "actor_" + std::to_string(_entity);
      }

      this->windowSize = 30;
      if (_sdf->HasElement("window_size")) {
        int val = _sdf->Get<int>("window_size");
        if (val > 1) this->windowSize = static_cast<size_t>(val);
      }

      this->pub = this->node.Advertise<gz::msgs::Odometry>("/actor/" + this->actorName + "/odom");
      this->bearingPub = this->node.Advertise<gz::msgs::Double>("/actor/" + this->actorName + "/bearing");

      std::string droneOdomTopic = "/model/x500_depth_0/odometry";
      if (_sdf->HasElement("drone_odom_topic")) {
        droneOdomTopic = _sdf->Get<std::string>("drone_odom_topic");
      }

      this->node.Subscribe(droneOdomTopic, &ActorTrackerBearingPlugin::OnDroneOdom, this);
    }

    void Update(const gz::sim::UpdateInfo& _info,
                gz::sim::EntityComponentManager& _ecm) override
    {
      if (_info.paused) return;

      auto poseComp = _ecm.Component<gz::sim::components::WorldPose>(this->actorEntity);
      if (!poseComp) return;

      gz::math::Pose3d currentPose = poseComp->Data();
      auto currentTime = _info.simTime;
      gz::math::Vector3d calculatedVelocity(0, 0, 0);

      // Thread-safe copy of drone pose
      gz::math::Pose3d localDronePose;
      {
        std::lock_guard<std::mutex> lock(this->poseMutex);
        localDronePose = this->dronePose;
      }

      // If drone pose isn't received yet, do nothing
      if (localDronePose.Pos() == gz::math::Vector3d::Zero) return;

      // 1. Check Occlusion Mathematically
      bool isOccluded = this->IsOccludedByGeometry(currentPose.Pos(), localDronePose.Pos(), _ecm);

      if (isOccluded) {
        return; // Target is hidden behind an obstacle, do not publish
      }

      // 2. Target is visible: Maintain Velocity Horizon
      this->history.push({currentPose.Pos(), currentTime});

      if (this->history.size() > 1) {
        const auto& oldest = this->history.front();
        std::chrono::duration<double> elapsed = currentTime - oldest.time;
        double dt = elapsed.count();
        if (dt > 0.0) {
          calculatedVelocity = (currentPose.Pos() - oldest.position) / dt;
        }
      }

      if (this->history.size() > this->windowSize) {
        this->history.pop();
      }

      // 3. Calculate Bearing relative to Drone
      gz::math::Vector3d vec_world = currentPose.Pos() - localDronePose.Pos();
      gz::math::Vector3d vec_local = localDronePose.Rot().Inverse() * vec_world;
      double bearing = std::atan2(vec_local.Y(), vec_local.X());

      // 4. Publish Bearing
      gz::msgs::Double bearingMsg;
      bearingMsg.set_data(bearing);
      this->bearingPub.Publish(bearingMsg);

      // 5. Publish Odometry
      gz::msgs::Odometry odomMsg;
      odomMsg.mutable_header()->mutable_stamp()->set_sec(
        std::chrono::duration_cast<std::chrono::seconds>(currentTime).count());
      odomMsg.mutable_header()->mutable_stamp()->set_nsec(
        std::chrono::duration_cast<std::chrono::nanoseconds>(currentTime).count() % 1000000000);

      gz::msgs::Set(odomMsg.mutable_pose(), currentPose);
      gz::msgs::Set(odomMsg.mutable_twist()->mutable_linear(), calculatedVelocity);

      this->pub.Publish(odomMsg);
    }

  private:
    gz::sim::Entity actorEntity;
    std::string actorName;
    gz::transport::Node node;
    gz::transport::Node::Publisher pub;
    gz::transport::Node::Publisher bearingPub;

    size_t windowSize;
    std::queue<PoseSnapshot> history;

    gz::math::Pose3d dronePose;
    std::mutex poseMutex;

  private:
    void OnDroneOdom(const gz::msgs::Odometry& _msg)
    {
      std::lock_guard<std::mutex> lock(this->poseMutex);
      this->dronePose = gz::msgs::Convert(_msg.pose());
    }

    // Helper: Mathematical Ray-AABB Intersection (Slab Method)
    bool IntersectAABB(const gz::math::Vector3d& start, const gz::math::Vector3d& dir, const gz::math::Vector3d& boxSize, double& t)
    {
      gz::math::Vector3d min = -boxSize / 2.0;
      gz::math::Vector3d max = boxSize / 2.0;
      double tmin = -1e9, tmax = 1e9;

      for (int i = 0; i < 3; ++i) {
        if (std::abs(dir[i]) < 1e-6) {
          if (start[i] < min[i] || start[i] > max[i]) return false;
        } else {
          double t1 = (min[i] - start[i]) / dir[i];
          double t2 = (max[i] - start[i]) / dir[i];
          if (t1 > t2) std::swap(t1, t2);
          if (t1 > tmin) tmin = t1;
          if (t2 < tmax) tmax = t2;
          if (tmin > tmax) return false;
        }
      }

      t = tmin;
      if (t < 0) {
        t = tmax;
        if (t < 0) return false;
      }
      return true;
    }

    // Mathematical Raycast using Entity Geometries
    bool IsOccludedByGeometry(const gz::math::Vector3d& _actorPos,
                              const gz::math::Vector3d& _dronePos,
                              gz::sim::EntityComponentManager& _ecm)
    {
      bool occluded = false;

      // Iterate through all physics collision objects in the world
      _ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity& _entity,
            const gz::sim::components::Collision*,
            const gz::sim::components::Geometry* _geomComp) -> bool {
          // Get absolute world position of the obstacle
          gz::math::Pose3d geomWorldPose = gz::sim::worldPose(_entity, _ecm);

          // Ignore collisions belonging to the drone itself or the actor itself
          if (geomWorldPose.Pos().Distance(_dronePos) < 1.0 ||
              geomWorldPose.Pos().Distance(_actorPos) < 1.0) {
            return true; // continue iterating
          }

          const sdf::Geometry& geom = _geomComp->Data();

          // Transform the ray into the obstacle's local coordinate frame
          gz::math::Vector3d localStart = geomWorldPose.Inverse().CoordPositionAdd(_dronePos);
          gz::math::Vector3d localEnd = geomWorldPose.Inverse().CoordPositionAdd(_actorPos);
          gz::math::Vector3d localDir = (localEnd - localStart).Normalize();
          double lineLength = localStart.Distance(localEnd);

          // Check intersection depending on geometry type
          if (geom.Type() == sdf::GeometryType::BOX) {
            double t = 0;
            if (this->IntersectAABB(localStart, localDir, geom.BoxShape()->Size(), t) && t <= lineLength) {
              occluded = true;
              return false; // Break loop, line of sight is broken
            }
          } else if (geom.Type() == sdf::GeometryType::CYLINDER) {
            double r = geom.CylinderShape()->Radius();
            double l = geom.CylinderShape()->Length();
            // Wrap the cylinder in an exact local bounding box
            gz::math::Vector3d cylSize(r * 2.0, r * 2.0, l);
            double t = 0;
            if (this->IntersectAABB(localStart, localDir, cylSize, t) && t <= lineLength) {
              occluded = true;
              return false;
            }
          } else if (geom.Type() == sdf::GeometryType::SPHERE) {
            double r = geom.SphereShape()->Radius();
            gz::math::Vector3d f = localStart; // sphere is at origin 0,0,0 locally
            double a = localDir.Dot(localDir);
            double b = 2.0 * f.Dot(localDir);
            double c = f.Dot(f) - (r * r);
            double discriminant = (b * b) - (4.0 * a * c);

            if (discriminant >= 0.0) {
              discriminant = std::sqrt(discriminant);
              double t1 = (-b - discriminant) / (2.0 * a);
              double t2 = (-b + discriminant) / (2.0 * a);
              if ((t1 >= 0.0 && t1 <= lineLength) || (t2 >= 0.0 && t2 <= lineLength)) {
                occluded = true;
                return false;
              }
            }
          }

          return true; // Geometry didn't block the ray, check the next one
        });

      return occluded;
    }
  };

} // namespace gazebo_actor_tracker

GZ_ADD_PLUGIN(
  gazebo_actor_tracker::ActorTrackerBearingPlugin,
  gz::sim::System,
  gazebo_actor_tracker::ActorTrackerBearingPlugin::ISystemConfigure,
  gazebo_actor_tracker::ActorTrackerBearingPlugin::ISystemUpdate)