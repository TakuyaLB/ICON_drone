#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace gazebo_actor_tracker
{

  // Added gz::sim::ISystemConfigure to the inheritance list
  class ActorTrackerPlugin : public gz::sim::System,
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

      // Grab the actor's name for unique topic publishing
      if (_sdf->HasElement("actor_name")) {
        this->actorName = _sdf->Get<std::string>("actor_name");
      } else {
        this->actorName = "actor_" + std::to_string(_entity);
      }

      // Advertise the pose topic
      this->pub = this->node.Advertise<gz::msgs::Pose>("/actor/" + this->actorName + "/pose");
    }

    void Update(const gz::sim::UpdateInfo& /*_info*/,
                gz::sim::EntityComponentManager& _ecm) override
    {

      // Pull the world pose of the actor from the ECM
      auto poseComp = _ecm.Component<gz::sim::components::WorldPose>(this->actorEntity);
      if (poseComp) {
        gz::msgs::Pose msg;
        gz::msgs::Set(&msg, poseComp->Data());
        this->pub.Publish(msg);
      }
    }

  private:
    gz::sim::Entity actorEntity;
    std::string actorName;
    gz::transport::Node node;
    gz::transport::Node::Publisher pub;
  };

} // namespace gazebo_actor_tracker

// Updated the macro to register ISystemConfigure along with ISystemUpdate
GZ_ADD_PLUGIN(
  gazebo_actor_tracker::ActorTrackerPlugin,
  gz::sim::System,
  gazebo_actor_tracker::ActorTrackerPlugin::ISystemConfigure,
  gazebo_actor_tracker::ActorTrackerPlugin::ISystemUpdate)