#include <qrb_followme_behaviors/compute_follow_velocity.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <moveit_pro_behavior_interface/behavior_context.hpp>
#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace qrb_followme_behaviors
{
class QrbFollowmeBehaviorsLoader
  : public moveit_pro::behaviors::SharedResourcesNodeLoaderBase
{
public:
  void registerBehaviors(
    BT::BehaviorTreeFactory & factory,
    const std::shared_ptr<moveit_pro::behaviors::BehaviorContext> & shared_resources) override
  {
    moveit_pro::behaviors::registerBehavior<ComputeFollowVelocity>(
      factory, "ComputeFollowVelocity", shared_resources);
  }
};
}  // namespace qrb_followme_behaviors

PLUGINLIB_EXPORT_CLASS(
  qrb_followme_behaviors::QrbFollowmeBehaviorsLoader,
  moveit_pro::behaviors::SharedResourcesNodeLoaderBase)
