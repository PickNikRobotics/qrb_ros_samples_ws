#include <behaviortree_cpp/bt_factory.h>
#include <moveit_pro_behavior_interface/behavior_context.hpp>
#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>

#include <qrb_behaviors/get_detections_2d_from_qrb_yolo.hpp>
#include <qrb_behaviors/get_target_peopson_from_qrb_reid.hpp>

#include <pluginlib/class_list_macros.hpp>

namespace qrb_behaviors
{
class QrbBehaviorsLoader : public moveit_pro::behaviors::SharedResourcesNodeLoaderBase
{
public:
  void registerBehaviors(BT::BehaviorTreeFactory& factory,
    [[maybe_unused]] const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources) override
  {
    moveit_pro::behaviors::registerBehavior<get_detections_2d_from_qrb_yolo::GetDetections2DFromQrbYolo>(factory, "GetDetections2DFromQrbYolo", shared_resources);
    moveit_pro::behaviors::registerBehavior<get_target_peopson_from_qrb_reid::GetTargetPersonFromQrbReid>(factory, "GetTargetPersonFromQrbReid", shared_resources);
    
  }
};
}  // namespace qrb_yolo_behavior

PLUGINLIB_EXPORT_CLASS(qrb_behaviors::QrbBehaviorsLoader,
                       moveit_pro::behaviors::SharedResourcesNodeLoaderBase);
