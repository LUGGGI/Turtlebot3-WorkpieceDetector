#ifndef SENSOR_FUSION_BT_GET_DETECTION_BOXES_SRV_CLIENT_HPP_
#define SENSOR_FUSION_BT_GET_DETECTION_BOXES_SRV_CLIENT_HPP_

#include <behaviortree_ros2/bt_action_node.hpp>
#include "turtlebot_interfaces/action/det_get_boxes.hpp"
#include "turtlebot_interfaces/msg/detection_boxes.hpp"

/// @brief GetDetectionBoxesClient, this class will call the GetDetectionBoxes service
class GetDetectionBoxesClient : public BT::RosActionNode<turtlebot_interfaces::action::DetGetBoxes>
{
  public:
    GetDetectionBoxesClient(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
    : BT::RosActionNode<turtlebot_interfaces::action::DetGetBoxes>(name, config, params)
    {
      BT::RosActionNode<turtlebot_interfaces::action::DetGetBoxes>::setActionName("detection_get_boxes");
    }

    static BT::PortsList providedPorts()
    {
      return {
          BT::OutputPort<turtlebot_interfaces::msg::DetectionBoxes>("detection_boxes", "The received detection boxes") 
        };
    }

    bool setGoal(RosActionNode::Goal& goal) override;

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override;

    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

#endif  // SENSOR_FUSION_BT_GET_DETECTION_BOXES_SRV_CLIENT_HPP_
