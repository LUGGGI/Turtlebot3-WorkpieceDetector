#include "../include/sensor_fusion/bt_get_detection_boxes_srv_client.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool GetDetectionBoxesClient::setGoal(RosActionNode::Goal& goal)
{
  // Populate the request here if needed
  goal.structure_needs_at_least_one_member = true;
  return true;
}

BT::NodeStatus GetDetectionBoxesClient::onResultReceived(const WrappedResult& wr)
{
  if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
    if (wr.result->num_boxes == 0) {
      RCLCPP_INFO(logger(), "No detection boxes received");
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_ERROR(logger(), "GetDetectionBoxes service failed");
    return BT::NodeStatus::FAILURE;
  }

  auto result = wr.result;
  auto detection_boxes = turtlebot_interfaces::msg::DetectionBoxes();
  detection_boxes.boxes = result->boxes;
  for (auto box : detection_boxes.boxes) {
    RCLCPP_INFO(logger(), "Received detection box: %s at x: %.0f, y: %.0f, confidence: %.2f", box.name.c_str(), box.x_position, box.y_position, box.confidence);
  }
  setOutput("detection_boxes", detection_boxes);
  return BT::NodeStatus::SUCCESS;
}

/// Currently, the feedback message is not used
BT::NodeStatus GetDetectionBoxesClient::onFeedback(const std::shared_ptr<const Feedback> feedback)
{
  // RCLCPP_INFO(logger(), "Feedback: %s", feedback->feedback_msg.c_str());
  feedback->structure_needs_at_least_one_member;
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GetDetectionBoxesClient::onFailure(BT::ActionNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "GetDetectionBoxes service failed with error code %d", error);
  return BT::NodeStatus::FAILURE;
}

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<GetDetectionBoxesClient>("SFDetectionBoxesClient", params);
}