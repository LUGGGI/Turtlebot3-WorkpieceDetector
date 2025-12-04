#include "../include/scan2position/bt_publish_point_node.hpp"
#include "behaviortree_ros2/plugins.hpp"

/// set message that is published on tick    
bool BTPublishPointNode::setMessage(ProductPositions& msg)
{
    BT::Expected<ProductPositions> product_positions = getInput<ProductPositions>("product_positions");
    if (!product_positions) {
        throw BT::RuntimeError("missing required input [product_positions]: ", product_positions.error());
    }
    msg = product_positions.value();
    RCLCPP_DEBUG(node_->get_logger(), "Publishing product_positions");
    return true;
}

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<BTPublishPointNode>("PublishPoint", params);
}