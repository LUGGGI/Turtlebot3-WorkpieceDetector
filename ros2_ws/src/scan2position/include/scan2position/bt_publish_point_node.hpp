#ifndef SCAN2POSITION_BT_PUBLISH_POINT_NODE_HPP_
#define SCAN2POSITION_BT_PUBLISH_POINT_NODE_HPP_

#include "turtlebot_interfaces/msg/product_positions.hpp"
#include "behaviortree_ros2/bt_topic_pub_node.hpp"

using namespace turtlebot_interfaces::msg;
/// @brief PublishPointBTNode, this class will publish a list of product positions
class BTPublishPointNode : public BT::RosTopicPubNode<ProductPositions>
{
    public:
        BTPublishPointNode(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
            : BT::RosTopicPubNode<ProductPositions>(name, config, params)
        {
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<std::string>("topic_name", "The topic to publish to"),
                BT::InputPort<ProductPositions>("product_positions", "The positions to publish")
            };
        }

        bool setMessage(ProductPositions& msg) override;
};

#endif  // SCAN2POSITION_BT_PUBLISH_POINT_NODE_HPP_