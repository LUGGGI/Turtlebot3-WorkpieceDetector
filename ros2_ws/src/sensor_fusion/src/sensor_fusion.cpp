#include <memory>
#include <vector>
#include <string>
#include <fstream>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "turtlebot_interfaces/msg/product_positions.hpp"
#include "turtlebot_interfaces/msg/detection_boxes.hpp"
#include "turtlebot_interfaces/msg/detection_box.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"

#include "behaviortree_ros2/plugins.hpp"

#include "../include/sensor_fusion/bt_get_detection_boxes_srv_client.hpp"

#define PRODUCT_COLORS {"RED", "BLUE", "WHITE", "COLOR_UNKNOWN"}
#define MIN_CONFIDENCE 0.80

#define CAMERA_FOV 62.2 // degrees
#define CAMERA_RESOLUTION_X 1640
#define ANGLE_INCREMENT (CAMERA_FOV / CAMERA_RESOLUTION_X)
#define ANGLE_CENTER (CAMERA_FOV / 2)

#define CAMERA_OFFSET_X 0.08 // meters
#define MAX_ANGLE_DEVIATION 5.0 // degrees


using namespace turtlebot_interfaces::msg;
using namespace geometry_msgs::msg;

/// @brief ProductPosition, this class will hold the date of a detected product
struct CombinedProductData {
  Point position;
  std::string color;
  DetectionBox detection_box;
};

class CombineProductPositionData : public BT::SyncActionNode
{
  public:
    CombineProductPositionData(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, config), node_(params.nh)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::OutputPort<Point>("product_point", "The positions of the selected product"),
        BT::InputPort<std::string>("product_color", "The color of the product to select"),
        BT::InputPort<DetectionBoxes>("detection_boxes", "The detection boxes of the detected products"),
        BT::InputPort<ProductPositions>("product_positions", "The positions of the detected products"),
      };
    }

    BT::NodeStatus tick() override
    {
      // get inputs
      ProductPositions product_positions;
      DetectionBoxes detection_boxes;
      std::string product_color;
      getInput("product_positions", product_positions);
      getInput("detection_boxes", detection_boxes);
      getInput("product_color", product_color);

      if (!check_product_color(product_color)) {
        throw BT::RuntimeError("invalid product color for input [product_color]: ", product_color);
      }

      // process data

      // filter detection boxes with confidence below the minimum confidence
      // detection_boxes = filter_detection_boxes(detection_boxes);

      // get the combined products data
      std::vector<CombinedProductData> combined_products = combine_product_data(product_positions, detection_boxes);

      // remove duplicates
      remove_duplicates(combined_products);

      Point product_point;
      try {
        // select the product with the given color
        product_point = select_product(combined_products, product_color);
      }
      catch (const BT::RuntimeError& e) {
        RCLCPP_ERROR(node_->get_logger(), e.what());
        return BT::NodeStatus::FAILURE;
      }
      
      // set output
      setOutput("product_point", product_point);
      return BT::NodeStatus::SUCCESS;
    }


  private:
    rclcpp::Node::SharedPtr node_;

    /// @brief check if the product color is valid
    /// @param product_color (std::string) the color of the product
    /// @return True if the product color is valid, False otherwise
    bool check_product_color(std::string product_color)
    {
      for (auto color : PRODUCT_COLORS) {
        if (color == product_color) {
          return true;
        }
      }
      return false;
    }

    /// @brief remove detection boxes with confidence below the minimum confidence
    /// @param detection_boxes (DetectionBoxes) the detection boxes to filter
    /// @return (DetectionBoxes) the filtered detection boxes
    DetectionBoxes filter_detection_boxes(DetectionBoxes detection_boxes)
    {
      DetectionBoxes filtered_boxes;
      for (auto box : detection_boxes.boxes) {
        if (box.confidence >= MIN_CONFIDENCE) {
          filtered_boxes.boxes.push_back(box);
        }
      }
      filtered_boxes.num_boxes = filtered_boxes.boxes.size();
      return filtered_boxes;
    }
    
    /// @brief get the product color from the detection box name
    /// @param detection_box_name (std::string) the name of the detection box
    /// @return the color of the product
    /// @throw BT::RuntimeError if the product color is invalid
    std::string get_product_color_from_name(std::string detection_box_name)
    {
      // color is the first part of the detection box name
      std::string color = detection_box_name.substr(0, detection_box_name.find(" "));
      // and make it uppercase
      std::transform(color.begin(), color.end(), color.begin(), ::toupper);
      if (!check_product_color(color)) {
        throw BT::RuntimeError("invalid product color in detection box name: ", color);
      }
      return color;
    }

    /// @brief combine the product positions and detection boxes
    /// @param product_positions (ProductPositions) the positions of the detected products
    /// @param detection_boxes (DetectionBoxes) the detection boxes of the detected products
    /// @return (std::vector<CombinedProductData>) list of combined products data
    /// @details if the number of positions and boxes are the same they are sorted by x and combined this way, detection boxes with invalid names are skipped
    std::vector<CombinedProductData> combine_product_data(ProductPositions product_positions, DetectionBoxes detection_boxes)
    {
      RCLCPP_DEBUG(node_->get_logger(), "product_positions_num %d, detection_boxes_num %d", product_positions.num_positions, detection_boxes.num_boxes);
      std::vector<CombinedProductData> combined_products;

      // sort the product_positions by x
      std::sort(product_positions.positions.begin(), product_positions.positions.end(), [](Point a, Point b) {
        return a.x < b.x;
      });
      // sort the detection_boxes by x
      std::sort(detection_boxes.boxes.begin(), detection_boxes.boxes.end(), [](DetectionBox a, DetectionBox b) {
        return a.x_position < b.x_position;
      });

      std::vector<float> boxes_angle;

      // calculate the angle of the detection boxes
      for (auto box : detection_boxes.boxes) {
        boxes_angle.push_back(ANGLE_INCREMENT * box.x_position - ANGLE_CENTER);
        RCLCPP_INFO(node_->get_logger(), "Detection box: %s at angle: %.1f°", box.name.c_str(), boxes_angle.back());
      }

      // calculate the angle of the product position
      for (auto position : product_positions.positions) {
        float angle = -(atan2(position.y, position.x - CAMERA_OFFSET_X) * 180 / M_PI);
        // find the closest box to the position
        int closest_box_index = -1;
        float closest_box_angle = 1000;
        for (size_t i = 0; i < boxes_angle.size(); i++) {
          float diff = std::abs(boxes_angle[i] - angle);
          if (diff < closest_box_angle) {
            closest_box_angle = diff;
            closest_box_index = i;
          }
        }
        if (closest_box_angle > MAX_ANGLE_DEVIATION or closest_box_index == -1) {
          RCLCPP_WARN(node_->get_logger(), "No detection box found for product at x: %.4f, y: %.4f, angle: %.4f", position.x, position.y, angle);
          continue;
        }

        // create combined product data
        CombinedProductData product_data;
        product_data.position = position;
        product_data.detection_box = detection_boxes.boxes[closest_box_index];
        // get the color of the product from the detection box name
        try {
          product_data.color = get_product_color_from_name(product_data.detection_box.name);
        }
        catch (const BT::RuntimeError& e) {
          RCLCPP_ERROR(node_->get_logger(), e.what());
          continue;
        }
        combined_products.push_back(product_data);
        RCLCPP_INFO(node_->get_logger(), "Combined product: %s at x: %.4f, y: %.4f, angle: %.4f", product_data.color.c_str(), product_data.position.x, product_data.position.y, angle);
      }

      return combined_products;
    }


    /// @brief check if any combined products use the same detection box. If so remove the one with the lower confidence.
    /// @param combined_products (std::vector<CombinedProductData>&) the combined products data
    void remove_duplicates(std::vector<CombinedProductData>& combined_products)
    {
      for (size_t i = 0; i < combined_products.size(); i++) {
        for (size_t j = i + 1; j < combined_products.size(); j++) {
          if (combined_products[i].detection_box.x_position == combined_products[j].detection_box.x_position) {
            if (combined_products[i].detection_box.confidence < combined_products[j].detection_box.confidence) {
              combined_products.erase(combined_products.begin() + i);
            }
            else {
              combined_products.erase(combined_products.begin() + j);
            }
          }
        }
      }
    }


    /// @brief select the product from the combined products with the given color
    /// @param combined_products (std::vector<CombinedProductData>) the combined products data
    /// @param product_color (std::string) the color of the product to select
    /// @return (Point) the position of the selected product
    /// @throw BT::RuntimeError if a product with the given color is not found
    Point select_product(std::vector<CombinedProductData> combined_products, std::string product_color)
    {
      RCLCPP_INFO(node_->get_logger(), "Selecting product with color: %s", product_color.c_str());
        
      for (auto product : combined_products) {
        if (product.color == product_color) {
          RCLCPP_INFO(node_->get_logger(), "Selected product: %s at x: %.4f, y: %.4f", product.color.c_str(), product.position.x, product.position.y);
          return product.position;
        }
      }
      throw BT::RuntimeError("product with color not found: ", product_color);
    }

};


template <typename T>
class QueueValues : public BT::SyncActionNode
{
  public:
    QueueValues(const std::string& name, const BT::NodeConfiguration& config)
    : BT::SyncActionNode(name, config)
    {
      auto raw_port = getRawPortValue("queue");
      if(!isBlackboardPointer(raw_port)){
        convertFromString(raw_port);
      } else {
        auto expected = getInput<BT::StringView>("queue");
        if (!expected) {
          throw BT::RuntimeError("The queue port must be a static string. Error: ", expected.error());
        }
        convertFromString(BT::StringView(expected.value()));
      }
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<BT::StringView>("queue", "The queue of values to output, will loop through the values"),
        BT::OutputPort<T>("value")
      };
    }

    BT::NodeStatus tick() override
    {
      if(current_queue_.empty()){
        current_queue_ = static_queue_;
      }
      
      setOutput("value", current_queue_.back());
      current_queue_.pop_back();
      return BT::NodeStatus::SUCCESS;
    }
  private:
    std::vector<T> current_queue_;
    std::vector<T> static_queue_;

    void convertFromString(BT::StringView str)
    {
      auto parts = BT::splitString(str, ';');
      for(const BT::StringView& part : parts)
      {
        static_queue_.push_back(BT::convertFromString<T>(part));
      }
    }
};


// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<CombineProductPositionData>("SFCombineProductPositionData", params);
  factory.registerNodeType<QueueValues<double>>("QueueDouble");
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;
  
  auto sensor_fusion_node = rclcpp::Node::make_shared("SensorFusion");
  BT::RosNodeParams params(sensor_fusion_node);

  factory.registerNodeType<CombineProductPositionData>("SFCombineProductPositionData", params);
  // factory.registerNodeType<GetDetectionBoxesClient>("SFDetectionBoxesClient", params);
  factory.registerNodeType<QueueValues<double>>("QueueDouble");


  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/sensor_fusion/src/bt_sensor_fusion_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/sensor_fusion_tree.xml");

  tree.tickWhileRunning();

  return 0;
}
