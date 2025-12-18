#include <functional>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "detection_interfaces/action/get_workpiece_position.hpp"
#include "detection_interfaces/action/scan2_position.hpp"
#include "detection_interfaces/action/det_get_boxes.hpp"

#include "detection_interfaces/msg/product_positions.hpp"
#include "detection_interfaces/msg/detection_boxes.hpp"
#include "detection_interfaces/msg/detection_box.hpp"

#define PRODUCT_COLORS {"RED", "BLUE", "WHITE", "COLOR_UNKNOWN"}
#define MIN_CONFIDENCE 0.80

#define CAMERA_FOV 62.2 // degrees
#define CAMERA_RESOLUTION_X 1640
#define ANGLE_INCREMENT (CAMERA_FOV / CAMERA_RESOLUTION_X)
#define ANGLE_CENTER (CAMERA_FOV / 2)

#define CAMERA_OFFSET_X 0.08    // meters
#define MAX_ANGLE_DEVIATION 5.0 // degrees

using namespace detection_interfaces::msg;
using namespace geometry_msgs::msg;

/// @brief A simple Generic Action Client
/// @param node_name action client node name
/// @param action_name the name of the action to connect to
/// @param options Additional options to control creation of the node.
template <typename ActionT>
class GenericActionClient : public rclcpp::Node
{
public:
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  explicit GenericActionClient(const std::string &node_name, const std::string &action_name, const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node(node_name, options), action_name_(action_name)
  {
    // Initialize action client
    this->action_client_ = rclcpp_action::create_client<ActionT>(this, action_name_);
  }

  // Public class methods

  /// @brief Send a goal to the action server and wait for the result
  /// @param goal_msg The goal message to send
  /// @return True if the goal was successful, false otherwise
  bool send_goal(const typename ActionT::Goal &goal_msg)
  {
    if (!this->action_client_->wait_for_action_server(std::chrono::seconds(10)))
    {
      RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
      return false;
    }

    RCLCPP_INFO(this->get_logger(), "Sending goal");

    auto goal_handle_future = this->action_client_->async_send_goal(goal_msg);

    // You can choose to wait for the result here
    auto goal_handle = goal_handle_future.get();

    if (!goal_handle)
    {
      RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");

    auto result_future = this->action_client_->async_get_result(goal_handle);
    auto result = result_future.get();

    switch (result.code)
    {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "Goal succeeded!");
      result_ = result.result;
      return true;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
      return false;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
      return false;
    default:
      RCLCPP_ERROR(this->get_logger(), "Unknown result code");
      return false;
    }
  }

  /// @brief Get the result of the action
  /// @return The result message
  std::shared_ptr<typename ActionT::Result> get_result() const
  {
    return result_;
  }

private:
  std::string action_name_;
  typename rclcpp_action::Client<ActionT>::SharedPtr action_client_;
  std::shared_ptr<typename ActionT::Result> result_;
};

/// @brief ProductPosition, this class will hold the date of a detected product
struct CombinedProductData
{
  Point position;
  std::string color;
  DetectionBox detection_box;
};

class SensorFusion : public rclcpp::Node
{
public:
  using GetCameraDetections = detection_interfaces::action::DetGetBoxes;

  using GetLidarDetections = detection_interfaces::action::Scan2Position;

  explicit SensorFusion(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("sensor_fusion_node", options)
  {
    // Initialize action clients
    camera_client_ = std::make_shared<GenericActionClient<GetCameraDetections>>("camera_client_node", "detection_get_boxes", options);
    lidar_client_ = std::make_shared<GenericActionClient<GetLidarDetections>>("lidar_client_node", "scan2position", options);
  }

  // Public class methods

  /// @brief Get the workpiece position of the given product color
  /// @param product_color (std::string) the color of the product
  /// @return (Point) the position of the workpiece
  /// @throw std::runtime_error if the product color is invalid or no product of the given color is found
  Point get_workpiece_position(std::string product_color)
  {
    // Running get_camera_detections and get_lidar_detections in parallel threads and wait for both to finish
    RCLCPP_DEBUG(this->get_logger(), "Starting parallel detection retrieval...");
    std::thread camera_thread([this]()
                              {
        RCLCPP_DEBUG(this->get_logger(), "Getting camera detections...");
        this->get_camera_detections(); });
    std::thread lidar_thread([this]()
                             {
        RCLCPP_DEBUG(this->get_logger(), "Getting lidar detections...");
        this->get_lidar_detections(); });
    camera_thread.join();
    lidar_thread.join();

    // Checking color of workpiece in camera detections
    if (!check_product_color(product_color))
    {
      RCLCPP_ERROR(this->get_logger(), "Invalid product color: %s", product_color.c_str());
      throw std::runtime_error("invalid product color: " + product_color);
    }

    // Filter detection boxes by minimum confidence
    DetectionBoxes filtered_boxes = filter_detection_boxes(camera_detections_);

    // Combine the product positions and detection boxes
    std::vector<CombinedProductData> combined_products = combine_product_data(lidar_detections_, filtered_boxes);

    // remove_duplicates
    remove_duplicates(combined_products);

    Point product_point;
    // select the product with the given color
    product_point = select_product(combined_products, product_color);

    return product_point;
  }

private:
  // Private class variables

  std::shared_ptr<GenericActionClient<GetCameraDetections>> camera_client_;
  std::shared_ptr<GenericActionClient<GetLidarDetections>> lidar_client_;

  DetectionBoxes camera_detections_;
  ProductPositions lidar_detections_;

  // Private class methods

  void get_camera_detections()
  {
    auto goal_msg = GetCameraDetections::Goal();
    camera_client_->send_goal(goal_msg);
    auto result = camera_client_->get_result();
    DetectionBoxes detection_boxes = DetectionBoxes();
    detection_boxes.num_boxes = result->num_boxes;
    detection_boxes.boxes = result->boxes;
    camera_detections_ = detection_boxes;
  }

  void get_lidar_detections()
  {
    auto goal_msg = GetLidarDetections::Goal();
    goal_msg.max_number_of_samples = 10;
    lidar_client_->send_goal(goal_msg);
    auto result = lidar_client_->get_result();
    lidar_detections_ = result->product_positions;
  }

  /// @brief check if the product color is valid
  /// @param product_color (std::string) the color of the product
  /// @return True if the product color is valid, False otherwise
  bool check_product_color(std::string product_color)
  {
    for (auto color : PRODUCT_COLORS)
    {
      if (color == product_color)
      {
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
    for (auto box : detection_boxes.boxes)
    {
      if (box.confidence >= MIN_CONFIDENCE)
      {
        filtered_boxes.boxes.push_back(box);
      }
    }
    filtered_boxes.num_boxes = filtered_boxes.boxes.size();
    return filtered_boxes;
  }

  /// @brief get the product color from the detection box name
  /// @param detection_box_name (std::string) the name of the detection box
  /// @return the color of the product
  /// @throw std::runtime_error if the product color is invalid
  std::string get_product_color_from_name(std::string detection_box_name)
  {
    // color is the first part of the detection box name
    std::string color = detection_box_name.substr(0, detection_box_name.find(" "));
    // and make it uppercase
    std::transform(color.begin(), color.end(), color.begin(), ::toupper);
    if (!check_product_color(color))
    {
      throw std::runtime_error("invalid product color in detection box name: " + color);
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
    RCLCPP_DEBUG(this->get_logger(), "product_positions_num %d, detection_boxes_num %d", product_positions.num_positions, detection_boxes.num_boxes);
    std::vector<CombinedProductData> combined_products;

    // sort the product_positions by x
    std::sort(product_positions.positions.begin(), product_positions.positions.end(), [](Point a, Point b)
              { return a.x < b.x; });
    // sort the detection_boxes by x
    std::sort(detection_boxes.boxes.begin(), detection_boxes.boxes.end(), [](DetectionBox a, DetectionBox b)
              { return a.x_position < b.x_position; });

    std::vector<float> boxes_angle;

    // calculate the angle of the detection boxes
    for (auto box : detection_boxes.boxes)
    {
      boxes_angle.push_back(ANGLE_INCREMENT * box.x_position - ANGLE_CENTER);
      RCLCPP_INFO(this->get_logger(), "Detection box: %s at angle: %.1f°", box.name.c_str(), boxes_angle.back());
    }

    // calculate the angle of the product position
    for (auto position : product_positions.positions)
    {
      float angle = -(atan2(position.y, position.x - CAMERA_OFFSET_X) * 180 / M_PI);
      // find the closest box to the position
      int closest_box_index = -1;
      float closest_box_angle = 1000;
      for (size_t i = 0; i < boxes_angle.size(); i++)
      {
        float diff = std::abs(boxes_angle[i] - angle);
        if (diff < closest_box_angle)
        {
          closest_box_angle = diff;
          closest_box_index = i;
        }
      }
      if (closest_box_angle > MAX_ANGLE_DEVIATION or closest_box_index == -1)
      {
        RCLCPP_WARN(this->get_logger(), "No detection box found for product at x: %.4f, y: %.4f, angle: %.4f", position.x, position.y, angle);
        continue;
      }

      // create combined product data
      CombinedProductData product_data;
      product_data.position = position;
      product_data.detection_box = detection_boxes.boxes[closest_box_index];
      // get the color of the product from the detection box name
      try
      {
        product_data.color = get_product_color_from_name(product_data.detection_box.name);
      }
      catch (const std::runtime_error &e)
      {
        RCLCPP_ERROR(this->get_logger(), e.what());
        continue;
      }
      combined_products.push_back(product_data);
      RCLCPP_INFO(this->get_logger(), "Combined product: %s at x: %.4f, y: %.4f, angle: %.4f", product_data.color.c_str(), product_data.position.x, product_data.position.y, angle);
    }

    return combined_products;
  }

  /// @brief check if any combined products use the same detection box. If so remove the one with the lower confidence.
  /// @param combined_products (std::vector<CombinedProductData>&) the combined products data
  void remove_duplicates(std::vector<CombinedProductData> &combined_products)
  {
    for (size_t i = 0; i < combined_products.size(); i++)
    {
      for (size_t j = i + 1; j < combined_products.size(); j++)
      {
        if (combined_products[i].detection_box.x_position == combined_products[j].detection_box.x_position)
        {
          if (combined_products[i].detection_box.confidence < combined_products[j].detection_box.confidence)
          {
            combined_products.erase(combined_products.begin() + i);
          }
          else
          {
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
  /// @throw std::runtime_error if a product with the given color is not found
  Point select_product(std::vector<CombinedProductData> combined_products, std::string product_color)
  {
    RCLCPP_INFO(this->get_logger(), "Selecting product with color: %s", product_color.c_str());

    for (auto product : combined_products)
    {
      if (product.color == product_color)
      {
        RCLCPP_INFO(this->get_logger(), "Selected product: %s at x: %.4f, y: %.4f", product.color.c_str(), product.position.x, product.position.y);
        return product.position;
      }
    }
    throw std::runtime_error("product with color not found: " + product_color);
  }
};

class GetWorkpiecePositionActionServer : public rclcpp::Node
{
public:
  using GetWorkpiecePosition = detection_interfaces::action::GetWorkpiecePosition;
  using GoalHandleGetWorkpiecePosition = rclcpp_action::ServerGoalHandle<GetWorkpiecePosition>;

  explicit GetWorkpiecePositionActionServer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("get_workpiece_position_action_server", options)
  {
    using namespace std::placeholders;

    this->action_server_ = rclcpp_action::create_server<GetWorkpiecePosition>(
        this,
        "get_workpiece_position",
        std::bind(&GetWorkpiecePositionActionServer::handle_goal, this, _1, _2),
        std::bind(&GetWorkpiecePositionActionServer::handle_cancel, this, _1),
        std::bind(&GetWorkpiecePositionActionServer::handle_accepted, this, _1));

    RCLCPP_INFO(this->get_logger(), "GetWorkpiecePosition Action Server Started!");

    sensor_fusion_ = std::make_shared<SensorFusion>(options);
  }

private:
  rclcpp_action::Server<GetWorkpiecePosition>::SharedPtr action_server_;

  std::shared_ptr<SensorFusion> sensor_fusion_;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID &uuid,
      std::shared_ptr<const GetWorkpiecePosition::Goal> goal)
  {
    RCLCPP_INFO(this->get_logger(), "Getting position of workpiece with color %s", goal->color.c_str());
    (void)uuid;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleGetWorkpiecePosition> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleGetWorkpiecePosition> goal_handle)
  {
    using namespace std::placeholders;
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{std::bind(&GetWorkpiecePositionActionServer::execute, this, _1), goal_handle}.detach();
  }

  void execute(const std::shared_ptr<GoalHandleGetWorkpiecePosition> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Executing goal");

    const auto goal = goal_handle->get_goal();
    std::string color = goal->color;

    // auto feedback = std::make_shared<GetWorkpiecePosition::Feedback>();

    auto result = std::make_shared<GetWorkpiecePosition::Result>();

    try
    {
      Point position = sensor_fusion_->get_workpiece_position(color);
      result->position = position;
      RCLCPP_INFO(this->get_logger(), "Workpiece position found at x: %.4f, y: %.4f", position.x, position.y);
      goal_handle->succeed(result);
    }
    catch (const std::runtime_error &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to get workpiece position: %s", e.what());
      goal_handle->abort(result);
      return;
    }
  }
}; // class GetWorkpiecePositionActionServer

RCLCPP_COMPONENTS_REGISTER_NODE(GetWorkpiecePositionActionServer)