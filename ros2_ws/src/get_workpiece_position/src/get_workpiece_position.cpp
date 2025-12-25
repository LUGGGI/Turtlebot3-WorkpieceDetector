#include <functional>
#include <memory>
#include <thread>
#include <future>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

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

#define CAMERA_DETECTOR_WITH_TEST_IMG true

using namespace detection_interfaces::msg;
using namespace geometry_msgs::msg;

/// @brief Generic action client for sending goals and receiving results
/// @tparam ActionT The action type
template <typename ActionT>
class GenericActionClient : public rclcpp::Node
{
public:
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  /// @brief Constructor for the GenericActionClient
  /// @param client_name The name of the action client used for logging and identification
  /// @param action_name The name of the action server to connect to
  /// @param node The node to use for the action client, has to be node running with an multi-threaded executor
  /// @param cb_group The callback group to use for the action client should be MutuallyExclusive
  explicit GenericActionClient(const std::string &client_name, const std::string &action_name, const std::shared_ptr<rclcpp::Node> &node, rclcpp::CallbackGroup::SharedPtr cb_group)
      : Node(client_name, node->get_node_options()), client_name_(client_name), action_name_(action_name)
  {
    RCLCPP_INFO(this->get_logger(), "Action Client initializing for action: %s", action_name_.c_str());

    this->action_client_ = rclcpp_action::create_client<ActionT>(node, action_name_, cb_group);
    RCLCPP_INFO(this->get_logger(), "Action Client initialized.");
  }

  std::shared_future<typename GoalHandle::Result> send_goal(const typename ActionT::Goal &goal_msg)
  {
    // Reset the promise for each new goal
    result_promise_ = std::make_shared<std::promise<typename GoalHandle::Result>>();

    RCLCPP_INFO(this->get_logger(), "Waiting for action server (/%s) to be available...", action_name_.c_str());
    if (!this->action_client_->wait_for_action_server(std::chrono::seconds(5)))
    {
      RCLCPP_ERROR(this->get_logger(), "Action server (/%s) not available after waiting", action_name_.c_str());
      throw std::runtime_error("[" + client_name_ + "] Action server not available");
    }

    RCLCPP_INFO(this->get_logger(), "Sending goal...");

    using namespace std::placeholders;
    auto send_goal_options = typename rclcpp_action::Client<ActionT>::SendGoalOptions();
    send_goal_options.goal_response_callback =
        std::bind(&GenericActionClient::goal_response_callback, this, _1);
    send_goal_options.result_callback =
        std::bind(&GenericActionClient::result_callback, this, _1);

    this->action_client_->async_send_goal(goal_msg, send_goal_options);

    return result_promise_->get_future().share();
  }

private:
  std::string client_name_;
  std::string action_name_;
  typename rclcpp_action::Client<ActionT>::SharedPtr action_client_;
  std::shared_ptr<std::promise<typename GoalHandle::Result>> result_promise_;

  void goal_response_callback(const typename GoalHandle::SharedPtr &goal_handle)
  {
    if (!goal_handle)
    {
      RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      result_promise_->set_exception(std::make_exception_ptr(std::runtime_error("[" + client_name_ + "] Goal rejected by server")));
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
    }
  }

  void result_callback(const typename GoalHandle::WrappedResult &result)
  {
    try
    {
      switch (result.code)
      {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Goal succeeded");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        throw std::runtime_error("[" + client_name_ + "] Goal was aborted: " + result.result->error_message);
      case rclcpp_action::ResultCode::CANCELED:
        throw std::runtime_error("[" + client_name_ + "] Goal was canceled: " + result.result->error_message);
      default:
        throw std::runtime_error("[" + client_name_ + "] Unknown result code: " + result.result->error_message);
      }
    }
    catch (const std::runtime_error &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Exception in result_callback: %s", e.what());
      result_promise_->set_exception(std::current_exception());
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Result received");
    result_promise_->set_value(*result.result);
  }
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
  explicit SensorFusion(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("SensorFusion", options)
  {
    RCLCPP_INFO(this->get_logger(), "SensorFusion node initialized.");
  }

  // Public class methods

  /// @brief Get the workpiece position of the given product color
  /// @param camera_detections (DetectionBoxes) the detections from the camera
  /// @param lidar_detections (ProductPositions) the detections from the lidar
  /// @param product_color (std::string) the color of the product
  /// @return (Point) the position of the workpiece
  /// @throw std::runtime_error if the product color is invalid or no product of the given color is found
  Point get_workpiece_position(DetectionBoxes camera_detections, ProductPositions lidar_detections, std::string product_color, double min_confidence = MIN_CONFIDENCE)
  {
    // Checking if the given product color is valid
    if (!check_product_color(product_color))
    {
      std::string error_msg = "Given invalid product color: " + product_color + ". Valid colors are: RED, BLUE, WHITE, COLOR_UNKNOWN.";
      RCLCPP_ERROR(this->get_logger(), "Given invalid product color: %s", product_color.c_str());
      throw std::runtime_error("Given invalid product color: " + product_color);
    }

    // Filter detection boxes by minimum confidence
    DetectionBoxes filtered_boxes = filter_detection_boxes(camera_detections, min_confidence);

    // Combine the product positions and detection boxes
    std::vector<CombinedProductData> combined_products = combine_product_data(lidar_detections, filtered_boxes);

    // check if we have any combined workpieces
    if (combined_products.size() == 0)
    {
      RCLCPP_ERROR(this->get_logger(), "No combined workpieces found");
      throw std::runtime_error("No workpieces found");
    }

    // remove_duplicates
    remove_duplicates(combined_products);

    Point product_point;
    // select the product with the given color
    product_point = select_product(combined_products, product_color);

    return product_point;
  }

private:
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
  /// @param min_confidence (double) the minimum confidence threshold
  /// @return (DetectionBoxes) the filtered detection boxes
  DetectionBoxes filter_detection_boxes(DetectionBoxes detection_boxes, double min_confidence = MIN_CONFIDENCE)
  {
    DetectionBoxes filtered_boxes;
    for (auto box : detection_boxes.boxes)
    {
      if (box.confidence >= min_confidence)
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

    if (product_color == "COLOR_UNKNOWN")
    {
      if (combined_products.size() > 0)
      {
        RCLCPP_INFO(this->get_logger(), "Selected product: %s at x: %.4f, y: %.4f", combined_products[0].color.c_str(), combined_products[0].position.x, combined_products[0].position.y);
        return combined_products[0].position;
      }
      else
      {
        throw std::runtime_error("no products detected");
      }
    }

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

  using LidarActionClient = GenericActionClient<detection_interfaces::action::Scan2Position>;
  using CameraActionClient = GenericActionClient<detection_interfaces::action::DetGetBoxes>;

  explicit GetWorkpiecePositionActionServer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("get_workpiece_position_action_server", options)
  {
    using namespace std::placeholders;

    cb_group_service_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_group_lidar_client_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_group_camera_client_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    this->action_server_ = rclcpp_action::create_server<GetWorkpiecePosition>(
        this,
        "get_workpiece_position",
        std::bind(&GetWorkpiecePositionActionServer::handle_goal, this, _1, _2),
        std::bind(&GetWorkpiecePositionActionServer::handle_cancel, this, _1),
        std::bind(&GetWorkpiecePositionActionServer::handle_accepted, this, _1),
        rcl_action_server_get_default_options(),
        cb_group_service_);

    sensor_fusion_ = std::make_shared<SensorFusion>();

    RCLCPP_INFO(this->get_logger(), "GetWorkpiecePosition Action Server Started!");
  }

private:
  rclcpp::CallbackGroup::SharedPtr cb_group_service_;
  rclcpp::CallbackGroup::SharedPtr cb_group_lidar_client_;
  rclcpp::CallbackGroup::SharedPtr cb_group_camera_client_;

  std::shared_ptr<LidarActionClient> lidar_action_client_;
  std::shared_ptr<CameraActionClient> camera_action_client_;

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
      auto camera_future = std::async(std::launch::async, [this]()
                                      { return get_camera_detections(); });

      auto lidar_future = std::async(std::launch::async, [this]()
                                     { return get_lidar_detections(); });

      auto detection_boxes = camera_future.get();
      auto product_positions = lidar_future.get();
      RCLCPP_INFO(this->get_logger(), "Detections received: camera boxes=%d, lidar positions=%d", detection_boxes.num_boxes, product_positions.num_positions);

      Point position = sensor_fusion_->get_workpiece_position(detection_boxes, product_positions, color);
      RCLCPP_INFO(this->get_logger(), "Workpiece position found at x: %.4f, y: %.4f", position.x, position.y);
      
      result->position = position;
      RCLCPP_INFO(this->get_logger(), "Goal completed, sending result.");
      goal_handle->succeed(result);
      return;
    }
    catch (const std::runtime_error &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to get workpiece position: %s", e.what());
      result->error_message = e.what();
      goal_handle->abort(result);
      return;
    }
  }

  /// @brief get camera detections from the action server
  /// @return (DetectionBoxes) the detected boxes
  /// @throws runtime_error if the action fails
  DetectionBoxes get_camera_detections()
  {
    // Initialize the action client if it hasn't been already
    if (camera_action_client_ == nullptr)
    {
      camera_action_client_ = std::make_shared<CameraActionClient>(
          "CameraActionClient",
          "detection_get_boxes",
          this->shared_from_this(),
          cb_group_camera_client_);
    }

    RCLCPP_DEBUG(this->get_logger(), "Getting camera detections...");
    auto goal_msg = detection_interfaces::action::DetGetBoxes::Goal();
    goal_msg.with_test_img = CAMERA_DETECTOR_WITH_TEST_IMG;
    // this will throw if the action fails
    auto result = camera_action_client_->send_goal(goal_msg).get();

    if (!result.error_message.empty())
    {
      RCLCPP_ERROR(this->get_logger(), "Camera detection error: %s", result.error_message.c_str());
      throw std::runtime_error("Camera detection error: " + result.error_message);
    }
    DetectionBoxes detection_boxes = DetectionBoxes();
    detection_boxes.num_boxes = result.num_boxes;
    detection_boxes.boxes = result.boxes;
    return detection_boxes;
  }

  /// @brief get lidar detections from the action server
  /// @return (ProductPositions) the detected product positions
  /// @throws runtime_error if the action fails
  ProductPositions get_lidar_detections()
  {
    // Initialize the action client if it hasn't been already
    if (lidar_action_client_ == nullptr)
    {
      lidar_action_client_ = std::make_shared<LidarActionClient>(
          "LidarActionClient",
          "scan2position",
          this->shared_from_this(),
          cb_group_lidar_client_);
    }
    RCLCPP_DEBUG(this->get_logger(), "Getting lidar detections...");
    auto goal_msg = detection_interfaces::action::Scan2Position::Goal();
    goal_msg.max_number_of_samples = 10;
    // this will throw if the action fails
    auto result = lidar_action_client_->send_goal(goal_msg).get();

    if (!result.error_message.empty())
    {
      RCLCPP_ERROR(this->get_logger(), "Lidar detection error: %s", result.error_message.c_str());
      throw std::runtime_error("Lidar detection error: " + result.error_message);
    }
    ProductPositions product_positions = ProductPositions();
    product_positions.num_positions = result.product_positions.num_positions;
    product_positions.positions = result.product_positions.positions;
    return product_positions;
  }
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GetWorkpiecePositionActionServer>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  RCLCPP_INFO(node->get_logger(), "Shutting down...");
  rclcpp::shutdown();
  return 0;
}
