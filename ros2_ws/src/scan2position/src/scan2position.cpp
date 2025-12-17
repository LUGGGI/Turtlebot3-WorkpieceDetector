#include <memory>
#include <vector>
#include <array>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"

#include "detection_interfaces/msg/product_positions.hpp"
#include "detection_interfaces/action/scan2_position.hpp"

#define MAX_PRODUCT_DETECTION_DISTANCE_X 0.5
#define MAX_PRODUCT_DETECTION_DISTANCE_Y 0.2
#define PRODUCT_CHECK_THRESHOLD_OUTSIDE 0.05
#define PRODUCT_CHECK_THRESHOLD_INSIDE 0.02
#define MIN_PRODUCT_DETECTION_POINTS 2
#define MAX_PRODUCT_DETECTION_POINTS 8
#define ANGLE_THRESHOLD 55 * M_PI / 180
// TODO: replace with transform from base_link to scan_link
#define X_OFFSET -0.024
#define Y_OFFSET -0.01

#define PRODUCT_DIAMETER 0.027
#define PRODUCT_HEIGHT 0.18

/// @brief ProductPosition, this class will hold the position of a detected product
class ProductPosition
{
public:
  ProductPosition(float x, float y) : x(x), y(y) {}
  float x;
  float y;
};


/// @brief Scan2Position, this class will record the positions of the detected workpieces
class Scan2Position
{
public:
  Scan2Position(
    std::shared_ptr<rclcpp::Node> node, rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription, 
    size_t number_of_samples, float detection_height)
      : node_(node), subscription_(subscription), max_number_of_samples_(number_of_samples), detection_height_(detection_height)
  {

    context_ = node_->get_node_base_interface()->get_context();

    RCLCPP_DEBUG(node_->get_logger(), "Scan2Position Started!");
  }
  ~Scan2Position()
  {
    RCLCPP_DEBUG(node_->get_logger(), "Scan2Position Finished! Took %ld ms", std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count());
  }

  // Public class methods

  /// run the detection process
  /// @return true if detection was successful
  bool run_detection()
  {
    // initialize detection
    start_time = std::chrono::high_resolution_clock::now();

    current_number_of_samples = 0;
    products_positions.clear();

    // run detection
    while (rclcpp::ok(context_) && (current_number_of_samples < max_number_of_samples_))
    {
      // Wait for message of subscription
      RCLCPP_DEBUG(node_->get_logger(), "=================================== Getting Lidar Scan ===================================");
      if (
          rclcpp::wait_for_message<sensor_msgs::msg::LaserScan>(scan_in, subscription_, context_, std::chrono::seconds(10)) == false)
      {
        RCLCPP_ERROR(node_->get_logger(), "No lidar scan received!");
        return false;
      }

      // get coordinates from the lidar scan
      get_coordinates_from_lidar_scan();

      // print the coordinates for debug purposes
      print_coordinates();

      // find the products in the coordinates
      find_products();
    }

    // save median positions of the products
    product_positions_msg = get_mean_positions();

    end_time = std::chrono::high_resolution_clock::now();

    return true;
  }

  /// @brief Processes a few scans and returns the detected workpiece positions
  /// @return the detected workpiece positions
  detection_interfaces::msg::ProductPositions get_workpiece_position()
  {
    return product_positions_msg;
  }

private:
  // class variables

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  std::shared_ptr<rclcpp::Context> context_;

  std::chrono::_V2::system_clock::time_point start_time;
  std::chrono::_V2::system_clock::time_point end_time;

  size_t max_number_of_samples_;
  size_t current_number_of_samples = 0;
  
  float detection_height_;

  sensor_msgs::msg::LaserScan scan_in;
  std::vector<std::vector<ProductPosition>> products_positions;

  float angle_min;
  float angle_max;
  float angle_increment;

  std::vector<float> x_coordinates;
  std::vector<float> y_coordinates;

  detection_interfaces::msg::ProductPositions product_positions_msg;

  // private class methods

  /// Callback for the lidar scan topic
  void get_coordinates_from_lidar_scan()
  {
    RCLCPP_DEBUG(node_->get_logger(), "Creating coordinates from the lidar scan");
    angle_min = scan_in.angle_min;
    angle_max = scan_in.angle_max;
    angle_increment = scan_in.angle_increment;

    // RCLCPP_DEBUG(node_->get_logger(), "angle_min: %f;", angle_min);
    // RCLCPP_DEBUG(node_->get_logger(), "angle_max: %f;", angle_max);
    // RCLCPP_DEBUG(node_->get_logger(), "angle_increment: %f;", angle_increment);

    x_coordinates.clear();
    y_coordinates.clear();

    std::vector<float> x_coordinates_begin;
    std::vector<float> y_coordinates_begin;

    /// for debug printing purposes
    int valid_points_count = 0;

    // get approximate start iterator for the last 35°
    size_t start_i = scan_in.ranges.size() - (int)(ANGLE_THRESHOLD / angle_increment);
    // reduce it a bit to make sure the last 35° are included
    start_i -= 10;

    // copy the coordinates of the lidar scan into a vector
    for (size_t i = start_i; i < scan_in.ranges.size(); ++i)
    {
      // skip nan values
      if (std::isnan(scan_in.ranges[i]))
      {
        continue;
      }
      if (angle_min + i * angle_increment < angle_max - ANGLE_THRESHOLD)
      {
        continue;
      }
      // copy the last 35° into the begining of the vector
      x_coordinates.push_back(scan_in.ranges[i] * cos(angle_min + i * angle_increment) + X_OFFSET);
      y_coordinates.push_back(scan_in.ranges[i] * sin(angle_min + i * angle_increment) + Y_OFFSET);
      ++valid_points_count;
    }

    for (size_t i = 0; angle_min + i * angle_increment < ANGLE_THRESHOLD; ++i)
    {
      // skip nan values
      if (std::isnan(scan_in.ranges[i]))
      {
        continue;
      }
      // copy the first 35° into the end of the vector, this way the product can be detected in the middle (between first and last values)
      x_coordinates.push_back(scan_in.ranges[i] * cos(angle_min + i * angle_increment) + X_OFFSET);
      y_coordinates.push_back(scan_in.ranges[i] * sin(angle_min + i * angle_increment) + Y_OFFSET);
    }
  }

  /// find workpieces in the current scan and store their positions
  void find_products()
  {
    RCLCPP_DEBUG(node_->get_logger(), "Finding products in the coordinates");
    /// number of products detected this callback
    unsigned int number_of_products_detected = 0;

    // iterate over the coordinates
    for (size_t i = 0; i < x_coordinates.size() - MAX_PRODUCT_DETECTION_POINTS; i++)
    {

      // skip coordinate if it is too far away or if no edge was found
      if (
          x_coordinates[i + 1] > MAX_PRODUCT_DETECTION_DISTANCE_X ||
          abs(y_coordinates[i + 1]) > MAX_PRODUCT_DETECTION_DISTANCE_Y ||
          !(x_coordinates[i + 1] < x_coordinates[i] - PRODUCT_CHECK_THRESHOLD_OUTSIDE))
      {
        continue;
      }
      RCLCPP_DEBUG(node_->get_logger(), "Found first edge at point %3ld: (%.4f > %.4f)", i + 1, x_coordinates[i], x_coordinates[i + 1]);

      // calculate how many points are within the threshold to be part of the product
      double angular_size_of_product = 2 * atan2(PRODUCT_DIAMETER, 2 * x_coordinates[i + 1]);
      size_t product_size_in_points = angular_size_of_product / angle_increment;
      RCLCPP_DEBUG(node_->get_logger(), "--Product size in points: %ld, asize: %.4f, atx: %.4f", product_size_in_points, angular_size_of_product, x_coordinates[i + 1]);

      // check if the next points are within the threshold to be part of the product
      int found_second_edge_at = -1;
      for (size_t j = 1; j < product_size_in_points + 2; j++)
      {
        // check for second edge
        if (x_coordinates[i + 1 + j] > x_coordinates[i + 1] + PRODUCT_CHECK_THRESHOLD_INSIDE)
        {
          // to reduce wrong detections also check if the next point is further away to not be part of a product
          if (found_second_edge_at == (int)j - 1)
          {
            // the previous point was a valid edge
            break;
          }
          // found a point thats further away than the point of the first edge pluse a threshold
          RCLCPP_DEBUG(node_->get_logger(), "Found second edge at point %3ld: (%.4f < %.4f)", i + 1 + j, x_coordinates[i + 1], x_coordinates[i + 1 + j]);
          found_second_edge_at = j;
        }
        else if (x_coordinates[i + 1 + j] < x_coordinates[i + 1] - PRODUCT_CHECK_THRESHOLD_INSIDE)
        {
          // found a point thats closer than the point of the first edge minus a threshold
          // This means the first edge was not a product
          RCLCPP_DEBUG(node_->get_logger(), "Found even closer edge at %3ld: (%.4f > %.4f)", i + 1 + j, x_coordinates[i + 1], x_coordinates[i + 1 + j]);
          break;
        }
      }
      if (found_second_edge_at == -1)
      {
        // no second edge was found
        RCLCPP_DEBUG(node_->get_logger(), "No second edge found");
        continue;
      }

      // check if enough points are within the threshold to be part of the product
      if (found_second_edge_at < MIN_PRODUCT_DETECTION_POINTS)
      {
        // not enough points were found
        RCLCPP_DEBUG(node_->get_logger(), "Not enough points found");
        continue;
      }

      // a product was detected

      float position_x = 10.0;
      // calculate the x position of front of the product (smallest x value)
      for (int j = 0; j <= found_second_edge_at; j++)
      {
        if (x_coordinates[i + 1 + j] < position_x)
        {
          position_x = x_coordinates[i + 1 + j];
        }
      }
      // get center x position
      position_x += PRODUCT_DIAMETER / 2;

      // calculate the y position of the product center
      float position_y = (y_coordinates[i + 1] + y_coordinates[i + found_second_edge_at]) / 2;

      if (number_of_products_detected >= products_positions.size())
      {
        products_positions.push_back(std::vector<ProductPosition>());
      }
      products_positions[number_of_products_detected].push_back(ProductPosition(position_x, position_y));
      RCLCPP_DEBUG(node_->get_logger(), "[%ld] Product %d detected at point: %.4f, %.4f; between y (%.4f, %.4f)", current_number_of_samples, number_of_products_detected + 1, position_x, position_y, y_coordinates[i + 1], y_coordinates[i + found_second_edge_at]);

      // skip the points that are part of the product
      i += found_second_edge_at - 1;
      ++number_of_products_detected;
    }

    ++current_number_of_samples;
  }

  /// @brief get the mean of the middle of the workpieces positions
  /// @return the mean of the workpieces positions
  detection_interfaces::msg::ProductPositions get_mean_positions()
  {
    detection_interfaces::msg::ProductPositions product_positions_msg;
    for (auto product_positions : products_positions)
    {
      unsigned int number_of_outliers = 0;
      std::sort(product_positions.begin(), product_positions.end(), [](ProductPosition a, ProductPosition b)
                { return a.x < b.x; });
      float median_x = product_positions[product_positions.size() / 2].x;
      // remove the outliers
      for (size_t i = 0; i < product_positions.size(); ++i)
      {
        if (abs(product_positions[i].x - median_x) > PRODUCT_DIAMETER)
        {
          product_positions.erase(product_positions.begin() + i);
          --i;
          ++number_of_outliers;
        }
      }
      // get the mean of the x positions
      double mean_X = 0;
      for (size_t i = 0; i < product_positions.size(); ++i)
      {
        mean_X += product_positions[i].x;
      }
      mean_X /= product_positions.size();

      std::sort(product_positions.begin(), product_positions.end(), [](ProductPosition a, ProductPosition b)
                { return a.y < b.y; });
      float median_y = product_positions[product_positions.size() / 2].y;
      // remove the outliers
      for (size_t i = 0; i < product_positions.size(); ++i)
      {
        if (abs(product_positions[i].y - median_y) > PRODUCT_DIAMETER)
        {
          product_positions.erase(product_positions.begin() + i);
          --i;
          ++number_of_outliers;
        }
      }
      // get the mean of the y positions
      double mean_Y = 0;
      for (size_t i = 0; i < product_positions.size(); ++i)
      {
        mean_Y += product_positions[i].y;
      }
      mean_Y /= product_positions.size();

      // add the median position to the message
      product_positions_msg.positions.push_back(createPoint(mean_X, mean_Y, detection_height_));
      RCLCPP_INFO(node_->get_logger(), "Product detected at x: %.4f, y: %.4f, z: %.2f; outliers: %d from %ld", mean_X, mean_Y, detection_height_, number_of_outliers, product_positions.size() + number_of_outliers);
    }
    product_positions_msg.num_positions = products_positions.size();
    return product_positions_msg;
  }

  /// create a point message from the x and y position
  geometry_msgs::msg::Point createPoint(float x, float y, float z)
  {
    geometry_msgs::msg::Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
  }

  /// print the coordinates for debugging purposes
  void print_coordinates()
  {
    RCLCPP_DEBUG(node_->get_logger(), "Lidar Scan Coordinates:");
    for (size_t i = 0; i < x_coordinates.size(); ++i)
    {
      RCLCPP_DEBUG(node_->get_logger(), "[%3ld]: x: %.4f, y: %.4f", i, x_coordinates[i], y_coordinates[i]);
    }
  }
};



class Scan2PositionActionServer : public rclcpp::Node
{
public:
  using Scan2PositionAction = detection_interfaces::action::Scan2Position;
  using GoalHandleScan2Position = rclcpp_action::ServerGoalHandle<Scan2PositionAction>;

  explicit Scan2PositionActionServer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("scan2position_action_server", options)
  {
    using namespace std::placeholders;

    this->action_server_ = rclcpp_action::create_server<Scan2PositionAction>(
        this,
        "scan2position",
        std::bind(&Scan2PositionActionServer::handle_goal, this, _1, _2),
        std::bind(&Scan2PositionActionServer::handle_cancel, this, _1),
        std::bind(&Scan2PositionActionServer::handle_accepted, this, _1));
    
    // Create subscription to /scan topic
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        rclcpp::QoS(rclcpp::SystemDefaultsQoS()),
        [](const sensor_msgs::msg::LaserScan::SharedPtr msg)
        {
          // Do nothing, the action server will use wait_for_message to get the scans
          (void)msg;
        });

    RCLCPP_INFO(this->get_logger(), "Scan2Position Action Server Started!");
  }
private:
  rclcpp_action::Server<Scan2PositionAction>::SharedPtr action_server_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  std::shared_ptr<rclcpp::Context> context_;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID &uuid,
      std::shared_ptr<const Scan2PositionAction::Goal> goal)
  {
    RCLCPP_INFO(this->get_logger(), "Scan2Position action requested with max_number_of_samples: %d", goal->max_number_of_samples);
    (void)uuid;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleScan2Position> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Received request to cancel Scan2Position goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleScan2Position> goal_handle)
  {
    using namespace std::placeholders;
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{std::bind(&Scan2PositionActionServer::execute, this, _1), goal_handle}.detach();
  }

  void execute(const std::shared_ptr<GoalHandleScan2Position> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Executing Scan2Position action");

    // create Scan2Position object
    auto scan2position_node = std::make_shared<Scan2Position>(
        this->shared_from_this(),
        subscription_,
        goal_handle->get_goal()->max_number_of_samples,
        PRODUCT_HEIGHT);

    // run detection
    bool success = scan2position_node->run_detection();

    // check if detection was successful
    if (!success)
    {
      RCLCPP_ERROR(this->get_logger(), "Scan2Position action failed during detection");
      auto result = std::make_shared<Scan2PositionAction::Result>();
      goal_handle->abort(result);
      return;
    }

    // // create result
    auto result = std::make_shared<Scan2PositionAction::Result>();
    result->product_positions = scan2position_node->get_workpiece_position();

    RCLCPP_INFO(this->get_logger(), "Scan2Position action succeeded, detected %ld products", result->product_positions.positions.size());

    // set goal as succeeded
    goal_handle->succeed(result);
  }
};


RCLCPP_COMPONENTS_REGISTER_NODE(Scan2PositionActionServer)
