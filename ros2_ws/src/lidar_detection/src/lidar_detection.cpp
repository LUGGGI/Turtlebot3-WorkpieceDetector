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

#include "detection_interfaces/msg/lidar_positions.hpp"
#include "detection_interfaces/action/lidar_detection.hpp"

#define MAX_WORKPIECE_DETECTION_DISTANCE_X 0.5
#define MAX_WORKPIECE_DETECTION_DISTANCE_Y 0.2
#define WORKPIECE_CHECK_THRESHOLD_OUTSIDE 0.05
#define WORKPIECE_CHECK_THRESHOLD_INSIDE 0.02
#define MIN_WORKPIECE_DETECTION_POINTS 2
#define MAX_WORKPIECE_DETECTION_POINTS 8
#define ANGLE_THRESHOLD 55 * M_PI / 180
// TODO: replace with transform from base_link to scan_link
#define X_OFFSET -0.024
#define Y_OFFSET -0.01

#define WORKPIECE_DIAMETER 0.027
#define WORKPIECE_HEIGHT 0.18

#define DEFAULT_NUMBER_OF_SAMPLES 10

using LidarPositions = detection_interfaces::msg::LidarPositions;

/// @brief WorkpiecePosition, this class will hold the position of a detected workpiece
class WorkpiecePosition
{
public:
  WorkpiecePosition(float x, float y) : x(x), y(y) {}
  float x;
  float y;
};

/// @brief LidarDetector, this class will record the positions of the detected workpieces
class LidarDetector
{
public:
  LidarDetector(
      std::shared_ptr<rclcpp::Node> node, rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription,
      float detection_height)
      : node_(node), subscription_(subscription), detection_height_(detection_height)
  {

    context_ = node_->get_node_base_interface()->get_context();

    RCLCPP_DEBUG(node_->get_logger(), "LidarDetector Started!");
  }

  // Public class methods

  /// run the detection process
  /// @return the detected workpiece positions
  LidarPositions run_detection(int max_number_of_samples)
  {
    // initialize detection
    auto start_time = std::chrono::high_resolution_clock::now();

    current_number_of_samples = 0;
    workpieces_positions.clear();

    // run detection
    while (rclcpp::ok(context_) && (current_number_of_samples < max_number_of_samples))
    {
      // Wait for message of subscription
      RCLCPP_DEBUG(node_->get_logger(), "=================================== Getting Lidar Scan ===================================");
      if (
          rclcpp::wait_for_message<sensor_msgs::msg::LaserScan>(scan_in, subscription_, context_, std::chrono::seconds(10)) == false)
      {
        throw std::runtime_error("No lidar scan received -> timeout");
      }

      // get coordinates from the lidar scan
      get_coordinates_from_lidar_scan();

      // print the coordinates for debug purposes
      print_coordinates();

      // find the workpieces in the coordinates
      find_workpieces();
    }

    // check if any workpieces were found
    if (workpieces_positions.size() == 0)
    {
      RCLCPP_WARN(node_->get_logger(), "No workpieces were detected in the scans!");
      throw std::runtime_error("No workpieces were detected in the scans!");
    }

    // save median positions of the workpieces
    auto positions_msg = get_mean_positions();

    // get duration in ms
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = end_time - start_time;

    RCLCPP_INFO(node_->get_logger(), "LidarDetector Finished! Detected %d workpieces, took %ld ms", positions_msg.num_positions, std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());

    return positions_msg;
  }

private:
  // class variables

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  std::shared_ptr<rclcpp::Context> context_;

  int current_number_of_samples = 0;

  float detection_height_;

  sensor_msgs::msg::LaserScan scan_in;
  std::vector<std::vector<WorkpiecePosition>> workpieces_positions;

  float angle_min;
  float angle_max;
  float angle_increment;

  std::vector<float> x_coordinates;
  std::vector<float> y_coordinates;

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
      // copy the first 35° into the end of the vector, this way the workpiece can be detected in the middle (between first and last values)
      x_coordinates.push_back(scan_in.ranges[i] * cos(angle_min + i * angle_increment) + X_OFFSET);
      y_coordinates.push_back(scan_in.ranges[i] * sin(angle_min + i * angle_increment) + Y_OFFSET);
    }
  }

  /// find workpieces in the current scan and store their positions
  void find_workpieces()
  {
    RCLCPP_DEBUG(node_->get_logger(), "Finding workpieces in the coordinates");
    /// number of workpieces detected this callback
    unsigned int number_of_workpieces_detected = 0;

    // iterate over the coordinates
    for (size_t i = 0; i < x_coordinates.size() - MAX_WORKPIECE_DETECTION_POINTS; i++)
    {

      // skip coordinate if it is too far away or if no edge was found
      if (
          x_coordinates[i + 1] > MAX_WORKPIECE_DETECTION_DISTANCE_X ||
          abs(y_coordinates[i + 1]) > MAX_WORKPIECE_DETECTION_DISTANCE_Y ||
          !(x_coordinates[i + 1] < x_coordinates[i] - WORKPIECE_CHECK_THRESHOLD_OUTSIDE))
      {
        continue;
      }
      RCLCPP_DEBUG(node_->get_logger(), "Found first edge at point %3ld: (%.4f > %.4f)", i + 1, x_coordinates[i], x_coordinates[i + 1]);

      // calculate how many points are within the threshold to be part of the workpiece
      double angular_size_of_workpiece = 2 * atan2(WORKPIECE_DIAMETER, 2 * x_coordinates[i + 1]);
      size_t workpiece_size_in_points = angular_size_of_workpiece / angle_increment;
      RCLCPP_DEBUG(node_->get_logger(), "--Workpiece size in points: %ld, asize: %.4f, atx: %.4f", workpiece_size_in_points, angular_size_of_workpiece, x_coordinates[i + 1]);

      // check if the next points are within the threshold to be part of the workpiece
      int found_second_edge_at = -1;
      for (size_t j = 1; j < workpiece_size_in_points + 2; j++)
      {
        // check for second edge
        if (x_coordinates[i + 1 + j] > x_coordinates[i + 1] + WORKPIECE_CHECK_THRESHOLD_INSIDE)
        {
          // to reduce wrong detections also check if the next point is further away to not be part of a workpiece
          if (found_second_edge_at == (int)j - 1)
          {
            // the previous point was a valid edge
            break;
          }
          // found a point thats further away than the point of the first edge pluse a threshold
          RCLCPP_DEBUG(node_->get_logger(), "Found second edge at point %3ld: (%.4f < %.4f)", i + 1 + j, x_coordinates[i + 1], x_coordinates[i + 1 + j]);
          found_second_edge_at = j;
        }
        else if (x_coordinates[i + 1 + j] < x_coordinates[i + 1] - WORKPIECE_CHECK_THRESHOLD_INSIDE)
        {
          // found a point thats closer than the point of the first edge minus a threshold
          // This means the first edge was not a workpiece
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

      // check if enough points are within the threshold to be part of the workpiece
      if (found_second_edge_at < MIN_WORKPIECE_DETECTION_POINTS)
      {
        // not enough points were found
        RCLCPP_DEBUG(node_->get_logger(), "Not enough points found");
        continue;
      }

      // a workpiece was detected

      float position_x = 10.0;
      // calculate the x position of front of the workpiece (smallest x value)
      for (int j = 0; j <= found_second_edge_at; j++)
      {
        if (x_coordinates[i + 1 + j] < position_x)
        {
          position_x = x_coordinates[i + 1 + j];
        }
      }
      // get center x position
      position_x += WORKPIECE_DIAMETER / 2;

      // calculate the y position of the workpiece center
      float position_y = (y_coordinates[i + 1] + y_coordinates[i + found_second_edge_at]) / 2;

      if (number_of_workpieces_detected >= workpieces_positions.size())
      {
        workpieces_positions.push_back(std::vector<WorkpiecePosition>());
      }
      workpieces_positions[number_of_workpieces_detected].push_back(WorkpiecePosition(position_x, position_y));
      RCLCPP_DEBUG(node_->get_logger(), "[%d] Workpiece %d detected at point: %.4f, %.4f; between y (%.4f, %.4f)", current_number_of_samples, number_of_workpieces_detected + 1, position_x, position_y, y_coordinates[i + 1], y_coordinates[i + found_second_edge_at]);

      // skip the points that are part of the workpiece
      i += found_second_edge_at - 1;
      ++number_of_workpieces_detected;
    }

    ++current_number_of_samples;
  }

  /// @brief get the mean of the middle of the workpieces positions
  /// @return the mean of the workpieces positions
  LidarPositions get_mean_positions()
  {
    LidarPositions positions_msg;
    for (auto workpiece_positions : workpieces_positions)
    {
      unsigned int number_of_outliers = 0;
      std::sort(workpiece_positions.begin(), workpiece_positions.end(), [](WorkpiecePosition a, WorkpiecePosition b)
                { return a.x < b.x; });
      float median_x = workpiece_positions[workpiece_positions.size() / 2].x;
      // remove the outliers
      for (size_t i = 0; i < workpiece_positions.size(); ++i)
      {
        if (abs(workpiece_positions[i].x - median_x) > WORKPIECE_DIAMETER)
        {
          workpiece_positions.erase(workpiece_positions.begin() + i);
          --i;
          ++number_of_outliers;
        }
      }
      // get the mean of the x positions
      double mean_X = 0;
      for (size_t i = 0; i < workpiece_positions.size(); ++i)
      {
        mean_X += workpiece_positions[i].x;
      }
      mean_X /= workpiece_positions.size();

      std::sort(workpiece_positions.begin(), workpiece_positions.end(), [](WorkpiecePosition a, WorkpiecePosition b)
                { return a.y < b.y; });
      float median_y = workpiece_positions[workpiece_positions.size() / 2].y;
      // remove the outliers
      for (size_t i = 0; i < workpiece_positions.size(); ++i)
      {
        if (abs(workpiece_positions[i].y - median_y) > WORKPIECE_DIAMETER)
        {
          workpiece_positions.erase(workpiece_positions.begin() + i);
          --i;
          ++number_of_outliers;
        }
      }
      // get the mean of the y positions
      double mean_Y = 0;
      for (size_t i = 0; i < workpiece_positions.size(); ++i)
      {
        mean_Y += workpiece_positions[i].y;
      }
      mean_Y /= workpiece_positions.size();

      // add the median position to the message
      positions_msg.positions.push_back(createPoint(mean_X, mean_Y, detection_height_));
      RCLCPP_INFO(node_->get_logger(), "Workpiece detected at x: %.4f, y: %.4f, z: %.2f; outliers: %d from %ld", mean_X, mean_Y, detection_height_, number_of_outliers, workpiece_positions.size() + number_of_outliers);
    }
    positions_msg.num_positions = workpieces_positions.size();
    return positions_msg;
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

class LidarDetectionActionServer : public rclcpp::Node
{
public:
  using LidarDetectionAction = detection_interfaces::action::LidarDetection;
  using GoalHandle = rclcpp_action::ServerGoalHandle<LidarDetectionAction>;

  explicit LidarDetectionActionServer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("lidar_detection_action_server", options)
  {
    using namespace std::placeholders;

    this->action_server_ = rclcpp_action::create_server<LidarDetectionAction>(
        this,
        "lidar_detection",
        std::bind(&LidarDetectionActionServer::handle_goal, this, _1, _2),
        std::bind(&LidarDetectionActionServer::handle_cancel, this, _1),
        std::bind(&LidarDetectionActionServer::handle_accepted, this, _1));

    // Create subscription to /scan topic
    auto qos = rclcpp::SensorDataQoS();
    subscription_node_ = std::make_shared<rclcpp::Node>("lidar_subscription_node");
    subscription_ = subscription_node_->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        qos,
        [](const sensor_msgs::msg::LaserScan::SharedPtr) {});

    RCLCPP_INFO(this->get_logger(), "LidarDetection Action Server Started!");
  }

private:
  rclcpp_action::Server<LidarDetectionAction>::SharedPtr action_server_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  std::shared_ptr<rclcpp::Node> subscription_node_;
  std::shared_ptr<LidarDetector> lidar_detector_;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID &uuid,
      std::shared_ptr<const LidarDetectionAction::Goal> goal)
  {
    if (goal->max_number_of_samples == 0)
    {
      RCLCPP_INFO(this->get_logger(), "LidarDetection action requested with default number of samples = %d", DEFAULT_NUMBER_OF_SAMPLES);
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "LidarDetection action requested with max_number_of_samples: %d", goal->max_number_of_samples);
    }
    (void)uuid;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandle> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Received request to cancel LidarDetection goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    using namespace std::placeholders;
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{std::bind(&LidarDetectionActionServer::execute, this, _1), goal_handle}.detach();
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Getting Lidar Detection");

    auto max_number_of_samples = goal_handle->get_goal()->max_number_of_samples;
    if (max_number_of_samples == 0)
    {
      max_number_of_samples = DEFAULT_NUMBER_OF_SAMPLES;
    }

    // create LidarDetector object
    // Initialize the LidarDetector if it hasn't been already
    if (!lidar_detector_)
    {
      lidar_detector_ = std::make_shared<LidarDetector>(
          this->shared_from_this(),
          subscription_,
          WORKPIECE_HEIGHT);
    }

    auto result = std::make_shared<LidarDetectionAction::Result>();

    try
    {
      result->positions = lidar_detector_->run_detection(max_number_of_samples);
    }
    catch (const std::runtime_error &e)
    {
      RCLCPP_ERROR(this->get_logger(), "LidarDetection action failed: %s", e.what());
      result->error_message = e.what();
      goal_handle->abort(result);
      return;
    }

    // set goal as succeeded
    goal_handle->succeed(result);
  }
};

RCLCPP_COMPONENTS_REGISTER_NODE(LidarDetectionActionServer)
