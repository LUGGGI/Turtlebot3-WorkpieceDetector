#include <memory>
#include <vector>
#include <array>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"

#include "detection_interfaces/msg/product_positions.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"

#include "behaviortree_ros2/plugins.hpp"

#include "../include/scan2position/bt_publish_point_node.hpp"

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

/// @brief ProductPosition, this class will hold the position of a detected product
class ProductPosition {
    public:
        ProductPosition(float x, float y): x(x), y(y) {}
        float x;
        float y;
};

/// @brief Scan2Position, this class will record the positions of the detected products
/// \param number_of_samples (size_t) the number of samples to record before shutting down
class Scan2Position : public BT::StatefulActionNode
{
    public:
        Scan2Position(const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params) 
            : BT::StatefulActionNode(name, config), node_(params.nh)
        {
            subscription_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan", 
                rclcpp::QoS(rclcpp::SystemDefaultsQoS()), 
                std::bind(&Scan2Position::scan_callback, 
                this, std::placeholders::_1));

            context_ = node_->get_node_base_interface()->get_context();

            RCLCPP_DEBUG(node_->get_logger(), "Scan2Position Started!");
        }
        ~Scan2Position() {
            RCLCPP_DEBUG(node_->get_logger(), "Scan2Position Finished! Took %ld ms", std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count());
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<size_t>("number_of_samples", "The number of samples to process before returning their median"),
                BT::InputPort<float>("detection_height", "The value of z where the products are detected"),
                BT::OutputPort<detection_interfaces::msg::ProductPositions>("product_positions", "The median position of the detected products")
            };
        }

        BT::NodeStatus onStart() override
        {
            auto number_of_samples = getInput<size_t>("number_of_samples");
            if (!number_of_samples) {
                throw BT::RuntimeError("missing required input [number_of_samples]: ", number_of_samples.error());
            }
            max_number_of_samples_ = number_of_samples.value();
            auto detection_height = getInput<float>("detection_height");
            if (!detection_height) {
                throw BT::RuntimeError("missing required input [detection_height]: ", detection_height.error());
            }
            detection_height_ = detection_height.value();
            
            current_number_of_samples = 0;
            products_positions.clear();
            
            start_time = std::chrono::high_resolution_clock::now();
            return BT::NodeStatus::RUNNING;
        }

        BT::NodeStatus onRunning() override
        {
            // Wait for message of subscription
            RCLCPP_DEBUG(node_->get_logger(), "=================================== Getting Lidar Scan ===================================");
            if (rclcpp::wait_for_message<sensor_msgs::msg::LaserScan>(scan_in, subscription_, context_, std::chrono::seconds(3)) == false) {
                RCLCPP_ERROR(node_->get_logger(), "No lidar scan received!");
                return BT::NodeStatus::FAILURE;
            }

            // get coordinates from the lidar scan
            get_coordinates_from_lidar_scan();

            // print the coordinates for debug purposes
            print_coordinates();
            
            // find the products in the coordinates
            find_products();

            if (current_number_of_samples < max_number_of_samples_) {
                // continue to run until the number of samples is reached
                return BT::NodeStatus::RUNNING;
            }

            // get the median of the products positions as a product positions message
            auto product_positions_msg = get_mean_positions();

            end_time = std::chrono::high_resolution_clock::now();

            // set the output
            setOutput<detection_interfaces::msg::ProductPositions>("product_positions", product_positions_msg);

            return BT::NodeStatus::SUCCESS;
        }
        
        void onHalted() override
        {
            RCLCPP_INFO(node_->get_logger(), "Scan2Position Halted!");
            // get the median of the products positions as a product positions message
            auto product_positions_msg = get_mean_positions();

            // set the output
            setOutput<detection_interfaces::msg::ProductPositions>("product_positions", product_positions_msg);
        }


    private:

        // class variables

        std::shared_ptr<rclcpp::Node> node_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
        std::shared_ptr<rclcpp::Context> context_;


        std::chrono::_V2::system_clock::time_point start_time;
        std::chrono::_V2::system_clock::time_point end_time;

        float detection_height_;
        size_t max_number_of_samples_;
        size_t current_number_of_samples = 0;

        sensor_msgs::msg::LaserScan scan_in;
        std::vector<std::vector<ProductPosition>> products_positions;

        float angle_min;
        float angle_max;
        float angle_increment;

        std::vector<float> x_coordinates;
        std::vector<float> y_coordinates;

        // private class methods

        /// Placeholder for the scan callback, should never be called
        void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
            msg->scan_time;
            RCLCPP_DEBUG(node_->get_logger(), "lidar scan callback");
        }

        /// Callback for the lidar scan topic
        void get_coordinates_from_lidar_scan () 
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
            size_t start_i = scan_in.ranges.size() - (int) (ANGLE_THRESHOLD / angle_increment);
            // reduce it a bit to make sure the last 35° are included
            start_i -= 10;
            

            // copy the coordinates of the lidar scan into a vector
            for (size_t i=start_i; i<scan_in.ranges.size(); ++i) {
                // skip nan values
                if (std::isnan(scan_in.ranges[i])){
                    continue;
                }
                if (angle_min + i*angle_increment < angle_max - ANGLE_THRESHOLD) {
                    continue;
                }
                // copy the last 35° into the begining of the vector
                x_coordinates.push_back(scan_in.ranges[i]*cos(angle_min + i*angle_increment) + X_OFFSET);
                y_coordinates.push_back(scan_in.ranges[i]*sin(angle_min + i*angle_increment) + Y_OFFSET);
                ++valid_points_count;
            }

            for (size_t i=0; angle_min + i*angle_increment < ANGLE_THRESHOLD; ++i) {
                // skip nan values
                if (std::isnan(scan_in.ranges[i])){
                    continue;
                }
                // copy the first 35° into the end of the vector, this way the product can be detected in the middle (between first and last values)
                x_coordinates.push_back(scan_in.ranges[i]*cos(angle_min + i*angle_increment) + X_OFFSET);
                y_coordinates.push_back(scan_in.ranges[i]*sin(angle_min + i*angle_increment) + Y_OFFSET);
            }
        }

        void find_products() {
            RCLCPP_DEBUG(node_->get_logger(), "Finding products in the coordinates");
            /// number of products detected this callback
            unsigned int number_of_products_detected = 0;
            
            // iterate over the coordinates
            for (size_t i=0; i<x_coordinates.size()-MAX_PRODUCT_DETECTION_POINTS; i++) {
                
                // skip coordinate if it is too far away or if no edge was found
                if (
                    x_coordinates[i+1] > MAX_PRODUCT_DETECTION_DISTANCE_X || 
                    abs(y_coordinates[i+1]) > MAX_PRODUCT_DETECTION_DISTANCE_Y ||
                    !(x_coordinates[i+1] < x_coordinates[i] - PRODUCT_CHECK_THRESHOLD_OUTSIDE)) {
                    continue;
                }
                RCLCPP_DEBUG(node_->get_logger(), "Found first edge at point %3ld: (%.4f > %.4f)", i+1, x_coordinates[i], x_coordinates[i+1]);

                // calculate how many points are within the threshold to be part of the product
                double angular_size_of_product = 2 * atan2(PRODUCT_DIAMETER, 2 * x_coordinates[i+1]);
                size_t product_size_in_points = angular_size_of_product / angle_increment;
                RCLCPP_DEBUG(node_->get_logger(), "--Product size in points: %ld, asize: %.4f, atx: %.4f", product_size_in_points, angular_size_of_product, x_coordinates[i+1]);


                // check if the next points are within the threshold to be part of the product
                int found_second_edge_at = -1;
                for (size_t j=1; j<product_size_in_points+2; j++) {
                    // check for second edge
                    if (x_coordinates[i+1+j] > x_coordinates[i+1] + PRODUCT_CHECK_THRESHOLD_INSIDE) {
                        // to reduce wrong detections also check if the next point is further away to not be part of a product
                        if (found_second_edge_at == (int) j-1) {
                            // the previous point was a valid edge
                            break;
                        }
                        // found a point thats further away than the point of the first edge pluse a threshold
                        RCLCPP_DEBUG(node_->get_logger(), "Found second edge at point %3ld: (%.4f < %.4f)", i+1+j, x_coordinates[i+1], x_coordinates[i+1+j]);
                        found_second_edge_at = j;
                    }
                    else if (x_coordinates[i+1+j] < x_coordinates[i+1] - PRODUCT_CHECK_THRESHOLD_INSIDE) {
                        // found a point thats closer than the point of the first edge minus a threshold
                        // This means the first edge was not a product
                        RCLCPP_DEBUG(node_->get_logger(), "Found even closer edge at %3ld: (%.4f > %.4f)", i+1+j, x_coordinates[i+1], x_coordinates[i+1+j]);
                        break;
                    }
                    
                }
                if (found_second_edge_at == -1) {
                    // no second edge was found
                    RCLCPP_DEBUG(node_->get_logger(), "No second edge found");
                    continue;
                }

                // check if enough points are within the threshold to be part of the product
                if (found_second_edge_at < MIN_PRODUCT_DETECTION_POINTS) {
                    // not enough points were found
                    RCLCPP_DEBUG(node_->get_logger(), "Not enough points found");
                    continue;
                }

                // a product was detected

                float position_x = 10.0;
                // calculate the x position of front of the product (smallest x value)
                for (int j=0; j<=found_second_edge_at; j++) {
                    if (x_coordinates[i+1+j] < position_x) {
                        position_x = x_coordinates[i+1+j];
                    }
                }
                // get center x position
                position_x += PRODUCT_DIAMETER / 2;

                // calculate the y position of the product center
                float position_y = (y_coordinates[i+1] + y_coordinates[i+found_second_edge_at]) / 2;
                

                if (number_of_products_detected >= products_positions.size()) {
                    products_positions.push_back(std::vector<ProductPosition>());
                }
                products_positions[number_of_products_detected].push_back(ProductPosition(position_x, position_y));
                RCLCPP_DEBUG(node_->get_logger(), "[%ld] Product %d detected at point: %.4f, %.4f; between y (%.4f, %.4f)", current_number_of_samples, number_of_products_detected+1, position_x, position_y, y_coordinates[i+1], y_coordinates[i+found_second_edge_at]);

                // skip the points that are part of the product
                i += found_second_edge_at-1;
                ++number_of_products_detected;
            }

            ++current_number_of_samples;
        }

        /// @brief get the mean of the middle of the products positions
        /// @return the mean of the products positions
        detection_interfaces::msg::ProductPositions get_mean_positions() {
            detection_interfaces::msg::ProductPositions product_positions_msg;
            for (auto product_positions : products_positions) {
                unsigned int number_of_outliers = 0;
                std::sort(product_positions.begin(), product_positions.end(), [](ProductPosition a, ProductPosition b) {
                    return a.x < b.x;
                });
                float median_x = product_positions[product_positions.size()/2].x;
                // remove the outliers
                for (size_t i = 0; i < product_positions.size(); ++i) {
                    if (abs(product_positions[i].x - median_x) > PRODUCT_DIAMETER) {
                        product_positions.erase(product_positions.begin() + i);
                        --i;
                        ++number_of_outliers;
                    }
                }
                // get the mean of the x positions
                double mean_X = 0;
                for (size_t i = 0; i < product_positions.size(); ++i) {
                    mean_X += product_positions[i].x;
                }
                mean_X /= product_positions.size();

                std::sort(product_positions.begin(), product_positions.end(), [](ProductPosition a, ProductPosition b) {
                    return a.y < b.y;
                });
                float median_y = product_positions[product_positions.size()/2].y;
                // remove the outliers
                for (size_t i = 0; i < product_positions.size(); ++i) {
                    if (abs(product_positions[i].y - median_y) > PRODUCT_DIAMETER) {
                        product_positions.erase(product_positions.begin() + i);
                        --i;
                        ++number_of_outliers;
                    }
                }
                // get the mean of the y positions
                double mean_Y = 0;
                for (size_t i = 0; i < product_positions.size(); ++i) {
                    mean_Y += product_positions[i].y;
                }
                mean_Y /= product_positions.size();

                // add the median position to the message
                product_positions_msg.positions.push_back(createPoint(mean_X, mean_Y, detection_height_));
                RCLCPP_INFO(node_->get_logger(), "Product detected at x: %.4f, y: %.4f, z: %.2f; outliers: %d from %ld", mean_X, mean_Y, detection_height_, number_of_outliers, product_positions.size()+number_of_outliers);
            }
            product_positions_msg.num_positions = products_positions.size();
            return product_positions_msg;
        }

        /// create a point message from the x and y position
        geometry_msgs::msg::Point createPoint(float x, float y, float z) {
            geometry_msgs::msg::Point point;
            point.x = x;
            point.y = y;
            point.z = z;
            return point;
        }


        void print_coordinates() {
            RCLCPP_DEBUG(node_->get_logger(), "Coordinates:");
            for (size_t i=0; i<x_coordinates.size(); ++i) {
                RCLCPP_DEBUG(node_->get_logger(), "Point %3ld: (%.4f, %.4f)", i, x_coordinates[i], y_coordinates[i]);
            }
        }
};
    

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<Scan2Position>("Scan2Position", params);
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    // run without behavior tree
    // rclcpp::spin(std::make_shared<Scan2Position>(10));


    BT::BehaviorTreeFactory factory;

    auto scan2position_node = rclcpp::Node::make_shared("Scan2Position");
    BT::RosNodeParams params(scan2position_node);
    
    factory.registerNodeType<Scan2Position>("Scan2Position", params);
    // factory.registerNodeType<BTPublishPointNode>("PublishPoint", params);

    // create TreeNode model for Groot and save to file
    std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/scan2position/src/bt_scan2position_models.xml");
    file << BT::writeTreeNodesModelXML(factory);
    file.close();


    factory.registerBehaviorTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/scan2position_tree.xml");
    auto tree = factory.createTree("MainTree");

    tree.tickWhileRunning();

    return 0;
}
