#include <functional>
#include <memory>
#include <thread>

#include "detection_interfaces/action/get_workpiece_position.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace get_workpiece_position_cpp
{
  class GetWorkpiecePositionActionServer : public rclcpp::Node
  {
  public:
    using GetWorkpiecePosition = detection_interfaces::action::GetWorkpiecePosition;
    using GoalHandleGetWorkpiecePosition = rclcpp_action::ServerGoalHandle<GetWorkpiecePosition>;

    // GET_WORKPIECE_POSITION_CPP_PUBLIC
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
    }

  private:
    rclcpp_action::Server<GetWorkpiecePosition>::SharedPtr action_server_;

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
      rclcpp::Rate loop_rate(1);
      const auto goal = goal_handle->get_goal();
      std::string color = goal->color;

      // auto feedback = std::make_shared<GetWorkpiecePosition::Feedback>();

      auto result = std::make_shared<GetWorkpiecePosition::Result>();

      for(int i=0; i<5 && rclcpp::ok(); ++i)
      {
        // Check if there is a cancel request
        if (goal_handle->is_canceling())
        {
          // Set result coordinates to zero
          result->position.x = 0.0;
          result->position.y = 0.0;
          result->position.z = 0.0;
          goal_handle->canceled(result);
          RCLCPP_INFO(this->get_logger(), "Goal canceled");
          return;
        }
        // // Publish feedback
        // goal_handle->publish_feedback(feedback);
        // RCLCPP_INFO(this->get_logger(), "Publish feedback");

        loop_rate.sleep();
      }

      // Check if goal is done
      if (rclcpp::ok())
      {
        result->position.x = 1.0;  // Dummy values for example
        result->position.y = 2.0;
        result->position.z = 3.0;
        goal_handle->succeed(result);
        RCLCPP_INFO(this->get_logger(), "Goal succeeded");
      }
    }
  }; // class GetWorkpiecePositionActionServer

} // namespace get_workpiece_position_cpp

RCLCPP_COMPONENTS_REGISTER_NODE(get_workpiece_position_cpp::GetWorkpiecePositionActionServer)