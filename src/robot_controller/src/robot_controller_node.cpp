#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "robot_interfaces/action/collect.hpp"
#include <cmath>
#include <chrono>
#include <thread>

using sgh = rclcpp_action::ServerGoalHandle<robot_interfaces::action::Collect>;

class RobotControllerNode : public rclcpp::Node
{
public:
    RobotControllerNode() : Node("robot_controller")
    {
        declare_parameter("micro_robot_speed", 0.1);
        micro_robot_speed = get_parameter("micro_robot_speed").get_value<double>();
        action_server = rclcpp_action::create_server<robot_interfaces::action::Collect>(
            this,
            "robot_controller/collect",
            std::bind(&RobotControllerNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&RobotControllerNode::handle_cancel, this, std::placeholders::_1),
            std::bind(&RobotControllerNode::handle_accepted, this, std::placeholders::_1));
        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        RCLCPP_INFO(this->get_logger(), "begin hahaha");
    }
    
private:
   bool log_print=false;
   bool has_accepted=false;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    double micro_robot_speed;
    rclcpp_action::Server<robot_interfaces::action::Collect>::SharedPtr action_server;

    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &uuid,
                                           std::shared_ptr<const robot_interfaces::action::Collect::Goal> goal)
    {
        (void)uuid;
        if (goal->micro_robot_speed <= 0.0) {
            RCLCPP_INFO(this->get_logger(), "wrong");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if(!log_print){
        RCLCPP_INFO(this->get_logger(), "收到回收请求，速度: %.2f，目标位置: (%.2f, %.2f)",
                   goal->micro_robot_speed, goal->target_x, goal->target_y);
                log_print=true;}
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<sgh> goal_handle)
    {
        (void)goal_handle;
        RCLCPP_INFO(this->get_logger(), "cancel");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<sgh> goal_handle)
    {
        if(!has_accepted)
        {
        RCLCPP_INFO(this->get_logger(), "accepted");
        has_accepted=true;
        }
        std::thread{std::bind(&RobotControllerNode::execute, this, std::placeholders::_1), goal_handle}.detach();
    }

    void execute(const std::shared_ptr<sgh> goal_handle)
    {
        rclcpp::Rate rate(10);
        auto feedback = std::make_shared<robot_interfaces::action::Collect::Feedback>();
        auto result = std::make_shared<robot_interfaces::action::Collect::Result>();
        double x = 0.0, y = 0.0;
        const double target_x = goal_handle->get_goal()->target_x;
        const double target_y = goal_handle->get_goal()->target_y;

        while (rclcpp::ok()) {
            if (goal_handle->is_canceling()) {
                result->success = false;
                goal_handle->canceled(result);
                RCLCPP_INFO(this->get_logger(), "canceled");
                return;
            }

            double dx = target_x - x;
            double dy = target_y - y;
            double distance = std::hypot(dx, dy);

            if (distance < 0.25) {  // 到达目标附近
                result->success = true;
                result->message = "reached";
                goal_handle->succeed(result);
                RCLCPP_INFO(this->get_logger(), "succeed");
                return;
            }

            // 计算步长（基于请求的速度）
            double step = goal_handle->get_goal()->micro_robot_speed * 0.1;
            if (step > distance) {
                step = distance;
            }
            x += dx / distance * step;
            y += dy / distance * step;

            // 发布TF和反馈
            feedback->distance = distance;
            geometry_msgs::msg::TransformStamped transform_stamped;
            transform_stamped.header.stamp = this->now();
            transform_stamped.header.frame_id = "base_link";
            transform_stamped.child_frame_id = "micro_robot";
            transform_stamped.transform.translation.x = x;
            transform_stamped.transform.translation.y = y;
            transform_stamped.transform.translation.z = 0.0;
            tf_broadcaster->sendTransform(transform_stamped);

            const double initial_distance = std::hypot(target_x, target_y);
            feedback->progress = static_cast<float>((initial_distance - distance) / initial_distance);
            goal_handle->publish_feedback(feedback);
            RCLCPP_DEBUG(this->get_logger(), "当前位置: (%.2f, %.2f)，距离目标: %.2f m，进度: %.2f",
                        x, y, distance, feedback->progress);

            rate.sleep();
        }
    }
}; 

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}