#include <rclcpp/rclcpp.hpp>
#include "robot_interfaces/msg/robot_state.hpp"
#include "robot_interfaces/msg/target.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/pose_stamped.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <cmath>
#include "robot_interfaces/action/collect.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
using namespace std::chrono_literals;

class RobotTrackerNode : public rclcpp::Node
{
public:
    RobotTrackerNode() : Node("robot_tracker"),
                         has_collected(false),
                         static_timer(0.0),
                         last_time(this->now()),
                         static_log_printed(false),
                         recovery_requested(false)
    {
        declare_parameter("filter_alpha", 0.5);
        declare_parameter("static_threshold", 0.1);
        declare_parameter("static_duration", 2.0);
        filter_alpha = get_parameter("filter_alpha").as_double();
        static_threshold = get_parameter("static_threshold").as_double();
        static_duration = get_parameter("static_duration").as_double();
        
        robot_sub = create_subscription<robot_interfaces::msg::RobotState>(
            "robot/sensors/observed",
            10,
            std::bind(&RobotTrackerNode::robot_callback, this, std::placeholders::_1)
        );
        
        target_pub = create_publisher<robot_interfaces::msg::Target>(
            "robot/tracker/target", 
            10
        );

        tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

        timer = this->create_wall_timer(
            100ms,
            std::bind(&RobotTrackerNode::timer_callback, this)
        );

        collect_client = rclcpp_action::create_client<robot_interfaces::action::Collect>(
            this,
            "robot_controller/collect"
        );
    }

private:
    double filter_alpha;
    double static_threshold;
    double static_duration;
    rclcpp::Subscription<robot_interfaces::msg::RobotState>::SharedPtr robot_sub;
    rclcpp::Publisher<robot_interfaces::msg::Target>::SharedPtr target_pub;
    rclcpp::TimerBase::SharedPtr timer;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    geometry_msgs::msg::PoseStamped filtered_pose;
    geometry_msgs::msg::PoseStamped last_pose;
    double static_timer;
    rclcpp::Time last_time;
    bool has_collected;
    bool static_log_printed;
    // 动作客户端及请求状态标记
    rclcpp_action::Client<robot_interfaces::action::Collect>::SharedPtr collect_client;
    bool recovery_requested;

    void robot_callback(const robot_interfaces::msg::RobotState::SharedPtr msg)
    {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.stamp = this->now();
        pose_stamped.header.frame_id = "base_link";
        pose_stamped.pose.position.x = msg->x;
        pose_stamped.pose.position.y = msg->y;
        pose_stamped.pose.position.z = 0.0;
        pose_stamped.pose.orientation.w = 1.0;

        geometry_msgs::msg::PoseStamped world_pose;
        try {
            world_pose = tf_buffer->transform(pose_stamped, "world", 100ms);
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "TF转换失败: %s", ex.what());
            return;
        }

        if (!has_collected) {
            filtered_pose = world_pose;
            last_pose = filtered_pose;
            has_collected = true;
        } else {
            filtered_pose.pose.position.x = filter_alpha * filtered_pose.pose.position.x 
                                          + (1 - filter_alpha) * world_pose.pose.position.x;
            filtered_pose.pose.position.y = filter_alpha * filtered_pose.pose.position.y 
                                          + (1 - filter_alpha) * world_pose.pose.position.y;
            filtered_pose.header.stamp = this->now();
            filtered_pose.header.frame_id = "world";
        }
    }

    void timer_callback()
    {
        if (!has_collected) {
            return;
        }

        rclcpp::Time now = this->now();
        double dt = (now - last_time).seconds();
        last_time = now;

        if (dt < 1e-6) {
            return;
        }

        double vx = (filtered_pose.pose.position.x - last_pose.pose.position.x) / dt;
        double vy = (filtered_pose.pose.position.y - last_pose.pose.position.y) / dt;

        robot_interfaces::msg::Target target_msg;
        target_msg.x = filtered_pose.pose.position.x;
        target_msg.y = filtered_pose.pose.position.y;
        target_msg.vx = vx;
        target_msg.vy = vy;
        target_pub->publish(target_msg);

        double pose_change = std::hypot(
            filtered_pose.pose.position.x - last_pose.pose.position.x,
            filtered_pose.pose.position.y - last_pose.pose.position.y
        );

        if (pose_change < static_threshold) {
            static_timer += dt;
            if (static_timer > static_duration) {
                if (!static_log_printed) {
                    RCLCPP_INFO(this->get_logger(), "目标已静止（持续%.2fs）", static_timer);
                    static_log_printed = true;
                }
                if (!recovery_requested) {
                    if (!collect_client->wait_for_action_server(1s)) {
                        RCLCPP_WARN(this->get_logger(), "回收服务端未上线，重试...");
                        return;
                    }
                
                    auto goal_msg = robot_interfaces::action::Collect::Goal();
                    goal_msg.micro_robot_speed = 0.2;  // float64类型
                    goal_msg.target_x = filtered_pose.pose.position.x;  
                    goal_msg.target_y = filtered_pose.pose.position.y; 

                    auto send_goal_options = rclcpp_action::Client<robot_interfaces::action::Collect>::SendGoalOptions();
                    send_goal_options.goal_response_callback = 
                        [this](const rclcpp_action::ClientGoalHandle<robot_interfaces::action::Collect>::SharedPtr &goal_handle) {
                            if (!goal_handle) {
                                RCLCPP_ERROR(this->get_logger(), "回收请求被拒绝");
                            } else {
                                RCLCPP_INFO(this->get_logger(), "回收请求已接受");
                                recovery_requested = true;
                            }
                        };
                    send_goal_options.result_callback =
                        [this](const rclcpp_action::ClientGoalHandle<robot_interfaces::action::Collect>::WrappedResult &result) {
                            switch (result.code) {
                                case rclcpp_action::ResultCode::SUCCEEDED:
                                    RCLCPP_INFO(this->get_logger(), "回收成功：%s", result.result->message.c_str());
                                    break;
                                case rclcpp_action::ResultCode::ABORTED:
                                    RCLCPP_ERROR(this->get_logger(), "回收失败");
                                    break;
                                case rclcpp_action::ResultCode::CANCELED:
                                    RCLCPP_WARN(this->get_logger(), "回收被取消");
                                    break;
                                default:
                                    RCLCPP_ERROR(this->get_logger(), "回收结果未知");
                                    break;
                            }
                        };
                    collect_client->async_send_goal(goal_msg, send_goal_options);
                }
            }
        } else {
            static_timer = 0.0;
            static_log_printed = false;
            recovery_requested = false;
        }

        last_pose = filtered_pose;
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotTrackerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}