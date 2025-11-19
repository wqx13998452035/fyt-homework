#include"rclcpp/rclcpp.hpp"
#include"robot_interfaces/msg/control.hpp"
#include"robot_interfaces/srv/set_mode.hpp"
#include"tf2_ros/buffer.h"
#include"tf2_ros/transform_listener.h"
#include"geometry_msgs/msg/transform_stamped.h"
#include<cmath>
#include"robot_interfaces/msg/target.hpp"
using namespace std::chrono_literals;
class RobotSolverNode : public rclcpp::Node
{
    public:
    RobotSolverNode()
    : Node("robot_solver_node")
    {
        declare_parameter("bullet_speed", 1.0);
        declare_parameter("hit_mode", "none");
        bullet_speed = get_parameter("bullet_speed").get_value<double>();
        hit_mode = get_parameter("hit_mode").get_value<std::string>();
        target_sub=this->create_subscription<robot_interfaces::msg::Target>("robot/tracker/target",10,std::bind(&RobotSolverNode::target_callback,this,std::placeholders::_1));
        control_pub=this->create_publisher<robot_interfaces::msg::Control>("robot_solver/control",10);
        tf_buffer=std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener=std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
        set_mode_srv=this->create_service<robot_interfaces::srv::SetMode>("robot_solver/set_mode",std::bind(&RobotSolverNode::set_mode_callback,this,std::placeholders::_1,std::placeholders::_2));
    }
    private:
    double bullet_speed;
    std::string hit_mode;
    rclcpp::Subscription<robot_interfaces::msg::Target>::SharedPtr target_sub;
    rclcpp::Publisher<robot_interfaces::msg::Control>::SharedPtr control_pub;
    std::unique_ptr<tf2_ros::Buffer>tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener>tf_listener;
    rclcpp::Service<robot_interfaces::srv::SetMode>::SharedPtr set_mode_srv;
    void target_callback(const robot_interfaces::msg::Target::SharedPtr msg)
    {
        double target_x=msg->x;
        double target_y=msg->y;
        double target_vx=msg->vx;
        double target_vy=msg->vy;
        double rel_x=msg->x;
        double rel_y=msg->y;
        double rel_vx=msg->vx;
        double rel_vy=msg->vy;
        double hit_angle=std::atan2(rel_y,rel_x)*180.0/M_PI;
        bool fire=false;
        if(hit_mode=="positive")
        {
            double distance=std::hypot(rel_x,rel_y);
            double time=distance/bullet_speed;
            double predict_x=rel_x+time*rel_vx;
            double predict_y=rel_y+time*rel_vy;
            double predict_distance=std::hypot(predict_x,predict_y);
            fire=(predict_distance<=0.25);
        }
        else if(hit_mode=="passive")
        {
            if(std::abs(hit_angle)<10.0)
            {
                double distance=std::hypot(rel_x,rel_y);
            double time=distance/bullet_speed;
            double predict_x=rel_x+time*rel_vx;
            double predict_y=rel_y+time*rel_vy;
            double predict_distance=std::hypot(predict_x,predict_y);
            fire=(predict_distance<=0.25);
            }
        }
        robot_interfaces::msg::Control c_msg;
        c_msg.angle=hit_angle;
        c_msg.fire=fire;
        control_pub->publish(c_msg);
    }
    void set_mode_callback(const robot_interfaces::srv::SetMode::Request::SharedPtr request,robot_interfaces::srv::SetMode::Response::SharedPtr response)
    {
        if(request->mode=="passive"||request->mode=="positive")
        {
            hit_mode=request->mode;
            response->success=true;
            response->message="success";
        }
        else
        {
            response->success=false;
            response->message="invalid mode";
        }
        RCLCPP_INFO(this->get_logger(),"set mode to %s",request->mode.c_str());
    }

};
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);   
    auto node=std::make_shared<RobotSolverNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
