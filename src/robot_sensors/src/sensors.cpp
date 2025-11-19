#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/robot_state.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include <fstream>
#include <vector>
#include <string>
#include <sstream>
#include "geometry_msgs/msg/quaternion.hpp"
class sensor: public rclcpp::Node
{
public:
    sensor(const std::string& name) : rclcpp::Node(name)
    {
       declare_parameter("frequency",10.0);
       declare_parameter("data_file_path","");
       declare_parameter("obersavtion_frame","");
       double freq=get_parameter("frequency").get_value<double>();
       std::string file_path=get_parameter("data_file_path").get_value<std::string>();
       std::string obersavtion_frame=get_parameter("obersavtion_frame").get_value<std::string>();
       state_pub=this->create_publisher<robot_interfaces::msg::RobotState>("robot/sensors/observed",10);
       tf_broadcaster=std::make_unique<tf2_ros::TransformBroadcaster>(this);
       read_file(file_path);
      timer = this->create_wall_timer(
    std::chrono::microseconds((int)(1e6 / freq)),  
    std::bind(&sensor::timer_callback, this)       
);
    }
private:
     rclcpp::Publisher<robot_interfaces::msg::RobotState>::SharedPtr state_pub;
     std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
     rclcpp::TimerBase::SharedPtr timer;
     int current=0;
     struct point 
     {
        float target_base_x;
        float target_base_y;
        float base_world_x;
        float base_world_y;
     };
     std::vector<point>data;
     void read_file(const std::string &file_path)
     {
        std::ifstream file(file_path);
        if(!file.is_open())
        {
            RCLCPP_INFO(this->get_logger(),"fuck");
            return;
        }
        std::string line;
        while(std::getline(file,line))
        {
            point p;
            std::istringstream iss(line);
            if(iss>>p.target_base_x>>p.target_base_y>>p.base_world_x>>p.base_world_y)
            {
                data.push_back(p);
            }
            else {
                RCLCPP_INFO(this->get_logger(),"fuck you");
            }
        }
        file.close();
        RCLCPP_INFO(this->get_logger(),"success");
     }
     void timer_callback()
     {
         if(data.size()==0)
         {
            RCLCPP_INFO(this->get_logger(),"shit");
            return;
         }
         auto &current_data=data[current];
         current=(current+1)%data.size();
         robot_interfaces::msg::RobotState msg;
         msg.x=current_data.target_base_x;
         msg.y=current_data.target_base_y;
         state_pub->publish(msg);
         geometry_msgs::msg::TransformStamped transformed;
         transformed.header.stamp=this->get_clock()->now();
         transformed.header.frame_id="base_link";
         transformed.child_frame_id="target_link";
         transformed.transform.translation.x=current_data.target_base_x;
         transformed.transform.translation.y=current_data.target_base_y;
         transformed.transform.translation.z=0;
         tf_broadcaster->sendTransform(transformed);
         geometry_msgs::msg::TransformStamped transform2;
         transform2.header.stamp=this->get_clock()->now();
         transform2.header.frame_id="world";
         transform2.child_frame_id="base_link";
         transform2.transform.translation.x=current_data.base_world_x;
         transform2.transform.translation.y=current_data.base_world_y;
         transform2.transform.translation.z=0;
         tf_broadcaster->sendTransform(transform2);
     }
};
int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node=std::make_shared<sensor>("sensor");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}