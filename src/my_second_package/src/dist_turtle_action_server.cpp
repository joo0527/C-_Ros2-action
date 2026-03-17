#include <memory>
#include <thread>
#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "turtlesim/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "my_first_package_msgs/action/dist_turtle.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

using namespace std::placeholders;

class DistTurtleServer : public rclcpp::Node
{
public:
    using DistTurtleAction = my_first_package_msgs::action::DistTurtle;
    using GoalHandleDistTurtle = rclcpp_action::ServerGoalHandle<DistTurtleAction>;

    // 현재 위치를 외부(Subscriber 노드)에서 업데이트할 수 있도록 public으로 선언
    turtlesim::msg::Pose current_pose;

    DistTurtleServer() : Node("dist_turtle_action_server")
    {
        total_dist_ = 0.0;
        is_first_time_ = true;

        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);

        action_server_ = rclcpp_action::create_server<DistTurtleAction>(
            this,
            "dist_turtle",
            std::bind(&DistTurtleServer::handle_goal, this, _1, _2),
            std::bind(&DistTurtleServer::handle_cancel, this, _1),
            std::bind(&DistTurtleServer::handle_accepted, this, _1)
        );

        this->declare_parameter("quantile_time", 0.75);
        this->declare_parameter("almost_goal_time", 0.95);

        quantile_time_ = this->get_parameter("quantile_time").as_double();
        almost_time_ = this->get_parameter("almost_goal_time").as_double();

        RCLCPP_INFO(this->get_logger(), "Dist turtle action server is started.");
        
        callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&DistTurtleServer::parameter_callback, this, _1));
    }

private:
    rclcpp_action::Server<DistTurtleAction>::SharedPtr action_server_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr callback_handle_;

    double total_dist_;
    bool is_first_time_;
    turtlesim::msg::Pose previous_pose_;
    double quantile_time_;
    double almost_time_;

    // 파라미터 변경 콜백
    rcl_interfaces::msg::SetParametersResult parameter_callback(const std::vector<rclcpp::Parameter> &params)
    {
        auto result = rcl_interfaces::msg::SetParametersResult();
        result.successful = true;
        for (const auto &param : params) {
            if (param.get_name() == "quantile_time") quantile_time_ = param.as_double();
            if (param.get_name() == "almost_goal_time") almost_time_ = param.as_double();
            RCLCPP_INFO(this->get_logger(), "%s is changed to %f", param.get_name().c_str(), param.as_double());
        }
        return result;
    }

    double calc_diff_pose() {
        if (is_first_time_) {
            previous_pose_ = current_pose;
            is_first_time_ = false;
        }
        double diff = std::sqrt(std::pow(current_pose.x - previous_pose_.x, 2) + 
                                std::pow(current_pose.y - previous_pose_.y, 2));
        previous_pose_ = current_pose;
        return diff;
    }

    // 액션 핸들러들
    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &, std::shared_ptr<const DistTurtleAction::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleDistTurtle>) {
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandleDistTurtle> goal_handle) {
        std::thread{std::bind(&DistTurtleServer::execute_callback, this, _1), goal_handle}.detach();
    }

    void execute_callback(const std::shared_ptr<GoalHandleDistTurtle> goal_handle)
    {
        const auto goal = goal_handle->get_goal();
        auto feedback = std::make_shared<DistTurtleAction::Feedback>();
        auto result = std::make_shared<DistTurtleAction::Result>();
        auto msg = geometry_msgs::msg::Twist();

        msg.linear.x = goal->linear_x;
        msg.angular.z = goal->angular_z;

        rclcpp::WallRate loop_rate(100); // 100Hz (0.01s)

        while (rclcpp::ok()) {
            total_dist_ += calc_diff_pose();
            feedback->remained_dist = goal->dist - total_dist_;
            
            goal_handle->publish_feedback(feedback);
            publisher_->publish(msg);

            double tmp = std::abs(feedback->remained_dist - (goal->dist * quantile_time_));

            if (tmp < 0.02) {
                RCLCPP_INFO(this->get_logger(), "The turtle passes the %f point. : %f", quantile_time_, tmp);
            }

            if (feedback->remained_dist < 0.2) break;
            loop_rate.sleep();
        }

        result->pos_x = current_pose.x;
        result->pos_y = current_pose.y;
        result->pos_theta = current_pose.theta;
        result->result_dist = total_dist_;

        total_dist_ = 0.0;
        is_first_time_ = true;
        goal_handle->succeed(result);
    }
};

// 파이썬의 TurtleSub_Action 클래스 대응
class TurtleSub_Action : public rclcpp::Node {
public:
    TurtleSub_Action(std::shared_ptr<DistTurtleServer> ac_server) 
    : Node("turtle_sub_action_node"), ac_server_(ac_server) {
        sub_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10, std::bind(&TurtleSub_Action::callback, this, _1));
    }
private:
    void callback(const turtlesim::msg::Pose::SharedPtr msg) {
        ac_server_->current_pose = *msg;
    }
    std::shared_ptr<DistTurtleServer> ac_server_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    auto ac_node = std::make_shared<DistTurtleServer>();
    auto sub_node = std::make_shared<TurtleSub_Action>(ac_node);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(ac_node);
    executor.add_node(sub_node);
    
    executor.spin();
    rclcpp::shutdown();
    return 0;
}