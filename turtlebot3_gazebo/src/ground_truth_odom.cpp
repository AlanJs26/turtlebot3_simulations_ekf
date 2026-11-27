#include <cstdlib>
#include <string>

#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace gazebo
{

class GroundTruthOdomPlugin : public ModelPlugin
{
public:

    GroundTruthOdomPlugin() : ModelPlugin()
    {
    }

    void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
    {
      model_ = model;

      link_ = model_->GetLink("base_link");

      if (!link_)
      {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "[GroundTruthOdomPlugin] base_link não encontrado!");
        return;
      }

      if (!rclcpp::ok())
      {
        rclcpp::init(0, nullptr);
      }

      double default_rate = 30.0;
      if (sdf && sdf->HasElement("update_rate"))
      {
        default_rate = sdf->Get<double>("update_rate");
      }
      if (const char* env_rate = std::getenv("GROUND_TRUTH_UPDATE_RATE"))
      {
        try
        {
          default_rate = std::stod(env_rate);
        }
        catch (...)
        {
        }
      }

      node_ = std::make_shared<rclcpp::Node>("ground_truth_odom");
      update_rate_ = node_->declare_parameter<double>("update_rate", default_rate);
      update_period_ = (update_rate_ > 0.0) ? (1.0 / update_rate_) : 0.0;

      param_cb_handle_ = node_->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params)
        {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto & p : params)
          {
            if (p.get_name() == "update_rate")
            {
              double val = p.as_double();
              if (val < 0.0)
              {
                result.successful = false;
                result.reason = "update_rate deve ser >= 0.0";
                return result;
              }
              update_rate_ = val;
              update_period_ = (update_rate_ > 0.0) ? (1.0 / update_rate_) : 0.0;
              RCLCPP_INFO(node_->get_logger(),
                "[GroundTruthOdomPlugin] update_rate atualizado para %.2f Hz.", update_rate_);
            }
          }
          return result;
        });

      pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
          "/odom_gt", 10);

      update_connection_ =
        event::Events::ConnectWorldUpdateBegin(
            std::bind(&GroundTruthOdomPlugin::OnUpdate, this));

      last_time_ = model_->GetWorld()->SimTime();

      RCLCPP_INFO(node_->get_logger(),
        "[GroundTruthOdomPlugin] Inicializado (update_rate = %.2f Hz).", update_rate_);
    }

private:

    void OnUpdate()
    {
        rclcpp::spin_some(node_);

        const gazebo::common::Time current_time = model_->GetWorld()->SimTime();
        if (current_time < last_time_)
        {
          last_time_ = current_time;
        }
        if (update_period_ > 0.0 && (current_time - last_time_).Double() < update_period_)
        {
          return;
        }
        last_time_ = current_time;

        auto pose = link_->WorldPose();
        auto lin_vel = link_->WorldLinearVel();
        auto ang_vel = link_->WorldAngularVel();

        nav_msgs::msg::Odometry msg;

        msg.header.stamp = node_->now();
        msg.header.frame_id = "world";
        msg.child_frame_id = "base_link";

        msg.pose.pose.position.x = pose.Pos().X();
        msg.pose.pose.position.y = pose.Pos().Y();
        msg.pose.pose.position.z = pose.Pos().Z();

        msg.pose.pose.orientation.x = pose.Rot().X();
        msg.pose.pose.orientation.y = pose.Rot().Y();
        msg.pose.pose.orientation.z = pose.Rot().Z();
        msg.pose.pose.orientation.w = pose.Rot().W();

        msg.twist.twist.linear.x = lin_vel.X();
        msg.twist.twist.linear.y = lin_vel.Y();
        msg.twist.twist.linear.z = lin_vel.Z();

        msg.twist.twist.angular.x = ang_vel.X();
        msg.twist.twist.angular.y = ang_vel.Y();
        msg.twist.twist.angular.z = ang_vel.Z();

        pub_->publish(msg);
    }

private:

    physics::ModelPtr model_;
    physics::LinkPtr link_;

    event::ConnectionPtr update_connection_;

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    double update_rate_{30.0};
    double update_period_{1.0 / 30.0};
    gazebo::common::Time last_time_;
};

GZ_REGISTER_MODEL_PLUGIN(GroundTruthOdomPlugin)

}
