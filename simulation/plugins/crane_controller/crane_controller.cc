/**
 * Gazebo plugin: CraneController
 *
 * Controls an overhead bridge crane model via ROS 2 topics:
 *   Subscribe: /crane/{ns}/command  (std_msgs/String)
 *              Format: "MOVE_BRIDGE <x>" | "MOVE_TROLLEY <y>" | "HOIST <z>" | "STOP"
 *   Publish:   /crane/{ns}/state    (std_msgs/String)
 *              Format: "<STATE> <bridge_x> <trolley_y> <hoist_z>"
 *
 * Drives prismatic joints: bridge_x (X-axis), trolley_y (Y-axis), hoist_z (Z-axis).
 */

#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>

#include <string>
#include <mutex>
#include <memory>

#ifdef USE_ROS2
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#endif

namespace gazebo {

class CraneController : public ModelPlugin {
public:
    void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
        model_ = model;
        world_ = model->GetWorld();

        // Read joint names from SDF
        std::string bridge_name = "bridge_x";
        std::string trolley_name = "trolley_y";
        std::string hoist_name = "hoist_z";
        ns_ = "1";

        if (sdf->HasElement("bridge_joint"))
            bridge_name = sdf->Get<std::string>("bridge_joint");
        if (sdf->HasElement("trolley_joint"))
            trolley_name = sdf->Get<std::string>("trolley_joint");
        if (sdf->HasElement("hoist_joint"))
            hoist_name = sdf->Get<std::string>("hoist_joint");
        if (sdf->HasElement("ros_namespace"))
            ns_ = sdf->Get<std::string>("ros_namespace");

        bridge_joint_ = model->GetJoint(bridge_name);
        trolley_joint_ = model->GetJoint(trolley_name);
        hoist_joint_ = model->GetJoint(hoist_name);

        if (!bridge_joint_ || !trolley_joint_ || !hoist_joint_) {
            gzerr << "CraneController: missing joints" << std::endl;
            return;
        }

#ifdef USE_ROS2
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
        node_ = std::make_shared<rclcpp::Node>("crane_controller_" + ns_);

        cmd_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/crane/" + ns_ + "/command", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(cmd_mutex_);
                pending_cmd_ = msg->data;
            });

        state_pub_ = node_->create_publisher<std_msgs::msg::String>(
            "/crane/" + ns_ + "/state", 10);
#endif

        update_connection_ = event::Events::ConnectWorldUpdateBegin(
            std::bind(&CraneController::OnUpdate, this));

        gzmsg << "CraneController loaded for model: " << model->GetName()
               << " ns: " << ns_ << std::endl;
    }

    void OnUpdate() {
#ifdef USE_ROS2
        rclcpp::spin_some(node_);
#endif
        ProcessCommand();
        ApplyControl();
        PublishState();
    }

private:
    void ProcessCommand() {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (pending_cmd_.empty()) return;

        std::istringstream ss(pending_cmd_);
        std::string action;
        ss >> action;

        if (action == "MOVE_BRIDGE") {
            ss >> target_bridge_;
            state_name_ = "POSITIONING";
        } else if (action == "MOVE_TROLLEY") {
            ss >> target_trolley_;
            state_name_ = "POSITIONING";
        } else if (action == "HOIST") {
            double z;
            ss >> z;
            target_hoist_ = z;
            if (z < current_hoist_) {
                state_name_ = "LIFTING";
            } else {
                state_name_ = "LOWERING";
            }
        } else if (action == "STOP") {
            target_bridge_ = bridge_joint_->Position(0);
            target_trolley_ = trolley_joint_->Position(0);
            target_hoist_ = hoist_joint_->Position(0);
            state_name_ = "IDLE";
        }
        pending_cmd_.clear();
    }

    void ApplyControl() {
        // PID-like position control for each axis
        double kp = 500.0;
        double kd = 50.0;

        auto apply = [&](physics::JointPtr joint, double target) {
            double pos = joint->Position(0);
            double vel = joint->GetVelocity(0);
            double force = kp * (target - pos) - kd * vel;
            joint->SetForce(0, force);
        };

        apply(bridge_joint_, target_bridge_);
        apply(trolley_joint_, target_trolley_);
        apply(hoist_joint_, target_hoist_);

        current_hoist_ = hoist_joint_->Position(0);

        // Auto-detect IDLE when all joints near target
        double err_b = std::abs(bridge_joint_->Position(0) - target_bridge_);
        double err_t = std::abs(trolley_joint_->Position(0) - target_trolley_);
        double err_h = std::abs(hoist_joint_->Position(0) - target_hoist_);

        if (err_b < 0.05 && err_t < 0.05 && err_h < 0.05 && state_name_ != "IDLE") {
            if (state_name_ == "LIFTING" || state_name_ == "LOWERING") {
                // Transition: if was lifting, now it's ready to move
            } else if (state_name_ == "POSITIONING") {
                state_name_ = "IDLE";
            }
        }
    }

    void PublishState() {
#ifdef USE_ROS2
        auto msg = std::make_unique<std_msgs::msg::String>();
        std::ostringstream ss;
        ss << state_name_ << " "
           << bridge_joint_->Position(0) << " "
           << trolley_joint_->Position(0) << " "
           << hoist_joint_->Position(0);
        msg->data = ss.str();
        state_pub_->publish(std::move(msg));
#endif
    }

    physics::ModelPtr model_;
    physics::WorldPtr world_;
    physics::JointPtr bridge_joint_;
    physics::JointPtr trolley_joint_;
    physics::JointPtr hoist_joint_;

    std::string ns_;
    std::string state_name_ = "IDLE";
    std::string pending_cmd_;
    std::mutex cmd_mutex_;

    double target_bridge_ = 0.0;
    double target_trolley_ = 0.0;
    double target_hoist_ = 0.0;
    double current_hoist_ = 0.0;

    event::ConnectionPtr update_connection_;

#ifdef USE_ROS2
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
#endif
};

GZ_REGISTER_MODEL_PLUGIN(CraneController)

}  // namespace gazebo
