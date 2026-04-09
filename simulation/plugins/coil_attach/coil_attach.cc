/**
 * Gazebo plugin: CoilAttach
 *
 * Simulates crane hook grabbing/releasing a steel coil.
 * When the hook link comes within contact distance of a coil model,
 * and an ATTACH command is received, a fixed joint is created
 * between the hook and the coil, making them move as one body.
 * A DETACH command destroys the joint.
 *
 * Subscribe: /crane/{ns}/attach_cmd  (std_msgs/String)
 *            "ATTACH <coil_model_name>" | "DETACH"
 * Publish:   /crane/{ns}/attach_state (std_msgs/String)
 *            "ATTACHED <coil_name>" | "DETACHED"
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

class CoilAttach : public ModelPlugin {
public:
    void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
        model_ = model;
        world_ = model->GetWorld();

        ns_ = "1";
        hook_link_name_ = "hook";
        attach_distance_ = 0.5;

        if (sdf->HasElement("ros_namespace"))
            ns_ = sdf->Get<std::string>("ros_namespace");
        if (sdf->HasElement("hook_link"))
            hook_link_name_ = sdf->Get<std::string>("hook_link");
        if (sdf->HasElement("attach_distance"))
            attach_distance_ = sdf->Get<double>("attach_distance");

        hook_link_ = model->GetLink(hook_link_name_);
        if (!hook_link_) {
            gzerr << "CoilAttach: hook link '" << hook_link_name_ << "' not found" << std::endl;
            return;
        }

#ifdef USE_ROS2
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
        node_ = std::make_shared<rclcpp::Node>("coil_attach_" + ns_);

        cmd_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/crane/" + ns_ + "/attach_cmd", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(cmd_mutex_);
                pending_cmd_ = msg->data;
            });

        state_pub_ = node_->create_publisher<std_msgs::msg::String>(
            "/crane/" + ns_ + "/attach_state", 10);
#endif

        update_connection_ = event::Events::ConnectWorldUpdateBegin(
            std::bind(&CoilAttach::OnUpdate, this));

        gzmsg << "CoilAttach loaded for model: " << model->GetName()
               << " hook: " << hook_link_name_ << std::endl;
    }

    void OnUpdate() {
#ifdef USE_ROS2
        rclcpp::spin_some(node_);
#endif
        ProcessCommand();
        PublishState();
    }

private:
    void ProcessCommand() {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (pending_cmd_.empty()) return;

        std::istringstream ss(pending_cmd_);
        std::string action;
        ss >> action;

        if (action == "ATTACH") {
            std::string coil_name;
            ss >> coil_name;
            Attach(coil_name);
        } else if (action == "DETACH") {
            Detach();
        }
        pending_cmd_.clear();
    }

    void Attach(const std::string &coil_name) {
        if (attached_joint_) {
            gzwarn << "CoilAttach: already attached to " << attached_coil_name_ << std::endl;
            return;
        }

        auto coil_model = world_->ModelByName(coil_name);
        if (!coil_model) {
            gzerr << "CoilAttach: coil model '" << coil_name << "' not found" << std::endl;
            return;
        }

        auto coil_link = coil_model->GetLink("coil_body");
        if (!coil_link) {
            coil_link = coil_model->GetLinks().front();
        }

        // Check distance
        auto hook_pos = hook_link_->WorldPose().Pos();
        auto coil_pos = coil_link->WorldPose().Pos();
        double dist = hook_pos.Distance(coil_pos);

        if (dist > attach_distance_) {
            gzwarn << "CoilAttach: too far (" << dist << " m > " << attach_distance_ << " m)" << std::endl;
            return;
        }

        // Create fixed joint
        attached_joint_ = world_->Physics()->CreateJoint("fixed", model_);
        attached_joint_->SetName("coil_attach_joint");
        attached_joint_->Attach(hook_link_, coil_link);
        attached_joint_->Load(hook_link_, coil_link, ignition::math::Pose3d::Zero);
        attached_joint_->Init();

        attached_coil_name_ = coil_name;
        gzmsg << "CoilAttach: attached " << coil_name << " (dist=" << dist << " m)" << std::endl;
    }

    void Detach() {
        if (!attached_joint_) {
            return;
        }
        attached_joint_->Detach();
        attached_joint_.reset();
        gzmsg << "CoilAttach: detached " << attached_coil_name_ << std::endl;
        attached_coil_name_.clear();
    }

    void PublishState() {
#ifdef USE_ROS2
        auto msg = std::make_unique<std_msgs::msg::String>();
        if (attached_joint_) {
            msg->data = "ATTACHED " + attached_coil_name_;
        } else {
            msg->data = "DETACHED";
        }
        state_pub_->publish(std::move(msg));
#endif
    }

    physics::ModelPtr model_;
    physics::WorldPtr world_;
    physics::LinkPtr hook_link_;
    physics::JointPtr attached_joint_;

    std::string ns_;
    std::string hook_link_name_;
    std::string attached_coil_name_;
    double attach_distance_;

    std::string pending_cmd_;
    std::mutex cmd_mutex_;

    event::ConnectionPtr update_connection_;

#ifdef USE_ROS2
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
#endif
};

GZ_REGISTER_MODEL_PLUGIN(CoilAttach)

}  // namespace gazebo
