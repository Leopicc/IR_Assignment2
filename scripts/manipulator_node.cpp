#include <memory>
#include <thread>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <control_msgs/action/gripper_command.hpp>

#include "group11_assignment_2/action/move_and_grasp.hpp"

using namespace std::chrono_literals;
using MoveAndGrasp = group11_assignment_2::action::MoveAndGrasp;
using GoalHandle = rclcpp_action::ServerGoalHandle<MoveAndGrasp>;
using GripperCommand = control_msgs::action::GripperCommand;


// PARAMETERS
// Gripper downwards (x, y, z, w)
static const double GRIPPER_DOWN_QUAT[4] = {-0, 1, 0, 0};

static const double GRIPPER_LENGTH = 0.085;

// Vertical offsets w.r.t. cube top
static const double GRASP_Z_OFFSET    = GRIPPER_LENGTH + 0.075;  // ~0.15
static const double APPROACH_Z_OFFSET = GRIPPER_LENGTH + 0.165;  // ~0.25

static const double GRIPPER_OPEN   = 0.0;
static const double GRIPPER_CLOSED = 1.0;

static const char* PLANNING_GROUP    = "ir_arm";
static const char* END_EFFECTOR_LINK = "tool0";
static const char* BASE_FRAME        = "base_link";


class ManipulatorNode : public rclcpp::Node
{
public:
  ManipulatorNode() : Node("manipulator_node")
  {
    RCLCPP_INFO(get_logger(), "Manipulator Node starting...");
  }

  void init()
  {
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), PLANNING_GROUP);

    move_group_->setMaxVelocityScalingFactor(0.5);
    move_group_->setMaxAccelerationScalingFactor(0.5);
    move_group_->setPlanningTime(30.0);
    move_group_->setGoalPositionTolerance(0.0001);
    move_group_->setGoalOrientationTolerance(0.001);
    move_group_->setNumPlanningAttempts(30.0);
    move_group_->setEndEffectorLink(END_EFFECTOR_LINK);
    move_group_->setPoseReferenceFrame(BASE_FRAME);

    RCLCPP_INFO(get_logger(), "MoveGroupInterface connected to group '%s'.", PLANNING_GROUP);

    gripper_client_ = rclcpp_action::create_client<GripperCommand>(
        this, "/gripper_controller/gripper_cmd");

    action_server_ = rclcpp_action::create_server<MoveAndGrasp>(
        this,
        "move_and_grasp",
        std::bind(&ManipulatorNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&ManipulatorNode::handle_cancel, this, std::placeholders::_1),
        std::bind(&ManipulatorNode::handle_accepted, this, std::placeholders::_1));

    // service server 
    home_service_ = this->create_service<std_srvs::srv::Trigger>(
        "go_home",
        std::bind(&ManipulatorNode::handle_go_home, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "Manipulator Node ready.");
  }

private:
  // MoveGroupInterface MoveIt interface
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  // Gripper service client
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_client_;
  // MoveAndGrasp action server
  rclcpp_action::Server<MoveAndGrasp>::SharedPtr action_server_;
  // Trigger service client
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr home_service_;
  // Initial arm configuration
  std::vector<double> home_joint_positions_;

  // ------------------------------
  //  Action server callbacks
  // ------------------------------
  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID &,
      std::shared_ptr<const MoveAndGrasp::Goal>)
  {
    RCLCPP_INFO(get_logger(), "Received pick & place goal.");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    std::thread{std::bind(&ManipulatorNode::execute, this, goal_handle)}.detach();
  }

  // ------------------------------
  //  Main execution
  // ------------------------------
  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    // Save the initial pose before the task starts
    if (home_joint_positions_.empty()) {
      home_joint_positions_ = move_group_->getCurrentJointValues();
      RCLCPP_INFO(get_logger(), "Home pose correctly saved.");
    }

    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<MoveAndGrasp::Feedback>();
    auto result = std::make_shared<MoveAndGrasp::Result>();

    if (!pick(goal->pos_iniziale, goal_handle, feedback)) {
      result->success = false;
      result->message = "Pick failed";
      goal_handle->abort(result);
      return;
    }

    if (!place(goal->pos_finale, goal_handle, feedback)) {
      result->success = false;
      result->message = "Place failed";
      goal_handle->abort(result);
      return;
    }

    result->success = true;
    result->message = "Pick & place completed";
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "Pick & place completed successfully.");
  }

  // ------------------------------
  //  Pick and place sequence
  // ------------------------------
  bool pick(const geometry_msgs::msg::Point &pos,
            const std::shared_ptr<GoalHandle> &goal_handle,
            std::shared_ptr<MoveAndGrasp::Feedback> &feedback)
  {
    set_gripper(GRIPPER_OPEN);

    feedback->current_step = "pick: moving above cube";
    goal_handle->publish_feedback(feedback);
    if (!move_to(pos.x, pos.y, pos.z + APPROACH_Z_OFFSET)) return false;

    feedback->current_step = "pick: lowering";
    goal_handle->publish_feedback(feedback);
    if (!move_to(pos.x, pos.y, pos.z + GRASP_Z_OFFSET)) return false;

    feedback->current_step = "pick: grasping";
    goal_handle->publish_feedback(feedback);
    set_gripper(GRIPPER_CLOSED);

    feedback->current_step = "pick: lifting";
    goal_handle->publish_feedback(feedback);
    if (!move_to(pos.x, pos.y, pos.z + APPROACH_Z_OFFSET)) return false;

    return true;
  }

  bool place(const geometry_msgs::msg::Point &pos,
             const std::shared_ptr<GoalHandle> &goal_handle,
             std::shared_ptr<MoveAndGrasp::Feedback> &feedback)
  {
    feedback->current_step = "place: moving above target";
    goal_handle->publish_feedback(feedback);
    if (!move_to(pos.x, pos.y, pos.z + APPROACH_Z_OFFSET)) return false;

    feedback->current_step = "place: lowering";
    goal_handle->publish_feedback(feedback);
    if (!move_to(pos.x, pos.y, pos.z + GRASP_Z_OFFSET)) return false;

    feedback->current_step = "place: releasing";
    goal_handle->publish_feedback(feedback);
    set_gripper(GRIPPER_OPEN);

    feedback->current_step = "place: retreating";
    goal_handle->publish_feedback(feedback);
    if (!move_to(pos.x, pos.y, pos.z + APPROACH_Z_OFFSET)) return false;

    return true;
  }

  // --------------------------------------------
  // Return home service callback
  // --------------------------------------------
  void handle_go_home(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    RCLCPP_INFO(get_logger(), "Return home request received. Planning...");

    if (home_joint_positions_.empty()) {
      RCLCPP_ERROR(get_logger(), "Error: Home position not memorized!");
      response->success = false;
      response->message = "Home position not available.";
      return;
    }

    move_group_->setStartStateToCurrentState();
    move_group_->setJointValueTarget(home_joint_positions_);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool ok = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (ok) {
      RCLCPP_INFO(get_logger(), "Home planning terminated. Begin movement.");
      move_group_->execute(plan);
      response->success = true;
      response->message = "Robot returned Home successfully.";
    } else {
      RCLCPP_ERROR(get_logger(), "Impossible to plan return Home!");
      response->success = false;
      response->message = "Planning Home trajectory failed.";
    }
  }

  // ------------------------------
  //  Robotic arm movement downwards
  // ------------------------------
  bool move_to(double x, double y, double z)
  {
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = BASE_FRAME;
    target.pose.position.x = x;
    target.pose.position.y = y;
    target.pose.position.z = z;
    target.pose.orientation.x = GRIPPER_DOWN_QUAT[0];
    target.pose.orientation.y = GRIPPER_DOWN_QUAT[1];
    target.pose.orientation.z = GRIPPER_DOWN_QUAT[2];
    target.pose.orientation.w = GRIPPER_DOWN_QUAT[3];

    move_group_->setStartStateToCurrentState();
    move_group_->setPoseTarget(target, END_EFFECTOR_LINK);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool ok = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (!ok) {
      RCLCPP_ERROR(get_logger(), "Planning failed for (%.2f, %.2f, %.2f)", x, y, z);
      return false;
    }

    move_group_->execute(plan);
    return true;
  }

  // ------------------------------
  //  Gripper control
  // ------------------------------
  void set_gripper(double position)
  {
    if (!gripper_client_->wait_for_action_server(2s)) {
      RCLCPP_ERROR(get_logger(), "Gripper action server not available");
      return;
    }

    auto goal = GripperCommand::Goal();
    goal.command.position = position;
    goal.command.max_effort = 10.0;

    gripper_client_->async_send_goal(goal);
    std::this_thread::sleep_for(1500ms);
  }
};


int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ManipulatorNode>();
  node->init();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
