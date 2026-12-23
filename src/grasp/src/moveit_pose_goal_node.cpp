// moveit_pose_goal_node.cpp
// 接收目标位姿(PoseStamped)后,调用 piper_no_gripper_moveit 的 move_group
// 进行 plan & execute 的节点
#include <algorithm>
#include <limits>
#include "sensor_msgs/msg/joint_state.hpp"
#include <cmath>
#include <stdexcept>
#include <memory>
#include "touch_click.hpp"
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <chrono>

#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "demo_msgs/msg/pose_goal.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "moveit_msgs/msg/constraints.hpp"
#include "moveit_msgs/msg/orientation_constraint.hpp"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/trajectory_processing/iterative_time_parameterization.h"

class MoveitPoseGoalNode : public rclcpp::Node
{
public:
    MoveitPoseGoalNode() : Node("moveit_pose_goal_node")
    {
        // 声明参数
        this->declare_parameter<std::string>("planning_group", "arm");
        this->declare_parameter<std::string>("end_effector_link", "link6");
        this->declare_parameter<std::string>("pose_topic", "/target_pose");
        this->declare_parameter<double>("planning_time", 5.0);
        this->declare_parameter<double>("goal_position_tolerance", 0.001);
        this->declare_parameter<double>("goal_orientation_tolerance", 0.001);
        this->declare_parameter<int>("plan_attempts", 5);
        this->declare_parameter<double>("max_velocity_scaling_factor", 1.0);
        this->declare_parameter<double>("max_acceleration_scaling_factor", 1.0);
        // 直线运动的最大笛卡尔速度(目标点之间使用 Pilz LIN 时生效)
        this->declare_parameter<double>("cartesian_speed", 0.1);
        this->declare_parameter<bool>("auto_return_to_start", true);
        this->declare_parameter<double>("return_delay_s", 1.0);

        planning_group_ = this->get_parameter("planning_group").as_string();
        end_effector_link_ = this->get_parameter("end_effector_link").as_string();
        pose_topic_ = this->get_parameter("pose_topic").as_string();
        planning_time_ = this->get_parameter("planning_time").as_double();
        goal_position_tolerance_ = this->get_parameter("goal_position_tolerance").as_double();
        goal_orientation_tolerance_ = this->get_parameter("goal_orientation_tolerance").as_double();
        plan_attempts_ = this->get_parameter("plan_attempts").as_int();
        max_velocity_scaling_factor_ = this->get_parameter("max_velocity_scaling_factor").as_double();
        max_acceleration_scaling_factor_ = this->get_parameter("max_acceleration_scaling_factor").as_double();
        cartesian_speed_ = this->get_parameter("cartesian_speed").as_double();
        const double pilz_max_trans_vel = declare_parameter<double>("pilz_max_trans_vel", 1.0);
        if (!std::isfinite(cartesian_speed_) || cartesian_speed_ <= 0.0 ||
            !std::isfinite(pilz_max_trans_vel) || pilz_max_trans_vel <= 0.0) {
            throw std::invalid_argument("cartesian_speed and pilz_max_trans_vel must be positive and finite");
        }
        // Apply the travel velocity factor to the requested Cartesian speed for LIN.
        touch_velocity_scaling_ = max_velocity_scaling_factor_ *
            std::min(1.0, cartesian_speed_ / pilz_max_trans_vel);
        if (!(touch_velocity_scaling_ > 0.0 && touch_velocity_scaling_ <= 1.0)) {
            throw std::invalid_argument("invalid touch velocity scaling factor");
        }
        auto_return_to_start_ = this->get_parameter("auto_return_to_start").as_bool();
        return_delay_s_ = this->get_parameter("return_delay_s").as_double();

        // 订阅目标位姿话题(PoseGoal:含位姿 + 规划模式)
        pose_sub_ = this->create_subscription<demo_msgs::msg::PoseGoal>(
            pose_topic_, 10,
            std::bind(&MoveitPoseGoalNode::poseCallback, this, std::placeholders::_1));

        joint_feedback_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states_feedback", rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::JointState::ConstSharedPtr sample) {
                std::lock_guard<std::mutex> lock(feedback_mutex_);
                joint_feedback_ = sample;
                feedback_cv_.notify_one();
            });
        has_new_goal_ = false;
        running_ = true;

        // 使用 TRANSIENT_LOCAL durability 确保 late-joiner subscriber 也能收到最后一条指令
        gripper_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "gripper_cmd", rclcpp::QoS(10).transient_local());
        movement_status_pub_ = this->create_publisher<std_msgs::msg::Int32>(
            "/vision_srv/movement_status", 10);
        zero_joints_service_ = this->create_service<std_srvs::srv::Trigger>(
            "~/go_zero_joints",
            std::bind(
                &MoveitPoseGoalNode::goZeroJointsCallback, this,
                std::placeholders::_1, std::placeholders::_2));

        // 启动规划执行线程(避免阻塞 executor)
        planning_thread_ = std::thread(&MoveitPoseGoalNode::planningLoop, this);

        RCLCPP_INFO(
            this->get_logger(),
            "MoveitPoseGoalNode 已启动,等待目标位姿话题: %s (planning_group=%s, end_effector=%s)",
            pose_topic_.c_str(), planning_group_.c_str(), end_effector_link_.c_str());
    }

    ~MoveitPoseGoalNode() override
    {
        running_ = false;
        cv_.notify_all();
        if (planning_thread_.joinable())
        {
            planning_thread_.join();
        }
    }

    // 初始化 MoveGroupInterface(需要在 executor 开始 spin 之后调用,
    // 因为构造时需要与 move_group 节点建立 action client 连接)
    void initMoveGroup()
    {
        move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            shared_from_this(), planning_group_);

        move_group_->setEndEffectorLink(end_effector_link_);
        move_group_->setPlanningTime(planning_time_);
        move_group_->setGoalPositionTolerance(goal_position_tolerance_);
        move_group_->setGoalOrientationTolerance(goal_orientation_tolerance_);
        move_group_->setNumPlanningAttempts(plan_attempts_);
        move_group_->setMaxVelocityScalingFactor(max_velocity_scaling_factor_);
        move_group_->setMaxAccelerationScalingFactor(max_acceleration_scaling_factor_);

        // 默认使用 OMPL 自由路径规划;直线模式由每个目标的 planner_mode 动态切换
        move_group_->setPlanningPipelineId("ompl");
        move_group_->setPlannerId("RRTConnect");

        RCLCPP_INFO(this->get_logger(),
            "规划模式:按目标动态切换 | OMPL(自由路径, mode=0) / Pilz LIN(直线, mode=1) | "
            "cartesian_speed=%.3f m/s", cartesian_speed_);

        RCLCPP_INFO(
            this->get_logger(),
            "MoveGroupInterface 初始化完成 | planning frame: %s | end-effector: %s | reference frame: %s",
            move_group_->getPlanningFrame().c_str(),
            move_group_->getEndEffectorLink().c_str(),
            move_group_->getPoseReferenceFrame().c_str());

        publishGripper(0.0);
    }

private:
    void poseCallback(const demo_msgs::msg::PoseGoal::SharedPtr msg)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_goal_ = *msg;
            if (target_goal_.pose.header.frame_id.empty())
            {
                target_goal_.pose.header.frame_id = "base_link";
            }
            has_new_goal_ = true;
        }
        cv_.notify_one();
        RCLCPP_INFO(
            this->get_logger(),
            "收到目标位姿 | frame=%s | mode=%s | pos=(%.3f, %.3f, %.3f) | quat=(%.3f, %.3f, %.3f, %.3f) | waypoints=%zu",
            target_goal_.pose.header.frame_id.c_str(),
            target_goal_.planner_mode == touch_click::kPlannerMode ? "TOUCH(触笔点击)" :
            target_goal_.planner_mode == 2 ? "BATCH(批量直线)" :
            (target_goal_.planner_mode == 1 ? "LIN(直线)" : "OMPL(自由)"),
            target_goal_.pose.pose.position.x, target_goal_.pose.pose.position.y, target_goal_.pose.pose.position.z,
            target_goal_.pose.pose.orientation.x, target_goal_.pose.pose.orientation.y,
            target_goal_.pose.pose.orientation.z, target_goal_.pose.pose.orientation.w,
            target_goal_.waypoints.size());
    }

    void publishGripper(double value)  // 0.0=全开, 1.0=全闭
    {
        auto msg = std_msgs::msg::Float64();
        msg.data = std::max(0.0, std::min(1.0, value));
        gripper_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "发布夹爪指令: %.2f", msg.data);
    }

    // 规划执行循环:从队列取出最新目标并执行
    void planningLoop()
    {
        while (running_)
        {
            demo_msgs::msg::PoseGoal goal;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return has_new_goal_ || !running_; });
                if (!running_)
                {
                    break;
                }
                goal = target_goal_;
                has_new_goal_ = false;
            }

            executeGoal(goal);
        }
    }

    using MotionPlan = moveit::planning_interface::MoveGroupInterface::Plan;

    // The trajectory controller tracks a GenericSystem. Its SUCCESS only ends
    // the command stream for a segment; actual Piper angles arrive separately.
    bool confirmTouchJoints(const MotionPlan& plan, bool start, const char* stage,
                            std::chrono::milliseconds timeout)
    {
        const auto& trajectory = plan.trajectory_.joint_trajectory;
        const auto& expected = (start ? trajectory.points.front() : trajectory.points.back()).positions;
        const auto since = now();
        double error = std::numeric_limits<double>::infinity();
        std::unique_lock<std::mutex> lock(feedback_mutex_);
        const bool arrived = feedback_cv_.wait_for(lock, timeout, [&] {
            if (!joint_feedback_ || rclcpp::Time(joint_feedback_->header.stamp, since.get_clock_type()) < since)
                return false;
            const auto& measured = *joint_feedback_;
            if (expected.size() != 6 || trajectory.joint_names.size() != expected.size() ||
                measured.name.size() != measured.position.size())
                return false;
            double max_error = 0.0;
            for (size_t i = 0; i < expected.size(); ++i) {
                auto it = std::find(measured.name.begin(), measured.name.end(), trajectory.joint_names[i]);
                if (it == measured.name.end())
                    return false;
                double delta = std::abs(measured.position[it - measured.name.begin()] - expected[i]);
                if (!std::isfinite(delta))
                    return false;
                max_error = std::max(max_error, delta);
            }
            error = max_error;
            return error <= 0.005;  // radians, per joint
        });
        if (arrived)
            RCLCPP_INFO(get_logger(), "实机关节已到位：%s，最大误差 %.4f rad", stage, error);
        else if (std::isfinite(error))
            RCLCPP_ERROR(get_logger(), "实机未到位：%s，最大误差 %.4f rad", stage, error);
        else
            RCLCPP_ERROR(get_logger(), "实机未到位：%s，缺少新鲜的六轴关节反馈", stage);
        return arrived;
    }

    // Plan the next segment from the preceding planned stop (zero velocity).
    // All three paths must exist before we start moving towards the glass.
    bool planTouchSegment(const geometry_msgs::msg::Pose& pose, const char* stage,
                          const MotionPlan* previous, MotionPlan& plan)
    {
        if (previous) {
            const auto& path = previous->trajectory_.joint_trajectory;
            moveit_msgs::msg::RobotState start;
            start.is_diff = true;
            start.joint_state.name = path.joint_names;
            start.joint_state.position = path.points.back().positions;
            start.joint_state.velocity.assign(path.joint_names.size(), 0.0);
            move_group_->setStartState(start);
        } else {
            move_group_->setStartStateToCurrentState();
        }
        const bool ready = move_group_->setPoseTarget(pose) &&
            move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS &&
            !plan.trajectory_.joint_trajectory.points.empty();
        if (!ready)
            RCLCPP_ERROR(get_logger(), "触笔%s规划失败，本次点击已取消", stage);
        return ready;
    }

    bool executeTouchClick(const demo_msgs::msg::PoseGoal& goal)
    {
        if (goal.waypoints.size() != 1) {
            RCLCPP_ERROR(get_logger(), "触笔点击缺少唯一的屏前法兰位姿");
            return false;
        }

        const auto& approach_pose = goal.waypoints.front();
        MotionPlan approach, contact, retract;
        move_group_->clearPathConstraints();
        move_group_->setPlanningPipelineId("ompl");
        move_group_->setPlannerId("RRTConnect");
        bool ready = planTouchSegment(approach_pose, "预接近", nullptr, approach);
        if (ready) {
            move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
            move_group_->setPlannerId("LIN");
            move_group_->setMaxVelocityScalingFactor(touch_velocity_scaling_);
            ready = planTouchSegment(goal.pose.pose, "直线接触", &approach, contact) &&
                    planTouchSegment(approach_pose, "直线撤离", &contact, retract);
        }

        move_group_->clearPoseTargets();
        move_group_->setStartStateToCurrentState();
        move_group_->setPlanningPipelineId("ompl");
        move_group_->setPlannerId("RRTConnect");
        move_group_->setMaxVelocityScalingFactor(max_velocity_scaling_factor_);
        move_group_->setMaxAccelerationScalingFactor(max_acceleration_scaling_factor_);
        if (!ready)
            return false;

        auto execute_stage = [this](const MotionPlan& plan, const char* stage) {
            RCLCPP_INFO(get_logger(), "触笔执行：%s", stage);
            if (move_group_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS)
                return true;
            RCLCPP_ERROR(get_logger(), "触笔%s执行失败，停止后续运动", stage);
            return false;
        };
        using namespace std::chrono_literals;
        if (!confirmTouchJoints(approach, true, "动作起点", 500ms) ||
            !execute_stage(approach, "预接近") ||
            !confirmTouchJoints(approach, false, "屏前点", 3s))
            return false;

        if (!execute_stage(contact, "直线接触"))
            return false;
        // Retract on the first matching contact sample. If contact tracking
        // fails, withdraw to the verified approach point and report failure.
        const bool reached_contact = confirmTouchJoints(contact, false, "接触点", 350ms);
        if (!execute_stage(retract, "直线撤离") ||
            !confirmTouchJoints(retract, false, "撤离点", 3s))
            return false;
        return reached_contact;
    }

    // 对单个目标位姿进行 plan & execute
    void executeGoal(const demo_msgs::msg::PoseGoal& goal)
    {
        if (!move_group_)
        {
            RCLCPP_ERROR(this->get_logger(), "MoveGroupInterface 尚未初始化,无法执行");
            return;
        }

        const auto& pose_stamped = goal.pose;
        const std::vector<double> start_joint_values = move_group_->getCurrentJointValues();
        // 设置位姿参考坐标系(若为空则使用默认 planning frame)
        if (!pose_stamped.header.frame_id.empty())
        {
            move_group_->setPoseReferenceFrame(pose_stamped.header.frame_id);
        }

        // 根据目标的 planner_mode 动态切换规划方式
        //   mode=0 → OMPL RRTConnect(自由路径,用于回 home / 从 home 出发)
        //   mode=1 → computeCartesianPath 单段直线(两点之间)
        //   mode=2 → computeCartesianPath 多段直线(整条轨迹,从当前位姿依次经过所有 waypoints)
        const bool use_linear = (goal.planner_mode == 1);
        const bool use_batch  = (goal.planner_mode == 2);

        auto start_time = this->now();
        moveit::core::MoveItErrorCode exec_result;

        const bool touch = goal.planner_mode == touch_click::kPlannerMode;
        if (touch) {
            if (start_joint_values.empty() || !executeTouchClick(goal))
                return;
            exec_result = moveit::core::MoveItErrorCode::SUCCESS;
        }
        else if (use_batch)
        {
            // ===== 关节空间规划 (不保证中间直线路径) =====
            move_group_->setStartStateToCurrentState();
            move_group_->setPoseTarget(pose_stamped);

            moveit::planning_interface::MoveGroupInterface::Plan plan;
            moveit::core::MoveItErrorCode plan_result = move_group_->plan(plan);

            double plan_duration = (this->now() - start_time).seconds();

            if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
            {
                RCLCPP_ERROR(this->get_logger(),
                    "关节空间规划失败,耗时 %.3f s", plan_duration);
                move_group_->clearPoseTargets();
                return;
            }

            RCLCPP_INFO(this->get_logger(),
                "关节空间规划成功,耗时 %.3f s,轨迹点数: %zu,开始执行...",
                plan_duration, plan.trajectory_.joint_trajectory.points.size());

            exec_result = move_group_->execute(plan);
        }
        else if (use_linear)
        {
            // ===== 关节空间规划 (不保证中间直线路径) =====
            move_group_->setStartStateToCurrentState();
            move_group_->setPoseTarget(pose_stamped);

            moveit::planning_interface::MoveGroupInterface::Plan plan;
            moveit::core::MoveItErrorCode plan_result = move_group_->plan(plan);

            double plan_duration = (this->now() - start_time).seconds();

            if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
            {
                RCLCPP_ERROR(this->get_logger(),
                    "关节空间规划失败,耗时 %.3f s", plan_duration);
                move_group_->clearPoseTargets();
                return;
            }

            RCLCPP_INFO(this->get_logger(),
                "关节空间规划成功,耗时 %.3f s,轨迹点数: %zu,开始执行...",
                plan_duration, plan.trajectory_.joint_trajectory.points.size());

            exec_result = move_group_->execute(plan);
        }
        else
        {
            // ===== OMPL 自由路径规划 =====
            move_group_->setPlanningPipelineId("ompl");
            move_group_->setPlannerId("RRTConnect");

            // 判断是否为 home pose(home pose 固定不变,不加路径约束)
            // home pose: pos=(0.048, 0.000, 0.250), quat≈(0, 0.707, 0, 0.707)
            const auto & p = pose_stamped.pose.position;
            const auto & q = pose_stamped.pose.orientation;
            const bool is_home_pose =
                std::abs(p.x - 0.048) < 0.01 &&
                std::abs(p.y - 0.000) < 0.01 &&
                std::abs(p.z - 0.250) < 0.01 &&
                std::abs(q.x - 0.000) < 0.01 &&
                std::abs(q.y - 0.707) < 0.01 &&
                std::abs(q.z - 0.000) < 0.01 &&
                std::abs(q.w - 0.707) < 0.01;

            // 保存原始 tolerance,规划后恢复
            const double orig_orientation_tol = goal_orientation_tolerance_;

            if (!is_home_pose)
            {
                // 目标屏幕姿态只应约束终点，不能作为整条路径约束；否则当前姿态与
                // 目标姿态不同时，OMPL 生成的过渡段会被判定为无效。
                move_group_->clearPathConstraints();
                move_group_->setGoalOrientationTolerance(0.05);  // about 2.9 degrees
                RCLCPP_INFO(this->get_logger(), "非 home 目标:OMPL 自由过渡，终点姿态容差 0.05 rad");
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "home pose:使用标准 OMPL 规划(无路径约束)");
            }

            move_group_->setPoseTarget(pose_stamped.pose);

            moveit::planning_interface::MoveGroupInterface::Plan plan;
            moveit::core::MoveItErrorCode plan_result = move_group_->plan(plan);
            double plan_duration = (this->now() - start_time).seconds();

            // 恢复原始 tolerance 和清除路径约束
            move_group_->setGoalOrientationTolerance(orig_orientation_tol);
            move_group_->clearPathConstraints();

            if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
            {
                RCLCPP_ERROR(this->get_logger(),
                    "自由(OMPL)规划失败 (错误码: %d),耗时 %.3f s",
                    static_cast<int>(plan_result.val), plan_duration);
                move_group_->clearPoseTargets();
                return;
            }

            RCLCPP_INFO(this->get_logger(),
                "自由(OMPL)规划成功%s,耗时 %.3f s,轨迹点数: %zu,开始执行...",
                is_home_pose ? "(home)" : "(自由过渡到目标姿态)",
                plan_duration, plan.trajectory_.joint_trajectory.points.size());

            exec_result = move_group_->execute(plan);
        }


        const auto & p = pose_stamped.pose.position;
        const auto & q = pose_stamped.pose.orientation;
        const bool target_is_home =
            std::abs(p.x - 0.048) < 0.01 &&
            std::abs(p.y - 0.000) < 0.01 &&
            std::abs(p.z - 0.250) < 0.01 &&
            std::abs(q.x - 0.000) < 0.01 &&
            std::abs(q.y - 0.707) < 0.01 &&
            std::abs(q.z - 0.000) < 0.01 &&
            std::abs(q.w - 0.707) < 0.01;
        if (exec_result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            RCLCPP_INFO(this->get_logger(), "目标位姿执行完成 ✓");
            bool cycle_complete = true;

            if (auto_return_to_start_ && (touch || !target_is_home))
            {
                if (!touch) {
                    RCLCPP_INFO(
                        this->get_logger(), "停留 %.1f 秒后自动返回动作开始位姿...", return_delay_s_);
                    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::duration<double>(return_delay_s_)));
                }

                move_group_->clearPathConstraints();
                move_group_->setPlanningPipelineId("ompl");
                move_group_->setPlannerId("RRTConnect");
                move_group_->setStartStateToCurrentState();
                move_group_->setGoalOrientationTolerance(0.05);
                move_group_->setJointValueTarget(start_joint_values);

                moveit::planning_interface::MoveGroupInterface::Plan return_plan;
                const auto return_plan_result = move_group_->plan(return_plan);
                if (return_plan_result == moveit::core::MoveItErrorCode::SUCCESS)
                {
                    RCLCPP_INFO(
                        this->get_logger(), "回原位规划成功，轨迹点数: %zu，开始执行...",
                        return_plan.trajectory_.joint_trajectory.points.size());
                    const auto return_exec_result = move_group_->execute(return_plan);
                    cycle_complete =
                        return_exec_result == moveit::core::MoveItErrorCode::SUCCESS;
                    if (cycle_complete && touch)
                        cycle_complete = confirmTouchJoints(return_plan, false, "返回动作起点",
                                                           std::chrono::seconds(3));
                    if (cycle_complete)
                    {
                        RCLCPP_INFO(this->get_logger(), "已自动返回动作开始位姿 ✓");
                    }
                    else if (return_exec_result != moveit::core::MoveItErrorCode::SUCCESS)
                    {
                        RCLCPP_ERROR(
                            this->get_logger(), "返回动作开始位姿执行失败 (错误码: %d)",
                            static_cast<int>(return_exec_result.val));
                    }
                }
                else
                {
                    cycle_complete = false;
                    RCLCPP_ERROR(
                        this->get_logger(), "返回动作开始位姿规划失败 (错误码: %d)",
                        static_cast<int>(return_plan_result.val));
                }
                move_group_->setGoalOrientationTolerance(goal_orientation_tolerance_);
                move_group_->clearPoseTargets();
            }

            if (cycle_complete)
            {
                std_msgs::msg::Int32 movement_status;
                movement_status.data = 1;  // vision_test SUBTASK_DONE
                movement_status_pub_->publish(movement_status);
            }

            // // ========== 新增：非 home 目标，延迟后自动回 home ==========
            // if (!target_is_home)
            // {
            //     const double return_delay_sec = 2.0;  // ← 指定等待时间（秒），按需修改
            //     RCLCPP_INFO(this->get_logger(), "等待 %.1f 秒后自动返回 home...", return_delay_sec);
            //     rclcpp::sleep_for(std::chrono::seconds(static_cast<int>(return_delay_sec)));

            //     // 构造 home pose（与你代码中的定义保持一致）
            //     geometry_msgs::msg::PoseStamped home_pose;
            //     home_pose.header.frame_id = pose_stamped.header.frame_id;
            //     home_pose.header.stamp = this->now();
            //     home_pose.pose.position.x = 0.048;
            //     home_pose.pose.position.y = 0.0;
            //     home_pose.pose.position.z = 0.250;
            //     home_pose.pose.orientation.x = 0.0;
            //     home_pose.pose.orientation.y = 0.707;
            //     home_pose.pose.orientation.z = 0.0;
            //     home_pose.pose.orientation.w = 0.707;

            //     move_group_->setStartStateToCurrentState();
            //     move_group_->setPoseTarget(home_pose);
            //     move_group_->clearPathConstraints();
            //     move_group_->setGoalOrientationTolerance(0.01);  // 恢复默认姿态容差

            //     moveit::planning_interface::MoveGroupInterface::Plan home_plan;
            //     auto home_plan_result = move_group_->plan(home_plan);

            //     if (home_plan_result == moveit::core::MoveItErrorCode::SUCCESS)
            //     {
            //         RCLCPP_INFO(this->get_logger(), "Home 位姿规划成功，轨迹点数: %zu，开始执行...",
            //             home_plan.trajectory_.joint_trajectory.points.size());
            //         auto home_exec_result = move_group_->execute(home_plan);
            //         if (home_exec_result == moveit::core::MoveItErrorCode::SUCCESS)
            //         {
            //             RCLCPP_INFO(this->get_logger(), "已自动返回 home 位姿 ✓");
            //         }
            //         else
            //         {
            //             RCLCPP_ERROR(this->get_logger(), "返回 home 执行失败 (错误码: %d)",
            //                 static_cast<int>(home_exec_result.val));
            //         }
            //     }
            //     else
            //     {
            //         RCLCPP_ERROR(this->get_logger(), "Home 位姿规划失败，无法自动返回");
            //     }
            // }
            // // ============================================================
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(),
                "目标位姿执行失败 (错误码: %d)", static_cast<int>(exec_result.val));
        }

        move_group_->clearPoseTargets();
    }

    void goZeroJointsCallback(
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response)
    {
        if (!move_group_)
        {
            response->success = false;
            response->message = "MoveGroupInterface is not initialized.";
            return;
        }

        const auto *joint_model_group =
            move_group_->getRobotModel()->getJointModelGroup(planning_group_);
        if (!joint_model_group)
        {
            response->success = false;
            response->message = "Planning joint model group is unavailable.";
            return;
        }
        std::vector<double> zero_joints(joint_model_group->getVariableCount(), 0.0);
        move_group_->clearPathConstraints();
        move_group_->clearPoseTargets();
        move_group_->setPlanningPipelineId("ompl");
        move_group_->setPlannerId("RRTConnect");
        move_group_->setStartStateToCurrentState();
        move_group_->setJointValueTarget(zero_joints);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        const auto plan_result = move_group_->plan(plan);
        if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
        {
            response->success = false;
            response->message = "Failed to plan zero-joint return.";
            return;
        }

        const auto execute_result = move_group_->execute(plan);
        response->success = execute_result == moveit::core::MoveItErrorCode::SUCCESS;
        response->message = response->success ?
            "Returned to zero joints." : "Failed to execute zero-joint return.";
    }

    // 参数
    std::string planning_group_;
    std::string end_effector_link_;
    std::string pose_topic_;
    double planning_time_;
    double goal_position_tolerance_;
    double goal_orientation_tolerance_;
    int plan_attempts_;
    double max_velocity_scaling_factor_;
    double max_acceleration_scaling_factor_;
    double cartesian_speed_ = 0.1;
    double touch_velocity_scaling_;
    bool auto_return_to_start_ = true;
    double return_delay_s_ = 1.0;

    std::mutex feedback_mutex_;
    std::condition_variable feedback_cv_;
    sensor_msgs::msg::JointState::ConstSharedPtr joint_feedback_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_feedback_sub_;

    // ROS 接口
    rclcpp::Subscription<demo_msgs::msg::PoseGoal>::SharedPtr pose_sub_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gripper_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr movement_status_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_joints_service_;
    // 规划线程同步
    std::thread planning_thread_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::atomic<bool> running_;
    bool has_new_goal_;
    demo_msgs::msg::PoseGoal target_goal_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // 使用多线程执行器,保证 action client 回调能正常处理
    rclcpp::executors::MultiThreadedExecutor executor;
    auto node = std::make_shared<MoveitPoseGoalNode>();
    executor.add_node(node);

    // 先启动 spin 线程,让节点就绪
    std::thread spin_thread([&executor]() { executor.spin(); });

    // 等待 move_group action server 就绪后初始化 MoveGroupInterface
    std::this_thread::sleep_for(std::chrono::seconds(1));
    node->initMoveGroup();

    spin_thread.join();
    rclcpp::shutdown();
    return 0;
}
