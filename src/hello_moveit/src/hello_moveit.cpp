#include <memory>
#include <utility>   // std::make_pair
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

int main(int argc, char* argv[])
{
  // ROS2初期化
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>("hello_moveit");
  auto const logger = rclcpp::get_logger("hello_moveit");

  // Executorとスレッドを追加
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  // MoveGroupInterfaceの作成
  using moveit::planning_interface::MoveGroupInterface;
  MoveGroupInterface move_group_interface(node, "manipulator");

  // VisualToolsの初期化
  moveit_visual_tools::MoveItVisualTools moveit_visual_tools(
    node, "base_link", rviz_visual_tools::RVIZ_MARKER_TOPIC,
    move_group_interface.getRobotModel()
  );
  moveit_visual_tools.deleteAllMarkers();
  moveit_visual_tools.loadRemoteControl();

  // 可視化用ラムダ関数
  auto draw_title = [&moveit_visual_tools](auto text) {
    auto pose = Eigen::Isometry3d::Identity();
    pose.translation().z() = 1.0;
    moveit_visual_tools.publishText(
      pose, text, rviz_visual_tools::WHITE, rviz_visual_tools::XLARGE);
  };
  auto prompt = [&moveit_visual_tools](auto text) {
    moveit_visual_tools.prompt(text);
  };
  auto draw_trajectory_tool_path =
    [&moveit_visual_tools,
     jmg = move_group_interface.getRobotModel()->getJointModelGroup("manipulator")]
    (auto const trajectory) {
      moveit_visual_tools.publishTrajectoryLine(trajectory, jmg);
    };

  // 衝突オブジェクトの定義
  auto const collision_object = [frame_id = move_group_interface.getPlanningFrame()] {
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = frame_id;
    collision_object.id = "box1";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = 0.5;
    primitive.dimensions[primitive.BOX_Y] = 0.1;
    primitive.dimensions[primitive.BOX_Z] = 0.5;

    geometry_msgs::msg::Pose box_pose;
    box_pose.orientation.w = 1.0;
    box_pose.position.x = 0.2;
    box_pose.position.y = 0.2;
    box_pose.position.z = 0.25;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(box_pose);
    collision_object.operation = collision_object.ADD;
    return collision_object;
  }();

  // PlanningSceneInterfaceに追加
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
  planning_scene_interface.applyCollisionObject(collision_object);

  // 目標Poseの設定
  auto const target_pose = []{
    geometry_msgs::msg::Pose msg;
    msg.orientation.y = 0.8;
    msg.orientation.w = 0.6;
    msg.position.x = 0.1;
    msg.position.y = 0.4;
    msg.position.z = 0.4;
    return msg;
  }();
  move_group_interface.setPoseTarget(target_pose);

  // RVizで「Next」ボタンを押すまで待機
  prompt("Press 'Next' in RViz to plan");
  draw_title("Planning");
  moveit_visual_tools.trigger();

  // プラン作成
  auto const [success, plan] = [&move_group_interface]{
    moveit::planning_interface::MoveGroupInterface::Plan msg;
    auto const ok = static_cast<bool>(move_group_interface.plan(msg));
    return std::make_pair(ok, msg);
  }();

  // プランの可視化と実行
  if(success) {
    draw_trajectory_tool_path(plan.trajectory);
    moveit_visual_tools.trigger();

    prompt("Press 'Next' in RViz to execute");
    draw_title("Executing");
    moveit_visual_tools.trigger();

    move_group_interface.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planning failed!");
  }

  // 終了処理
  rclcpp::shutdown();
  spinner.join();
  return 0;
}
