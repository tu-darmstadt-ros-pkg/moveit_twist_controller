//
// Created by aljoscha-schmidt on 2/20/25.
//
#include <algorithm>
#include <chrono>
#include <gmock/gmock.h>
#include <memory>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

TEST( TestLoadMoveitTwistController, load_controller )
{
  std::shared_ptr<rclcpp::Executor> executor =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

  controller_manager::ControllerManager cm( executor, ros2_control_test_assets::minimal_robot_urdf,
                                            true, "test_controller_manager" );
  const std::string test_file_path =
      std::string( TEST_FILES_DIRECTORY ) + "/test_moveit_twist_controller_params.yaml";

  cm.set_parameter( { "test_moveit_twist_controller.params_file", test_file_path } );
  cm.set_parameter(
      { "test_moveit_twist_controller.type", "moveit_twist_controller/MoveitTwistController" } );

  ASSERT_NE( cm.load_controller( "test_moveit_twist_controller" ), nullptr );
}

// ros2_control_node runs under a __node remap, which must not rename the IK helper node
TEST( TestLoadMoveitTwistController, the_ik_helper_node_keeps_its_name_under_a_node_remap )
{
  std::shared_ptr<rclcpp::Executor> executor =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  controller_manager::ControllerManager cm( executor, ros2_control_test_assets::minimal_robot_urdf,
                                            true, "test_controller_manager" );
  cm.set_parameter(
      { "test_moveit_twist_controller.params_file",
        std::string( TEST_FILES_DIRECTORY ) + "/test_moveit_twist_controller_params.yaml" } );
  cm.set_parameter(
      { "test_moveit_twist_controller.type", "moveit_twist_controller/MoveitTwistController" } );
  ASSERT_NE( cm.load_controller( "test_moveit_twist_controller" ), nullptr );
  // Fails without a semantic description, after it created the helper node
  cm.configure_controller( "test_moveit_twist_controller" );
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds( 5 );
  std::vector<std::string> names;
  while ( std::chrono::steady_clock::now() < end ) {
    names = cm.get_node_names();
    if ( std::count( names.begin(), names.end(), "/test_moveit_twist_controller_moveit_init" ) )
      break;
    std::this_thread::sleep_for( std::chrono::milliseconds( 50 ) );
  }
  EXPECT_THAT( names, ::testing::Contains( "/test_moveit_twist_controller_moveit_init" ) );
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  // As ros2_control_node is launched
  std::vector<const char *> args( argv, argv + argc );
  args.insert( args.end(), { "--ros-args", "-r", "__node:=controller_manager" } );
  rclcpp::init( static_cast<int>( args.size() ), args.data() );
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}