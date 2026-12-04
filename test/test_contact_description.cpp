#include <gmock/gmock.h>

#include <moveit_twist_controller/inverse_kinematics.hpp>

// A throttled log line per pair would show only the first of several colliding pairs
TEST( ContactDescription, NamesEveryCollidingPair )
{
  collision_detection::CollisionResult::ContactMap contacts;
  contacts[{ "arm_link_1", "arm_link_3" }];
  contacts[{ "arm_link_2", "gripper" }];
  EXPECT_EQ( moveit_twist_controller::describeContacts( contacts ),
             "Self-collision between 'arm_link_1' and 'arm_link_3', 'arm_link_2' and 'gripper'" );
}
