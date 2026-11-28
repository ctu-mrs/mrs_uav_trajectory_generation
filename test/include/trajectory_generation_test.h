#ifndef TRAJECTORY_GENERATION_TEST_H
#define TRAJECTORY_GENERATION_TEST_H

#include <mrs_uav_testing/test_generic.h>

class TrajectoryGenerationTest : public mrs_uav_testing::TestGeneric {

public:
  TrajectoryGenerationTest();

  std::tuple<bool, std::string> checkPathFlythrough(const std::vector<Eigen::Vector4d> &waypoints);

  std::tuple<bool, std::string> waitForTrackerIdle(const double &timeout);

  std::shared_ptr<mrs_uav_testing::UAVHandler> uh_;
};

TrajectoryGenerationTest::TrajectoryGenerationTest() : mrs_uav_testing::TestGeneric() {
};

std::tuple<bool, std::string> TrajectoryGenerationTest::checkPathFlythrough(const std::vector<Eigen::Vector4d> &waypoints) {

  unsigned long current_idx = 0;

  while (true) {

    if (!ros::ok()) {
      return {false, "terminated form outside"};
    }

    if (uh_->isAtPosition(waypoints[current_idx][0], waypoints[current_idx][1], waypoints[current_idx][2], waypoints[current_idx][3], 1.2)) {
      current_idx++;
    }

    if (current_idx == waypoints.size()) {
      return {true, "waypoints passed"};
    }

    sleep(0.01);
  }
}

/* waitForTrackerIdle() //{ */

// A path with a zero stamp sent while the tracker still has a goal (e.g., while it is settling right after the
// midair activation) gets the trajectory stamped with the current tracker command. The tracker then skips the part
// of the trajectory that is in the past by the time the optimization finishes, which takes several seconds in the
// debug/coverage CI build, and the UAV cuts the corner at the first waypoint. Waiting for the tracker to become idle
// makes the trajectory start when it is received, which is what the flythrough check assumes.
std::tuple<bool, std::string> TrajectoryGenerationTest::waitForTrackerIdle(const double &timeout) {

  ros::Time start = ros::Time::now();

  while (true) {

    if (!ros::ok()) {
      return {false, "terminated form outside"};
    }

    if ((ros::Time::now() - start).toSec() > timeout) {
      return {false, "timeout while waiting for the tracker to become idle"};
    }

    if (uh_->sh_control_manager_diag_.hasMsg() && !uh_->sh_control_manager_diag_.getMsg()->tracker_status.have_goal) {
      return {true, "tracker is idle"};
    }

    sleep(0.01);
  }
}

//}

#endif  // TRAJECTORY_GENERATION_TEST_H
