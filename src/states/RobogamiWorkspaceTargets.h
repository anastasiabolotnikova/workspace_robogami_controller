#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/PositionTask.h>

#include <Eigen/Core>
#include <string>
#include <vector>

/** Drives the arm's end-effector (last module's eeFrame) to each target of a CSV file (scripts/check_targets.py targets:
 * x, y, z in the first module's base frame, plus any other columns, which are copied to the results), waits until it
 * settles or times out, and writes what it reached to resultsFile (target columns, then reached_x/y/z, error, settled,
 * max_torque_stall_ratio, time). Output "OK" when all targets are done. */
struct RobogamiWorkspaceTargets : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string targetsFile_;
  std::string resultsFile_;
  std::string eeFrame_ = "topCenter";
  double stiffness_ = 20.0;
  double weight_ = 1000.0;
  double minTime_ = 0.5; // s per target before settling is checked
  double settleSpeed_ = 0.002; // m/s: settled when the end-effector is slower than this ...
  double settleTime_ = 0.3; // s ... for this long
  double timeout_ = 8.0; // s per target

  std::vector<std::string> header_;
  std::vector<std::vector<std::string>> rows_;
  std::vector<Eigen::Vector3d> targets_;
  std::vector<std::string> results_;

  size_t current_ = 0;
  double t_ = 0.0;
  double slowFor_ = 0.0;
  double maxRatio_ = 0.0;
  bool done_ = false;
  std::shared_ptr<mc_tasks::PositionTask> task_;

  void setTarget(mc_control::fsm::Controller & ctl);
  void writeResults();
};
