#include "RobogamiWorkspaceTargets.h"

#include "../WorkspaceRobogamiController.h"

#include <mc_rtc/gui/Point3D.h>

#include <fstream>
#include <sstream>

namespace
{

std::vector<std::string> splitCsv(const std::string & line)
{
  std::vector<std::string> out;
  std::stringstream ss(line);
  std::string item;
  while(std::getline(ss, item, ','))
  {
    while(!item.empty() && (item.back() == '\r' || item.back() == ' ')) { item.pop_back(); }
    out.push_back(item);
  }
  return out;
}

} // namespace

void RobogamiWorkspaceTargets::configure(const mc_rtc::Configuration & config)
{
  config("targetsFile", targetsFile_);
  config("resultsFile", resultsFile_);
  config("eeFrame", eeFrame_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("minTime", minTime_);
  config("settleSpeed", settleSpeed_);
  config("settleTime", settleTime_);
  config("timeout", timeout_);
}

void RobogamiWorkspaceTargets::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<WorkspaceRobogamiController &>(ctl_);
  if(targetsFile_.empty()) { mc_rtc::log::error_and_throw("[{}] targetsFile is not set", name()); }
  if(resultsFile_.empty())
  {
    auto dot = targetsFile_.rfind('.');
    resultsFile_ = targetsFile_.substr(0, dot) + "_results.csv";
  }

  std::ifstream in(targetsFile_);
  if(!in) { mc_rtc::log::error_and_throw("[{}] cannot read {}", name(), targetsFile_); }
  std::string line;
  std::getline(in, line);
  header_ = splitCsv(line);
  auto column = [this](const std::string & c)
  {
    for(size_t i = 0; i < header_.size(); ++i)
    {
      if(header_[i] == c) { return i; }
    }
    mc_rtc::log::error_and_throw("[{}] {} has no column {}", name(), targetsFile_, c);
  };
  size_t ix = column("x"), iy = column("y"), iz = column("z");
  while(std::getline(in, line))
  {
    if(line.empty() || line[0] == '#') { continue; }
    auto row = splitCsv(line);
    if(row.size() != header_.size()) { mc_rtc::log::error_and_throw("[{}] bad row in {}: {}", name(), targetsFile_, line); }
    targets_.emplace_back(std::stod(row[ix]), std::stod(row[iy]), std::stod(row[iz]));
    rows_.push_back(row);
  }
  if(targets_.empty()) { mc_rtc::log::error_and_throw("[{}] no targets in {}", name(), targetsFile_); }

  const auto & ee = ctl.robots().robot(ctl.modules().back()).frame(eeFrame_);
  task_ = std::make_shared<mc_tasks::PositionTask>(ee, stiffness_, weight_);
  ctl.solver().addTask(task_);
  setTarget(ctl);

  ctl.logger().addLogEntry("WorkspaceTargets_index", this, [this]() { return current_; });
  ctl.logger().addLogEntry("WorkspaceTargets_target", this, [this]() { return task_->position(); });
  if(ctl.gui()) ctl.gui()->addElement(this, {"WorkspaceTargets"},
                        mc_rtc::gui::Point3D("Target", [this]() -> Eigen::Vector3d { return task_->position(); }));
  mc_rtc::log::info("[{}] {} targets from {}, results to {}", name(), targets_.size(), targetsFile_, resultsFile_);
}

void RobogamiWorkspaceTargets::setTarget(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<WorkspaceRobogamiController &>(ctl_);
  // Targets are in the first module's base frame; the task works in the world frame
  const auto & X_0_base = ctl.robots().robot(ctl.modules().front()).bodyPosW("base");
  task_->position((sva::PTransformd(targets_[current_]) * X_0_base).translation());
  t_ = 0.0;
  slowFor_ = 0.0;
  maxRatio_ = 0.0;
}

bool RobogamiWorkspaceTargets::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<WorkspaceRobogamiController &>(ctl_);
  if(done_) { return true; }
  t_ += ctl.timeStep;
  const auto & ee = ctl.robots().robot(ctl.modules().back()).frame(eeFrame_);
  double speed = ee.velocity().linear().norm();
  slowFor_ = (t_ > minTime_ && speed < settleSpeed_) ? slowFor_ + ctl.timeStep : 0.0;
  bool settled = slowFor_ >= settleTime_;
  if(!settled && t_ < timeout_) { return false; }
  maxRatio_ = ctl.maxTorqueStallRatio();

  // Reached position in the base frame
  const auto & X_0_base = ctl.robots().robot(ctl.modules().front()).bodyPosW("base");
  Eigen::Vector3d reached = (ee.position() * X_0_base.inv()).translation();
  double error = (reached - targets_[current_]).norm();
  std::stringstream ss;
  for(const auto & c : rows_[current_]) { ss << c << ","; }
  ss << reached.x() << "," << reached.y() << "," << reached.z() << "," << error << "," << (settled ? 1 : 0) << ","
     << maxRatio_ << "," << t_;
  results_.push_back(ss.str());
  mc_rtc::log::info("[{}] target {}/{}: error {:.1f} mm, {} after {:.1f} s, max torque {:.0f}% of stall", name(),
                    current_ + 1, targets_.size(), error * 1000.0, settled ? "settled" : "timeout", t_,
                    maxRatio_ * 100.0);

  if(++current_ < targets_.size())
  {
    setTarget(ctl);
    return false;
  }
  writeResults();
  done_ = true;
  output("OK");
  return true;
}

void RobogamiWorkspaceTargets::writeResults()
{
  std::ofstream out(resultsFile_);
  if(!out)
  {
    mc_rtc::log::error("[{}] cannot write {}", name(), resultsFile_);
    return;
  }
  for(const auto & h : header_) { out << h << ","; }
  out << "reached_x,reached_y,reached_z,error,settled,max_torque_stall_ratio,time\n";
  for(const auto & r : results_) { out << r << "\n"; }
  mc_rtc::log::success("[{}] wrote {} results to {}", name(), results_.size(), resultsFile_);
}

void RobogamiWorkspaceTargets::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<WorkspaceRobogamiController &>(ctl_);
  if(!done_ && !results_.empty()) { writeResults(); }
  ctl.solver().removeTask(task_);
  ctl.logger().removeLogEntries(this);
  if(ctl.gui()) ctl.gui()->removeElements(this);
}

EXPORT_SINGLE_STATE("RobogamiWorkspaceTargets", RobogamiWorkspaceTargets)
