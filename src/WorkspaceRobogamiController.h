#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/mc_controller.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_tasks/TransformTask.h>

#include "api.h"

#include <string>
#include <vector>

/** Checks a Robogami arm's precomputed workspace (mc_robogami): the arm (any chain of module sizes, config
 * "modules") is worn on a torso tilted by torsoTiltDeg, with joint, distance and (optionally) torque limits, and the
 * RobogamiWorkspaceTargets state drives its end-effector to targets just inside and just outside the workspace. */
struct WorkspaceRobogamiController_DLLAPI WorkspaceRobogamiController : public mc_control::fsm::Controller
{
  WorkspaceRobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Robogami module robot names, base to tip */
  const std::vector<std::string> & modules() const { return modules_; }

  /** Largest |motor torque| / stall torque over all motors (0 when torque limits are disabled) */
  double maxTorqueStallRatio() const;

private:
  std::vector<std::string> modules_;
  std::shared_ptr<mc_tasks::TransformTask> torsoTask_;

  /** Show mc_robogami's workspace of this arm in the GUI (config "workspace"): the case of this gravity direction
   * (arm base frame), or the geometric one without torque limits */
  void showWorkspace(const Eigen::Vector3d & gravityInBase);
  /** Torque limits (config "dynamics"): replace the robot's surface by a gripper surface that transmits a full wrench */
  void makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius);
  /** Torque limits: motors at stallTorqueFraction of their URDF effort (stall torque), passive joints unactuated */
  std::shared_ptr<mc_solver::DynamicsConstraint> moduleDynamics(const std::string & module,
                                                                const mc_rtc::Configuration & config);
  struct MotorTorque
  {
    std::string module;
    std::string joint;
    size_t jointIndex;
    double stall;
  };
  std::vector<MotorTorque> motorTorques_;
};
