#include "WorkspaceRobogamiController.h"

#include <mc_control/Contact.h>
#include <mc_rbdyn/GripperSurface.h>
#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/rpy_utils.h>
#include <mc_robogami/workspace.h>
#include <mc_rtc/constants.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/KinematicsConstraint.h>
#include <mc_tasks/PostureTask.h>

WorkspaceRobogamiController::WorkspaceRobogamiController(mc_rbdyn::RobotModulePtr rm,
                                                         double dt,
                                                         const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  std::vector<std::string> variants = config("modules");
  if(variants.empty()) { mc_rtc::log::error_and_throw("WorkspaceRobogamiController: modules is empty"); }
  auto moduleKinematicsDamper = config("moduleKinematicsDamper", std::array<double, 3>{0.1, 0.01, 0.5});
  double modulePostureStiffness = config("modulePostureStiffness", 1.0);
  double modulePostureWeight = config("modulePostureWeight", 10.0);
  const std::string torso = robot().name();

  // Torque limits (see etc/WorkspaceRobogamiController.in.yaml, "dynamics")
  mc_rtc::Configuration dynamicsConfig = config("dynamics", mc_rtc::Configuration{});
  bool torqueLimits = dynamicsConfig("enabled", true);
  double rigidRadius = dynamicsConfig("rigidSurfaceRadius", 0.01);
  auto rigidSurfaces =
      dynamicsConfig("rigidSurfaces", std::vector<std::string>{"Base", "Top", "Leg2", "Leg3", "TopLeg2", "TopLeg3"});
  // The torso to first module contact takes its force model from the torso's surface
  if(torqueLimits) { makeSurfaceRigid(robot(), "Front", rigidRadius); }

  std::map<std::string, mc_rbdyn::RobotModulePtr> robotModules;
  std::vector<mc_control::Contact> legContacts, chainContacts;
  for(size_t i = 0; i < variants.size(); ++i)
  {
    std::string name = "robogami_" + std::to_string(i + 1);
    // big, medium, small (or the full robot module name robogami_big, ...)
    std::string variant = variants[i].rfind("robogami_", 0) == 0 ? variants[i] : "robogami_" + variants[i];
    auto & module = robotModules[variant];
    if(!module) { module = mc_rbdyn::RobotLoader::get_robot_module(variant); }
    loadRobot(module, name);
    modules_.push_back(name);

    // Joint limits, and with torque limits also motor torque limits
    if(torqueLimits)
    {
      for(const auto & surface : rigidSurfaces) { makeSurfaceRigid(robots().robot(name), surface, rigidRadius); }
      constraints_.push_back(moduleDynamics(name, dynamicsConfig));
    }
    else
    {
      constraints_.push_back(std::make_shared<mc_solver::KinematicsConstraint>(robots(), robots().robotIndex(name), dt,
                                                                               moduleKinematicsDamper));
    }
    solver().addConstraintSet(*constraints_.back());

    // Min and max distance limits within the module
    addDistanceLimits(name, name, robots().robotModule(robots().robotIndex(name)).essentialDistanceLimits());

    // Intra-module contacts closing the leg chains
    legContacts.emplace_back(name, name, "Leg2", "TopLeg2");
    legContacts.emplace_back(name, name, "Leg3", "TopLeg3");

    auto postureTask = std::make_shared<mc_tasks::PostureTask>(solver(), robots().robotIndex(name),
                                                               modulePostureStiffness, modulePostureWeight);
    postureTask->name("FSM_" + postureTask->name());
    posture_tasks_[name] = postureTask;
    solver().addTask(postureTask);
  }
  for(size_t i = 0; i + 1 < modules_.size(); ++i) { chainContacts.emplace_back(modules_[i], modules_[i + 1], "Top", "Base"); }
  mc_control::Contact torsoContact(torso, modules_.front(), "Front", "Base");
  for(const auto & c : legContacts) { addContact(c); }
  for(const auto & c : chainContacts) { addContact(c); }
  addContact(torsoContact);

  auto contactId = [this](const mc_control::Contact & c)
  {
    mc_rbdyn::Contact rc(robots(), robots().robotIndex(*c.r1), robots().robotIndex(*c.r2), c.r1Surface, c.r2Surface,
                         c.friction);
    return rc.contactId(robots());
  };
  // Closures and stacking: position-type contacts; torso to arm: velocity-type (as in pbvs_robogami_controller)
  auto positionContactConstraint =
      std::make_shared<mc_solver::ContactConstraint>(dt, mc_solver::ContactConstraint::ContactType::Position);
  solver().addConstraintSet(*positionContactConstraint);
  constraints_.push_back(positionContactConstraint);
  for(const auto & c : legContacts) { contact_constraint_->contactConstr()->addVirtualContact(contactId(c)); }
  for(const auto & c : chainContacts) { contact_constraint_->contactConstr()->addVirtualContact(contactId(c)); }
  positionContactConstraint->contactConstr()->addVirtualContact(contactId(torsoContact));

  if(torqueLimits)
  {
    for(const auto & m : motorTorques_)
    {
      logger().addLogEntry("torqueStallRatio_" + m.module + "_" + m.joint,
                           [this, &m]()
                           { return std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]) / m.stall; });
    }
  }
  logger().addLogEntry("maxTorqueStallRatio", [this]() { return maxTorqueStallRatio(); });
  mc_rtc::log::success("WorkspaceRobogamiController init done ({} modules, torque limits {})", modules_.size(),
                       torqueLimits ? "on" : "off");
}

double WorkspaceRobogamiController::maxTorqueStallRatio() const
{
  double r = 0.0;
  for(const auto & m : motorTorques_)
  {
    r = std::max(r, std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]) / m.stall);
  }
  return r;
}

void WorkspaceRobogamiController::reset(const mc_control::ControllerResetData &)
{
  auto & torso = robot();
  // Torso tilted about its y axis (positive: leaning forward), workspace cases x_up (0) and x_up_tilt45 (45)
  double tilt = config()("torsoTiltDeg", 0.0) * mc_rtc::constants::PI / 180.0;
  Eigen::Vector3d position = config()("torsoPosition", Eigen::Vector3d(0., 0., 1.0));
  torso.posW(sva::PTransformd(mc_rbdyn::rpyToMat(0., tilt, 0.), position));

  // yawDeg: rotation of the top robot about the bottom surface's normal (z), as mc_robogami's workspace "yaw"
  auto placeOnTop = [this](const std::string & bottom, const std::string & bottomSurface, const std::string & top,
                           const std::string & topSurface, double yawDeg = 0.0)
  {
    auto & bottomRobot = robots().robot(bottom);
    auto & topRobot = robots().robot(top);
    sva::PTransformd X_0_s1 = sva::PTransformd(sva::RotZ(yawDeg * mc_rtc::constants::PI / 180.0))
                              * bottomRobot.surface(bottomSurface).X_0_s(bottomRobot);
    sva::PTransformd X_s2_b = topRobot.surface(topSurface).X_b_s().inv();
    sva::PTransformd X_b_r2 = topRobot.X_b1_b2(topRobot.surface(topSurface).bodyName(), "base");
    topRobot.posW(X_b_r2 * X_s2_b * X_0_s1);
  };
  // Optional start configuration (config "initialPosture": {robogami_<i>: {joint: angle}}, or the same in the file
  // initialPostureFile, see scripts/start_configuration.py); it must close the leg chains. The posture tasks take it
  // as their target.
  auto initialPosture = config()("initialPosture", mc_rtc::Configuration{});
  std::string initialPostureFile = config()("initialPostureFile", std::string{});
  if(!initialPostureFile.empty())
  {
    initialPosture = mc_rtc::Configuration(initialPostureFile)("initialPosture");
    mc_rtc::log::info("WorkspaceRobogamiController: initialPosture from {}", initialPostureFile);
  }
  for(const auto & name : modules_)
  {
    if(!initialPosture.has(name)) { continue; }
    auto & module = robots().robot(name);
    std::map<std::string, double> q = initialPosture(name);
    for(const auto & [joint, angle] : q)
    {
      if(!module.hasJoint(joint))
      {
        mc_rtc::log::error_and_throw("WorkspaceRobogamiController: initialPosture: {} has no joint {}", name, joint);
      }
      module.mbc().q[module.jointIndexByName(joint)][0] = angle;
    }
    module.forwardKinematics();
    mc_rtc::log::info("WorkspaceRobogamiController: {} starts in the initialPosture configuration", name);
  }

  placeOnTop(torso.name(), "Front", modules_.front(), "Base");
  // Connection yaws (deg, one per module-to-module connection; default 0)
  std::vector<double> yaws = config()("connectionYawDeg", std::vector<double>(modules_.size() - 1, 0.0));
  if(yaws.size() != modules_.size() - 1)
  {
    mc_rtc::log::error_and_throw("WorkspaceRobogamiController: connectionYawDeg needs {} angles", modules_.size() - 1);
  }
  for(size_t i = 0; i + 1 < modules_.size(); ++i)
  {
    placeOnTop(modules_[i], "Top", modules_[i + 1], "Base", yaws[i]);
    if(yaws[i] != 0.0)
    {
      mc_rtc::log::info("WorkspaceRobogamiController: {} on {} turned {:.1f} deg", modules_[i + 1], modules_[i], yaws[i]);
    }
  }

  // Base reset after placement (the contacts take the relative poses from here), with the torso as placed
  mc_control::fsm::Controller::reset({torso.mbc().q});

  // Hold the torso where it is
  if(!torsoTask_)
  {
    torsoTask_ = std::make_shared<mc_tasks::TransformTask>(torso.frame(torso.mb().body(0).name()),
                                                           config()("torsoStiffness", 1000.0),
                                                           config()("torsoWeight", 10000.0));
    solver().addTask(torsoTask_);
  }
  torsoTask_->target(torso.posW());

  std::map<std::string, double> jointWeights = config()("moduleJointWeights", std::map<std::string, double>{});
  for(const auto & name : modules_)
  {
    auto postureTask = getPostureTask(name);
    postureTask->jointWeights(jointWeights);
    if(gui()) for(const auto & jw : jointWeights) { gui()->removeElement({"Tasks", postureTask->name(), "Target"}, jw.first); }
  }

  // Gravity in the arm's base frame (sva rotations map world to body coordinates): selects mc_robogami's workspace case
  const auto & X_0_base = robots().robot(modules_.front()).bodyPosW("base");
  Eigen::Vector3d g = X_0_base.rotation() * Eigen::Vector3d(0., 0., -mc_rtc::constants::GRAVITY);
  mc_rtc::log::info("WorkspaceRobogamiController: torso tilt {:.0f} deg, gravity in the arm base frame ({:.3f}, {:.3f}, "
                    "{:.3f}) m/s^2",
                    tilt * 180.0 / mc_rtc::constants::PI, g.x(), g.y(), g.z());
  showWorkspace(g);
}

void WorkspaceRobogamiController::showWorkspace(const Eigen::Vector3d & gravityInBase)
{
  auto wsConfig = config()("workspace", mc_rtc::Configuration{});
  if(!gui() || !wsConfig("show", true)) { return; }
  std::vector<std::string> variants;
  for(const auto & m : modules_) { variants.push_back(robots().robot(m).module().name); }
  // workspace.file: a given .ws; workspace.arm: a named arm (e.g. B-M-S-yaw60); else the one for these modules
  std::string file = wsConfig("file", std::string{});
  std::string arm = wsConfig("arm", std::string{});
  std::string dir = wsConfig("directory", std::string{});
  auto ws = !file.empty()  ? mc_robogami::Workspace::load(file)
            : !arm.empty() ? mc_robogami::Workspace::forArm(arm, dir)
                           : mc_robogami::Workspace::forModules(variants, dir);
  std::vector<double> yaws = config()("connectionYawDeg", std::vector<double>(modules_.size() - 1, 0.0));
  if(yaws != ws->yaw())
  {
    mc_rtc::log::warning("WorkspaceRobogamiController: connectionYawDeg differs from the yaw workspace {} was made "
                         "with",
                         ws->arm());
  }
  auto dynamics = config()("dynamics", mc_rtc::Configuration{});
  bool torqueLimits = dynamics("enabled", true);
  const auto & c = torqueLimits ? ws->caseForGravity(gravityInBase) : ws->geometric();
  if(torqueLimits && std::abs(ws->stallFraction() - static_cast<double>(dynamics("stallTorqueFraction", 0.3))) > 1e-9)
  {
    mc_rtc::log::warning("WorkspaceRobogamiController: the workspace was made for {:.0f}% of stall, the torque limit "
                         "here is different",
                         ws->stallFraction() * 100.0);
  }
  std::array<double, 4> color = wsConfig("color", std::array<double, 4>{0.2, 0.6, 1.0, 0.25});
  mc_robogami::addWorkspaceToGui(*gui(), {"Workspace"}, ws, c.name,
                                 [this]() { return robots().robot(modules_.front()).bodyPosW("base"); },
                                 mc_rtc::gui::Color(color[0], color[1], color[2], color[3]));
  mc_rtc::log::info("WorkspaceRobogamiController: workspace {} case {} ({:.0f} cm3) in the GUI", ws->arm(), c.name,
                    c.volume * 1e6);
}

void WorkspaceRobogamiController::makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius)
{
  // The descriptions' single-point planar surfaces can only push. A gripper surface (bilateral contact) with three
  // points around the origin, each with two opposite friction cones, transmits a full wrench.
  if(!robot.hasSurface(surface))
  {
    mc_rtc::log::warning("WorkspaceRobogamiController: no surface {} on {} to make rigid", surface, robot.name());
    return;
  }
  const auto & old = robot.surface(surface);
  std::vector<sva::PTransformd> points;
  for(double a : {mc_rtc::constants::PI / 2.0, mc_rtc::constants::PI * 7.0 / 6.0, mc_rtc::constants::PI * 11.0 / 6.0})
  {
    Eigen::Vector3d p(radius * std::cos(a), radius * std::sin(a), 0.0);
    points.emplace_back(Eigen::Matrix3d::Identity(), p);
    points.emplace_back(sva::RotX(mc_rtc::constants::PI), p);
  }
  robot.addSurface(std::make_shared<mc_rbdyn::GripperSurface>(surface, old.bodyName(), old.X_b_s(), old.materialName(),
                                                              points, sva::PTransformd::Identity(), 0.0),
                   false);
}

std::shared_ptr<mc_solver::DynamicsConstraint> WorkspaceRobogamiController::moduleDynamics(
    const std::string & module,
    const mc_rtc::Configuration & config)
{
  auto & robot = robots().robot(module);
  auto motors = config("motors", std::vector<std::string>{"l1", "l2", "l3"});
  double fraction = config("stallTorqueFraction", 0.3);
  double passiveTorque = config("passiveTorqueLimit", 0.0);
  auto & tl = robot.tl();
  auto & tu = robot.tu();
  std::vector<bool> isMotor(robot.mb().nrJoints(), false);
  for(const auto & j : motors)
  {
    auto i = robot.jointIndexByName(j);
    isMotor[i] = true;
    double stall = tu[i][0];
    motorTorques_.push_back({module, j, i, stall});
    tl[i][0] = -fraction * stall;
    tu[i][0] = fraction * stall;
  }
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(isMotor[i] || robot.mb().joint(i).dof() == 0) { continue; }
    for(size_t k = 0; k < tl[i].size(); ++k)
    {
      tl[i][k] = -passiveTorque;
      tu[i][k] = passiveTorque;
    }
  }
  auto damper = config("damper", std::array<double, 3>{0.1, 0.01, 0.5});
  double velocityPercent = config("velocityPercent", 0.5);
  mc_rtc::log::info("WorkspaceRobogamiController: {} motor torques limited to {:.0f}% of stall", module,
                    fraction * 100.0);
  return std::make_shared<mc_solver::DynamicsConstraint>(robots(), robot.robotIndex(), solver().dt(), damper,
                                                         velocityPercent);
}
