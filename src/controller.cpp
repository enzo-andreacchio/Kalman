#include <signal.h>

#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "RobotController.h"
#include "SaiGraphics.h"
#include "SaiModel.h"
#include "SaiSimulation.h"
#include "tasks/JointTask.h"
#include "tasks/MotionForceTask.h"
#include "timer/LoopTimer.h"
#include "redis/RedisClient.h"
#include "redis_keys.h"
#include "logger/Logger.h"
bool fSimulationRunning = false;
void sighandler(int) { fSimulationRunning = false; }

using namespace std;
using namespace Eigen;

const string prefix = "";

const bool logging = true;

string world_file;
string robot_file;
string robot_name;
string plate_file;
string plate_name;

Vector3d sensed_force_world_frame;
Vector3d sensed_force_sensor_frame;
Vector3d sensed_moment_world_frame;
Vector3d sensed_moment_sensor_frame;

Vector3d marker_position = Vector3d::Zero();
Vector3d contact_point_estimate_world_frame = Vector3d::Zero();
Vector3d contact_point_estimate_sensor_frame = Vector3d::Zero();
Vector3d contact_position_world_frame = Vector3d::Zero();

VectorXd control_torques, ui_torques;
mutex torques_mutex;

const string link_name = "hand_saw";
// const string link_name = "blue_pen";
const Vector3d pos_in_link = Vector3d(0.0, 0.0, 0.0);
const Vector3d sensor_pos_in_link = Vector3d(0.0, 0.0, 0.0);

// state machine for control
#define FREE_SPACE 0
#define FORCE_CONTROL 1

// simulation and control loop
void control(shared_ptr<SaiModel::SaiModel> robot,
             shared_ptr<SaiSimulation::SaiSimulation> sim);
void simulation(shared_ptr<SaiModel::SaiModel> robot,
                shared_ptr<SaiModel::SaiModel> plate,
                shared_ptr<SaiSimulation::SaiSimulation> sim);

//------------ main function
int main(int argc, char **argv)
{

     SaiModel::URDF_FOLDERS["ROBOT_MODELS_FOLDER"] = string(ROBOT_MODELS_FOLDER);
     SaiModel::URDF_FOLDERS["WORLD_FILES_FOLDER"] = string(WORLD_FILES_FOLDER);
     SaiModel::URDF_FOLDERS["LOGGING_FOLDER"] = string(LOGGING_FOLDER);

     world_file = string(WORLD_FILES_FOLDER) + "/world.urdf";
     robot_file = string(ROBOT_MODELS_FOLDER) + "/panda/panda_arm_saw.urdf";
     // robot_file = string(ROBOT_MODELS_FOLDER) + "/panda/panda_arm_pen.urdf";
     robot_name = "panda";

     plate_file = string(WORLD_FILES_FOLDER) + "/plate.urdf";
     plate_name = "plate";

     cout << "Loading URDF world model file: "
          << SaiModel::ReplaceUrdfPathPrefix(world_file) << endl;

     signal(SIGABRT, &sighandler);
     signal(SIGTERM, &sighandler);
     signal(SIGINT, &sighandler);

     auto graphics = make_shared<SaiGraphics::SaiGraphics>(world_file);
     graphics->addUIForceInteraction(robot_name);

     graphics->showCollisionMesh(true, robot_name);
     graphics->showLinkFrame(false, robot_name, link_name);
     graphics->showWireMesh(false, robot_name);

     auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file);
     sim->setCoeffFrictionStatic(0.5);
     // sim->setCoeffFrictionStatic(0);
     sim->setCollisionRestitution(0.3);
     sim->disableJointLimits(robot_name);

     auto robot = make_shared<SaiModel::SaiModel>(robot_file);
     robot->setQ(sim->getJointPositions(robot_name));
     robot->updateModel();

     auto plate = make_shared<SaiModel::SaiModel>(plate_file);

     Affine3d T_sensor = Affine3d::Identity();
     T_sensor.translation() = sensor_pos_in_link;
     sim->addSimulatedForceSensor(robot_name, link_name, T_sensor, 15.0);
     // graphics->addForceSensorDisplay(sim->getAllForceSensorData()[0]);

     graphics->setCameraClippingPlanes(0.01, 50);
     graphics->setBackgroundColor(0.5, 0.7, 1.0);

     chai3d::cWorld *world = graphics->getWorld();
     chai3d::cColorf colorTop(0.5, 0.7, 1.0);
     world->m_fog->setEnabled(true);
     world->m_fog->m_color = colorTop;
     world->m_fog->setProperties(0.0, 40.0, 0.4);

     control_torques.setZero(robot->dof());
     ui_torques.setZero(robot->dof());

     fSimulationRunning = true;
     thread sim_thread(simulation, robot, plate, sim);

     thread ctrl_thread(control, robot, sim);

     // setup logger
     const string logging_folder = string(LOGGING_FOLDER) + "/";
     const string file_prefix = "contact_estimation";
     const string date_time_suffix = "";
     SaiCommon::Logger logger(logging_folder + file_prefix, true);
     logger.addToLog(contact_point_estimate_world_frame, "position_estimate");
     logger.addToLog(contact_position_world_frame, "position");
     logger.addToLog(sensed_force_world_frame, "sensed_force");
     logger.addToLog(sensed_moment_world_frame, "sensed_moment");

     if (logging)
          logger.start();

     Vector3d start_position = Vector3d::Zero();
     Vector3d end_position = Vector3d::Zero();
     chai3d::cShapeSphere *marker_sphere = graphics->createGoalSphere(marker_position, 0.005, chai3d::cColorf(0.9, 0.1, 0.1));
     chai3d::cMultiSegment *marker_line = graphics->createLineSegment(start_position, end_position, chai3d::cColorf(0.2, 0.8, 0.2), 1.0);
     // chai3d::cShapeSphere *contact_point_sphere = graphics->createGoalSphere(contact_position_world_frame, 0.02, chai3d::cColorf(0.0, 0.0, 0.0));
     chai3d::cShapeSphere *contact_point_estimate_sphere = graphics->createGoalSphere(contact_point_estimate_world_frame, 0.02, chai3d::cColorf(0.2, 0.2, 0.8));

     while (graphics->isWindowOpen())
     {

          graphics->updateRobotGraphics(robot_name, robot->q());
          graphics->updateRobotGraphics(plate_name, plate->q());
          // graphics->updateDisplayedForceSensor(sim->getAllForceSensorData()[0]);
          graphics->renderGraphicsWorld();
          {
               lock_guard<mutex> lock(torques_mutex);
               ui_torques = graphics->getUITorques(robot_name);
          }
          Vector3d axis = sensed_force_world_frame / sensed_force_world_frame.norm();
          start_position = marker_position + 0.5 * axis;
          end_position = marker_position - 0.5 * axis;
          graphics->updateGoalSphere(marker_sphere, marker_position, false);
          graphics->updateLineSegment(marker_line, start_position, end_position, chai3d::cColorf(0.2, 0.8, 0.2), 1.0, true);
          // graphics->updateGoalSphere(contact_point_sphere, contact_position_world_frame, true);
          graphics->updateGoalSphere(contact_point_estimate_sphere, contact_point_estimate_world_frame, true);
     }

     // stop simulation
     fSimulationRunning = false;
     sim_thread.join();
     ctrl_thread.join();

     logger.stop();

     return 0;
}

//------------------------------------------------------------------------------
void control(shared_ptr<SaiModel::SaiModel> robot,
             shared_ptr<SaiSimulation::SaiSimulation> sim)
{

     auto redis_client = make_shared<SaiCommon::RedisClient>(prefix);
     redis_client->connect();

     redis_client->addToSendGroup(SENSED_FORCE_WORLD_KEY, sensed_force_world_frame);
     redis_client->addToSendGroup(SENSED_MOMENT_WORLD_KEY, sensed_moment_world_frame);
     redis_client->addToSendGroup(SENSED_FORCE_SENSOR_KEY, sensed_force_sensor_frame);
     redis_client->addToSendGroup(SENSED_MOMENT_SENSOR_KEY, sensed_moment_sensor_frame);

     redis_client->addToReceiveGroup(CONTACT_POSITION_ESTIMATE_SENSOR_KEY, contact_point_estimate_sensor_frame);

     int state = FREE_SPACE;

     robot->updateModel();
     int dof = robot->dof();

     const Matrix3d initial_orientation = robot->rotation(link_name);
     const Vector3d initial_position = robot->position(link_name, pos_in_link) + Vector3d(-0.03, 0, 0);
     Vector3d goal_position = initial_position;
     Matrix3d rest_orientation = Matrix3d::Identity();
     rest_orientation << -1, 0, 0,
         0, 0, 1,
         0, 1, 0;
     Matrix3d rotation_z;
     double angle = 15.0 * M_PI / 180.0;
     rotation_z << cos(angle), -sin(angle), 0,
         sin(angle), cos(angle), 0,
         0, 0, 1;
     rest_orientation = rest_orientation * rotation_z;
     Matrix3d goal_orientation = rest_orientation;
     VectorXd initial_q = robot->q();

     vector<Vector3d> controlled_directions_translation = {Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()};
     vector<Vector3d> controlled_directions_rotation = {Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()};

     auto motion_force_task = make_shared<SaiPrimitives::MotionForceTask>(
         robot, link_name,
         controlled_directions_translation, controlled_directions_rotation,
         Affine3d(Translation3d(pos_in_link)),
         "motion_force_task", false);
     // motion_force_task->enablePassivity();
     motion_force_task->enableForceInertiaShaping();
     motion_force_task->disableInternalOtg();
     VectorXd motion_force_task_torques = VectorXd::Zero(dof);
     motion_force_task->setForceSensorFrame(link_name, Affine3d::Identity());
     motion_force_task->setGoalOrientation(goal_orientation);

     auto posture_task = make_shared<SaiPrimitives::JointTask>(robot, "posture_task");
     posture_task->setGoalPosition(initial_q);

     vector<shared_ptr<SaiPrimitives::TemplateTask>> task_list = {motion_force_task, posture_task};
     auto robot_controller = make_unique<SaiPrimitives::RobotController>(robot, task_list);

     double control_freq = 1000;
     double dt = 1.0 / control_freq;
     SaiCommon::LoopTimer timer(control_freq, 1e6);
     double start_time = 0.0;

     while (fSimulationRunning)
     {
          timer.waitForNextLoop();

          redis_client->receiveAllFromGroup();

          robot->setQ(sim->getJointPositions(robot_name));
          robot->setDq(sim->getJointVelocities(robot_name));
          robot->updateModel();

          motion_force_task->updateSensedForceAndMoment(sensed_force_sensor_frame, sensed_moment_sensor_frame);

          robot_controller->updateControllerTaskModels();

          motion_force_task->setClosedLoopForceControl();
          motion_force_task->setClosedLoopMomentControl();

          double sensed_force_norm = sensed_force_world_frame.norm();
          marker_position = motion_force_task->getCurrentPosition() +
                            sensed_force_world_frame.cross(sensed_moment_world_frame) / (sensed_force_norm * sensed_force_norm);

          contact_point_estimate_world_frame = robot->position(link_name, contact_point_estimate_sensor_frame);

          if (state == FREE_SPACE)
          {
               goal_position(2) -= 0.3 * dt; // move down at 0.3 m/s
               motion_force_task->setGoalPosition(goal_position);

               if (motion_force_task->getSensedForceControlWorldFrame()(2) <= -1.0)
               {
                    motion_force_task->parametrizeForceMotionSpaces(
                        1, Vector3d::UnitZ());
                    motion_force_task->parametrizeMomentRotMotionSpaces(
                        0, Vector3d::UnitZ());

                    motion_force_task->setGoalForce(-10.0 * Vector3d::UnitZ());
                    motion_force_task->setGoalMoment(Vector3d::Zero());

                    // motion_force_task->setForceControlGains(0.7, 5.0, 1.5);
                    motion_force_task->setForceControlGains(1.7, 5.0, 1.5);
                    motion_force_task->setMomentControlGains(0.7, 4.0, 1.5);

                    state = FORCE_CONTROL;
                    start_time = timer.elapsedSimTime();
               }
          }
          else if (state == FORCE_CONTROL)
          {
               double time = timer.elapsedSimTime() - start_time;

               double freq = 0.3; // frequency of the oscillation in Hz

               double angle = 10.0 * M_PI / 180.0 * sin(2 * M_PI * freq * time);
               Matrix3d rotation_z;
               rotation_z << cos(angle), -sin(angle), 0,
                   sin(angle), cos(angle), 0,
                   0, 0, 1;
               goal_orientation = rest_orientation * rotation_z;
               motion_force_task->setGoalOrientation(goal_orientation);

               goal_position(0) = initial_position(0) + 0.05 * sin(2 * M_PI * freq * time);
               motion_force_task->setGoalPosition(goal_position);

               if (motion_force_task->getSensedForceControlWorldFrame()(2) >= 0.0)
               {
                    motion_force_task->parametrizeForceMotionSpaces(0);
                    motion_force_task->parametrizeMomentRotMotionSpaces(0);

                    motion_force_task->setGoalPosition(initial_position);
                    motion_force_task->setGoalOrientation(goal_orientation);
                    state = FREE_SPACE;
               }
          }

          //------ compute the final torques
          {
               lock_guard<mutex> lock(torques_mutex);
               control_torques = robot_controller->computeControlTorques();
          }

          redis_client->sendAllFromGroup();
     }
     timer.stop();
     cout << "\nControl loop timer stats:\n";
     timer.printInfoPostRun();
}

//------------------------------------------------------------------------------
void simulation(shared_ptr<SaiModel::SaiModel> robot,
                shared_ptr<SaiModel::SaiModel> plate,
                shared_ptr<SaiSimulation::SaiSimulation> sim)
{
     fSimulationRunning = true;

     Vector3d plate_qd = Vector3d::Zero();
     Vector3d plate_torques = Vector3d::Zero();

     double sim_freq = 2000;
     SaiCommon::LoopTimer timer(sim_freq);

     sim->setTimestep(1.0 / sim_freq);

     while (fSimulationRunning)
     {
          timer.waitForNextLoop();
          double time = timer.elapsedSimTime();

          std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> contact_list = sim->getContactList(robot_name, link_name);
          if (!contact_list.empty())
               contact_position_world_frame = contact_list[0].first;

          sensed_force_sensor_frame = sim->getSensedForce(robot_name, link_name);
          sensed_moment_sensor_frame = sim->getSensedMoment(robot_name, link_name);
          sensed_force_world_frame = sim->getSensedForce(robot_name, link_name, false);
          sensed_moment_world_frame = sim->getSensedMoment(robot_name, link_name, false);

          plate->setQ(sim->getJointPositions(plate_name));
          plate->setDq(sim->getJointVelocities(plate_name));
          plate->updateKinematics();

          plate_qd(0) = 0.1 * sin(2 * M_PI * 0.12 * time);
          plate_qd(1) = 0.1 * cos(2 * M_PI * 0.12 * time);
          plate_qd(2) = 50.0 / 180.0 * M_PI * sin(2 * M_PI * 0.05 * time);

          plate_torques = -1000.0 * (plate->q() - plate_qd) - 75.0 * plate->dq();

          sim->setJointTorques(plate_name, plate_torques);

          {
               lock_guard<mutex> lock(torques_mutex);
               sim->setJointTorques(robot_name, control_torques + 5.0 * ui_torques);
          }

          sim->integrate();
     }
     timer.stop();
     cout << "\nSimulation loop timer stats:\n";
     timer.printInfoPostRun();
}