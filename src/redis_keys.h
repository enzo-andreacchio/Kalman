#pragma once

// - sensor
const std::string SENSED_FORCE_WORLD_KEY = "sai::sensors::panda::sensed_force_world";
const std::string SENSED_MOMENT_WORLD_KEY = "sai::sensors::panda::sensed_moment_world";
const std::string SENSED_FORCE_SENSOR_KEY = "sai::sensors::panda::sensed_force_sensor";
const std::string SENSED_MOMENT_SENSOR_KEY = "sai::sensors::panda::sensed_moment_sensor";
const std::string CONTACT_POSITION_ESTIMATE_SENSOR_KEY = "sai::sensors::panda::contact_position_estimate_sensor";
const std::string CONTACT_POSITION_ESTIMATE_WORLD_KEY = "sai::sensors::panda::contact_position_estimate_world";
const std::string CONTACT_POSITION_WORLD_KEY = "sai::sensors::panda::contact_position_world";

// - read:
const std::string JOINT_ANGLES_KEY = "sai::sensors::panda::joint_positions";
const std::string JOINT_VELOCITIES_KEY = "sai::sensors::panda::joint_velocities";
const std::string END_EFFECTOR_POSITION_KEY = "sai::sensors::panda::end_effector_position";
// - write
const std::string JOINT_TORQUES_COMMANDED_KEY = "sai::commands::panda::control_torques";
const std::string GRAVITY_COMP_ENABLED_KEY = "sai::simviz::gravity_comp_enabled";
