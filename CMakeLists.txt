cmake_minimum_required(VERSION 3.10)
project (kalman)
# SET(CMAKE_CXX_FLAGS "-std=c++17 -I/usr/include -I/usr/local/include -O3")
SET(CMAKE_CXX_FLAGS "-std=c++17 -I/usr/include -I/usr/local/include -g -O0")
SET(CMAKE_BUILD_TYPE "Release")

# Mac OS X global build options
if(CMAKE_SYSTEM_NAME MATCHES Darwin)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -I/opt/homebrew/include")
endif()

# set common dependencies
# - eigen3
set(EIGEN3_INCLUDE_DIR $ENV{EIGEN3_INCLUDE_DIR})
if(NOT EIGEN3_INCLUDE_DIR)
	find_package(Eigen3 QUIET)
	# TODO: Find automatic way to find for Ubuntu 14.04
	if(NOT EIGEN3_INCLUDE_DIR)
		set(EIGEN3_INCLUDE_DIR /usr/include/eigen3)
	endif()
endif()
include_directories(${EIGEN3_INCLUDE_DIR})

# # - CHAI3D
find_package(CHAI3D REQUIRED)
include_directories(${CHAI3D_INCLUDE_DIRS})
add_definitions(${CHAI3D_DEFINITIONS})
if (CMAKE_SYSTEM_NAME MATCHES Darwin)
  add_definitions(-D_MACOSX -DMACOSX)
elseif (CMAKE_SYSTEM_NAME MATCHES Linux)
  add_definitions(-D_LINUX -DLINUX)
endif () #NOTE: Windows is currently unsupported
link_directories(${CHAI3D_LIBRARY_DIRS})

# - SAI-SIMULATION
find_package(SAI-SIMULATION REQUIRED)
include_directories(${SAI-SIMULATION_INCLUDE_DIRS})
add_definitions(${SAI-SIMULATION_DEFINITIONS})

# - SAI-MODEL
FIND_PACKAGE(SAI-MODEL REQUIRED)
include_directories(${SAI-MODEL_INCLUDE_DIRS})
add_definitions(${SAI-MODEL_DEFINITIONS})

# - SAI-GRAPHICS
FIND_PACKAGE(SAI-GRAPHICS REQUIRED)
include_directories(${SAI-GRAPHICS_INCLUDE_DIRS})
add_definitions(${SAI-GRAPHICS_DEFINITIONS})

# - SAI-COMMON
find_package(SAI-COMMON REQUIRED)
include_directories(${SAI-COMMON_INCLUDE_DIRS})
add_definitions(${SAI-COMMON_DEFINITIONS})

# - SAI-URDF
find_package(SAI-URDF REQUIRED)
include_directories(${SAI-URDF_INCLUDE_DIRS})
add_definitions(${SAI-URDF_DEFINITIONS})

# - SAI-PRIMITIVES
find_package(SAI-PRIMITIVES REQUIRED)
include_directories(${SAI-PRIMITIVES_INCLUDE_DIRS})
add_definitions(${SAI-PRIMITIVES_DEFINITIONS})

# - SAI-INTERFACES
find_package(SAI-INTERFACES REQUIRED)
include_directories(${SAI-INTERFACES_INCLUDE_DIRS})

# - glfw3
find_package(glfw3 QUIET)
find_library(GLFW_LIBRARY glfw)

# - hiredis
find_library(HIREDIS_LIBRARY hiredis)


set(KALMAN_COMMON_LIBRARIES
    ${SAI-PRIMITIVES_LIBRARIES}
    ${SAI-INTERFACES_LIBRARIES}
    ${SAI-GRAPHICS_LIBRARIES}
    ${SAI-MODEL_LIBRARIES}
    ${SAI-SIMULATION_LIBRARIES}
    ${SAI-COMMON_LIBRARIES}
    ${SAI-URDF_LIBRARIES}
    ${SAI-COMMON_LIBRARIES}
    ${CHAI3D_LIBRARIES}
    ${HIREDIS_LIBRARY}
    ${GLFW_LIBRARY}
)

# set the resources folder
set(RESOURCES_FOLDER ${PROJECT_SOURCE_DIR}/resources)
add_definitions(-DRESOURCES_FOLDER="${RESOURCES_FOLDER}")

# set the robot models folder
set(ROBOT_MODELS_FOLDER ${RESOURCES_FOLDER}/robot_models)
add_definitions(-DROBOT_MODELS_FOLDER="${ROBOT_MODELS_FOLDER}")

# set the config files folder
set(CONFIG_FILES_FOLDER ${RESOURCES_FOLDER}/config_files)
add_definitions(-DCONFIG_FILES_FOLDER="${CONFIG_FILES_FOLDER}")

# set the world files folder
set(WORLD_FILES_FOLDER ${RESOURCES_FOLDER}/world_files)
add_definitions(-DWORLD_FILES_FOLDER="${WORLD_FILES_FOLDER}")

# set the logging folder
set(LOGGING_FOLDER ${PROJECT_SOURCE_DIR}/logs)
add_definitions(-DLOGGING_FOLDER="${LOGGING_FOLDER}")

set(KALMAN_BINARY_DIR ${PROJECT_SOURCE_DIR}/bin)

add_subdirectory(${PROJECT_SOURCE_DIR}/src)