cmake_minimum_required(VERSION 3.10.0)
project(wbmpc VERSION 0.1.0 LANGUAGES C CXX)
list(APPEND CMAKE_PREFIX_PATH "/opt/unitree_robotics/lib/cmake")
list(APPEND CMAKE_PREFIX_PATH $ENV{CONDA_PREFIX})
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(pinocchio REQUIRED)
find_package(aligator REQUIRED)
find_package(unitree_sdk2 REQUIRED)

include_directories(include aligator_ext)

set(WBMPC_SRC
  src/main.cpp
  src/interface/unitree_interface.cpp
  src/interface/user_command.cpp
  src/mpc/condensed_inv_dyn_function.cpp
  src/mpc/condensed_inv_torque_function.cpp
  src/mpc/condensed_inv_wbd_ocp.cpp
  src/estimator/lkf_estimator.cpp
  src/gait/gait_sequence.cpp
  src/mpc/constrained_fwd_wbd_ocp.cpp
  src/mpc/fwd_dyn_ode.cpp
  src/mpc/fwd_wbd_ocp.cpp
  src/mpc/inv_dyn_function.cpp
  src/mpc/inv_wbd_ocp.cpp
  src/mpc/mpc.cpp
  src/mpc/ocp_base.cpp
  src/planner/foot_planner.cpp
  src/planner/state_planner.cpp
  src/robot_handler.cpp
  src/utils/cubic_spline.cpp
  src/utils/interpolator.cpp
  src/utils/kinematics_hessian.cpp
  src/utils/logger.cpp
  aligator_ext/solver-proxddp.cpp
)

add_executable(wbmpc ${WBMPC_SRC})
target_link_libraries(wbmpc
  PRIVATE
  aligator::aligator
  pinocchio::pinocchio
  yaml-cpp
  unitree_sdk2
)
target_compile_definitions(wbmpc
  PRIVATE
  PROJECT_DIR=\"${PROJECT_SOURCE_DIR}\"
)
target_include_directories(wbmpc PRIVATE include)
