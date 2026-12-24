cmake_minimum_required(VERSION 3.16)
project(wbmpc_bench CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
list(APPEND CMAKE_PREFIX_PATH "/opt/unitree_robotics/lib/cmake" $ENV{CONDA_PREFIX})
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(pinocchio REQUIRED)
find_package(aligator REQUIRED)
find_package(unitree_sdk2 REQUIRED)
set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

# every source file of the authors except main.cpp and the DDS/keyboard interface
file(GLOB AUTHORS ${ROOT}/src/mpc/*.cpp ${ROOT}/src/planner/*.cpp ${ROOT}/src/gait/*.cpp
  ${ROOT}/src/estimator/*.cpp ${ROOT}/src/utils/*.cpp)
list(APPEND AUTHORS ${ROOT}/src/robot_handler.cpp ${ROOT}/aligator_ext/solver-proxddp.cpp)
add_library(authors STATIC ${AUTHORS})
target_include_directories(authors PUBLIC ${ROOT}/include ${ROOT}/aligator_ext ${ROOT}/simulate/mujoco/include)
target_link_directories(authors PUBLIC ${ROOT}/simulate/mujoco/lib)
target_link_libraries(authors PUBLIC aligator::aligator pinocchio::pinocchio yaml-cpp mujoco)

foreach(tool lockstep check_jacobians)
  add_executable(${tool} ${tool}.cpp)
  target_link_libraries(${tool} PRIVATE authors)
endforeach()
# lockstep.cpp only reads the private solver residuals of the authors' MPC class
set_source_files_properties(lockstep.cpp PROPERTIES COMPILE_OPTIONS "-fno-access-control")

add_executable(record_pose record_pose.cpp)
target_link_libraries(record_pose PRIVATE unitree_sdk2)
