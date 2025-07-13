cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)
add_compile_options(-std=c++11)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  simulation
  geometry_msgs 
  mav_msgs
  eigen_conversions
  tf_conversions
  geometry_msgs
)




catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dummy_controller
#  CATKIN_DEPENDS mav_msgs roscpp std_msgs
#  DEPENDS system_lib
  CATKIN_DEPENDS 
  simulation 
  roscpp 
  std_msgs
  mav_msgs 
  tf
  eigen_conversions
  tf_conversions
  geometry_msgs

)

find_package(Eigen3)

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

include_directories(${catkin_INCLUDE_DIRS})
add_executable(dummy_controller_node src/dummy_controller_node.cpp)
add_dependencies(dummy_controller_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(dummy_controller_node ${catkin_LIBRARIES})

