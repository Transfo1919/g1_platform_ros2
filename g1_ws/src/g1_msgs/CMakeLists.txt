cmake_minimum_required(VERSION 3.8)
project(g1_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointTemps.msg"
  "msg/HandState.msg"
  "srv/SdkAction.srv"
  "srv/HandGesture.srv"
  "srv/EmergencyStop.srv"
  "srv/SetHandIdle.srv"
  "srv/ArmExecuteActionRaw.srv"
  "action/PlayGesture.action"
  "action/ArmGesture.action"
  DEPENDENCIES std_msgs sensor_msgs
)

ament_package()
