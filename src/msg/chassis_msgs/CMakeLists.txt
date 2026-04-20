cmake_minimum_required(VERSION 2.8.3)
project(chassis_msgs)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  std_msgs
)



add_message_files(
    FILES
  Chassis_Cmd.msg
  Chassis_Msg.msg
  Extra_Cmd.msg
)


 generate_messages(
   DEPENDENCIES
   geometry_msgs std_msgs
 )


catkin_package(
        CATKIN_DEPENDS message_runtime geometry_msgs message_generation std_msgs

)


include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)


