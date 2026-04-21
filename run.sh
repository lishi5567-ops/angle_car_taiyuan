#!/bin/bash
sleep 1
gnome-terminal --tab -x bash -c "source devel/setup.bash;roslaunch angle_car_taiyuan run_angle_car_taiyuan.launch;exec bash"

# sleep 2


# sleep 3
