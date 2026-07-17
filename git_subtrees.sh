#!/bin/bash

declare -A subtrees=(
    ["src/DynamixelSDK"]="git@github.com:CJT-Robotics/DynamixelSDK.git|noetic"
    ["src/FAST_LIO"]="git@github.com:CJT-Robotics/FAST_LIO.git|main"
    ["src/Livox-SDK2"]="git@github.com:CJT-Robotics/Livox-SDK2.git|master"
    ["src/catkin_simple"]="git@github.com:CJT-Robotics/catkin_simple.git|master"
    ["src/cuckoo_time_translator"]="git@github.com:CJT-Robotics/cuckoo_time_translator.git|master"
    ["src/dynamixel_controller"]="git@github.com:CJT-Robotics/dynamixel_controller.git|master"
    ["src/dynamixel_ros_control"]="git@github.com:CJT-Robotics/dynamixel_ros_control.git|master"
    ["src/error404_description"]="git@github.com:CJT-Robotics/error404_description.git|master"
    # ["src/error404_meshes"]="|"
    ["src/estop_bridge"]="git@github.com:CJT-Robotics/estop_bridge.git|master"
    ["src/ik_viz"]="git@github.com:CJT-Robotics/ik_viz.git|master"
    ["src/joint_state_offset"]="git@github.com:CJT-Robotics/joint_state_offset.git|master"
    ["src/libseek-thermal"]="git@github.com:CJT-Robotics/libseek-thermal.git|master"
    ["src/livox_ros_driver2"]="git@github.com:CJT-Robotics/livox_ros_driver2.git|master"
    ["src/magnetometer"]="git@github.com:CJT-Robotics/magnetometer.git|master"
    ["src/map_viz"]="git@github.com:CJT-Robotics/map_viz.git|master"
    ["src/multiaudio_transmit"]="git@github.com:CJT-Robotics/multiaudio_transmit.git|ros_noetic_robot"
    ["src/relay_control"]="git@github.com:CJT-Robotics/relay_control.git|master"
    ["src/robotworkshop"]="git@github.com:CJT-Robotics/robotworkshop.git|master"
    ["src/rtp_sender"]="git@github.com:CJT-Robotics/rtp_sender.git|master"
)

if [[ -z "$1" ]]; then
    echo "Nutzung: ./git_subtrees.sh [push|pull]"
    exit 1
fi

action=$1

for path in "${!subtrees[@]}"; do
    IFS="|" read -r url branch <<< "${subtrees[$path]}"
    
    echo "----------------------------------------------------"
    echo "Aktion: $action | Pfad: $path | Branch: $branch"
    echo "----------------------------------------------------"
    
    case $action in
        push)
            git subtree push --prefix="$path" "$url" "$branch"
            ;;
        pull)
            git subtree pull --prefix="$path" "$url" "$branch" --squash
            ;;
        *)
            echo "Unbekannte Aktion: $action. Nutze 'push' oder 'pull'."
            exit 1
            ;;
    esac
done

echo "Fertig!"