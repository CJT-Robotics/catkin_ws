#!/bin/bash

declare -A subtrees=(
    # ["src/error404_meshes"]="|"
    ["src/joint_monitor_plugin"]="git@github.com:CJT-Robotics/joint_monitor_plugin.git|master"
    ["src/joy_launcher"]="git@github.com:CJT-Robotics/joy_launcher.git|master"
    ["src/magnetometer_visualizer_plugin"]="git@github.com:CJT-Robotics/magnetometer_visualizer_plugin.git|master"
    ["src/multiaudio_transmit"]="git@github.com:CJT-Robotics/multiaudio_transmit.git|ros_noetic_operator"
    ["src/relay_control_plugin"]="git@github.com:CJT-Robotics/relay_control_plugin.git|master"
    ["src/rtp_receiver"]="git@github.com:CJT-Robotics/rtp_receiver.git|master"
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