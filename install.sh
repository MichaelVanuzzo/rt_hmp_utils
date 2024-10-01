#!/bin/bash

repos=(
    "git@github.com:Human-Pose-Forecasting/rt_hmp_interfaces.git"
    "git@github.com:Human-Pose-Forecasting/rt_hmp_utils.git"
    "git@github.com:HiROS-unipd/skeleton_msgs.git"
    "git@github.com:HiROS-unipd/k4abt_converter.git"
    "git@github.com:mguidolin/skeleton_group_visualizer.git"
    "git@github.com:mguidolin/mvn_converter.git"
    "git@github.com:mguidolin/skeleton_publisher.git"
    "git@github.com:mguidolin/skeleton_visualizer.git"
    "git@github.com:Human-Pose-Forecasting/anticipation_launch.git"
    "git@github.com:Human-Digital-Twin/skeleton_aligner.git"
    "git@github.com:WEM-Platform/xsens_mvn_driver.git"
)

clone_failed=false
clone_repo() {
    repo_url=$1
    index=$2
    total=$3
    echo
    echo "[$index/$total] Cloning: $repo_url"
    if ! git clone "$repo_url"; then
        clone_failed=true
    fi
}

# Default workspace directory
WORKSPACE_DIR=~/rt_ws

# If an argument is provided, use it as the workspace directory
if [ "$1" ]; then
  WORKSPACE_DIR=$1
else
  echo "You didn't put the effort to find a good name for the workspace so I'll just use the default one: $WORKSPACE_DIR :)"
fi

# Create a workspace
mkdir -p "$WORKSPACE_DIR/src"
cd "$WORKSPACE_DIR/src"

# Clone repositories
echo "Cloning repositories in $WORKSPACE_DIR/src"

# Ask user if they want to clone all repositories without further prompts
clone_all=false
while true; do
    read -p "Do you want to clone all repositories without being prompted for each one? (Y/n) " choice
    # Handle default 'Y' if the user presses Enter without input
    choice=${choice:-Y}
    case "$choice" in
        [Yy]* )
            echo "Cloning all repositories..."
            total_repos=${#repos[@]}
            for i in "${!repos[@]}"; do
                repo="${repos[$i]}"
                clone_repo "$repo" "$((i+1))" "$total_repos"
            done
            echo
            echo "All repositories cloned."
            clone_all=true
            break;;
        [Nn]* )
            echo "Proceeding with manual selection of repositories."
            break;;
        * )
            echo "What? Please answer Y or n.";;
    esac
done

echo

# Ask user for each repository if they want to clone it (only if they chose manual selection)
if [[ "$clone_all" == false ]]; then
    total_repos=${#repos[@]}
    for i in "${!repos[@]}"; do
        repo="${repos[$i]}"
        while true; do
            read -p "Do you want to clone $repo? (Y/n) " choice
            # Default to 'Y' if the user presses Enter
            choice=${choice:-Y}
            case "$choice" in
                [Yy]* )
                    clone_repo "$repo" "$((i+1))" "$total_repos"
                    break;;
                [Nn]* )
                    echo "Skipping $repo"
                    break;;
                * )
                    echo "What? Please answer Y or n.";;
            esac
        done
    done
fi

if [[ "$clone_failed" == true ]]; then
    echo "Some repositories failed to clone.
    If it is a permissions issue, as of 30/09/2024 all the repo access can be granted by Mattia Guidolin (mattia.guidolin@unipd.it).
    If the error is something else you can ask Google, ChatGPT, Copilot or consult the ancient scrolls of your Dungeon Master."
fi

# Clone and initialize rt_hmp_utils submodules
echo
echo "Cloning rt_hmp_utils submodules. This may take a while... Especially if your internet connection is slow..."
cd rt_hmp_utils
git submodule update --init --recursive

# Build the workspace
echo
echo "Building the workspace. If you think this is slow, consider buying a new computer :)"
cd "$WORKSPACE_DIR"
colcon build --symlink-install

# Done, just some reminders and easter eggs
echo "We're done!"
echo "- Don't forget to configurate the config files and the launch files."
echo "- Note that to use the Xsens parts you need to install the Xsens SDK, go to https://www.movella.com/support/software-documentation and download the MTw Awinda Software Suite for your OS."
echo "- Also, don't forget to source the workspace with 'source $WORKSPACE_DIR/install/setup.bash' EVERY time you open a new terminal."
echo "- Ah, don't worry about the stderr message of rt_hmp_utils, it's normal."
echo "Have a nice day!"
sleep 2
echo "."
sleep 2
echo "."
sleep 2
echo "."
sleep 2
echo "Ahahah, I've taken control of your computer now!!!"
sleep 4
echo "Oops, just a small bug, don't worry about it :)"
sleep 2
echo "Bye!"
