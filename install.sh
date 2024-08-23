#!/bin/bash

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

# Clone all the repositories
echo "Cloning repositories in $WORKSPACE_DIR/src"
echo "[1/4]"
git clone git@github.com:Human-Pose-Forecasting/rt_hmp_interfaces.git
echo "[2/4]"
git clone git@github.com:HiROS-unipd/skeleton_msgs.git
echo "[3/4]"
git clone git@github.com:HiROS-unipd/skeleton_visualizer.git
echo "[4/4] Almost there..."
git clone git@github.com:Human-Pose-Forecasting/rt_hmp_utils.git

# Clone and initialize the submodules
echo
echo "Cloning submodules. This may take a while... Especially if your internet connection is slow..."
cd rt_hmp_utils
git submodule update --init --recursive

# Build the workspace
echo
echo "Building the workspace. If you think this is slow, consider buying a new computer :)"
cd "$WORKSPACE_DIR"
colcon build --symlink-install

# Done, just some reminders and easter eggs
echo "We're done! Don't forget to configurate the config files and the launch files."
echo "Also, don't forget to source the workspace with 'source $WORKSPACE_DIR/install/setup.bash' EVERY time you open a new terminal."
echo "Ah, don't worry about the stderr message of rt_hmp_utils, it's normal."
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
