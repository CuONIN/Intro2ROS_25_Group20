sudo apt update \
     && apt-get install \
     python3-pip 
# common dependencies for ros and perception dependencies
sudo apt-get install \
    build-essential \
    python3-catkin-tools \
    ros-noetic-depth-image-proc \
    ros-noetic-octomap \
    ros-noetic-octomap-rviz-plugins \
    ros-noetic-octomap-server \
    ros-noetic-octomap-msgs 

# yolov8 python dependencies
pip install \
    --upgrade \
    numpy \
    opencv-python \
    python-dateutil \
    ultralytics

# planning dependencies
sudo apt-get install \
     ros-noetic-teb-local-planner \
     ros-noetic-move-base \
     ros-noetic-ackermann-msgs 

# Add ~/.local/bin to PATH for current session
export PATH="$HOME/.local/bin:$PATH"

# Add to bashrc for future sessions
echo 'export PATH="$HOME/.local/bin:$PATH"' >> ~/.bashrc

echo "Installation complete. Please run 'source ~/.bashrc' or restart your terminal to update PATH."


