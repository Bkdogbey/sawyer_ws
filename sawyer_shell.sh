#!/bin/bash
# Start container if not running
if ! docker ps --format '{{.Names}}' | grep -q '^sawyer_noetic$'; then
    echo "Starting sawyer_noetic container..."
    docker run -d --name sawyer_noetic \
        --network=host \
        --add-host=021611CP00085.local:169.254.24.101 \
        -v /home/pi/sawyer_ws:/root/sawyer_ws \
        -w /root/sawyer_ws \
        -it osrf/ros:noetic-desktop-full /bin/bash
    sleep 2
fi

# Ensure robot hostname resolves inside container
docker exec sawyer_noetic bash -c "grep -q 021611CP00085.local /etc/hosts || echo '169.254.24.101 021611CP00085.local' >> /etc/hosts"

# Exec into container with intera environment pre-sourced
docker exec -it sawyer_noetic bash --rcfile <(cat <<'RCEOF'
[ -f /etc/bash.bashrc ] && source /etc/bash.bashrc
source /opt/ros/noetic/setup.bash
source /root/sawyer_ws/devel/setup.bash
export ROS_MASTER_URI=http://169.254.24.101:11311
export ROS_IP=169.254.161.216
export PS1="\[\033[00;33m\][intera - ${ROS_MASTER_URI}]\[\033[00m\] \u@\h:\w\$ "
cd /root/sawyer_ws
RCEOF
)
