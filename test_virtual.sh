#!/bin/bash
# Convenience script to launch virtual RaspTank testing environment

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WORKSPACE_DIR="${SCRIPT_DIR}"

# Source ROS2
if [ ! -f "/opt/ros/jazzy/setup.bash" ]; then
    echo "ERROR: ROS2 Jazzy not found. Install with:"
    echo "  sudo apt install ros-jazzy-desktop"
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"

# Default mode
MODE="${1:-all}"

case "$MODE" in
    gazebo)
        echo "🤖 Launching Gazebo simulation..."
        ros2 launch rasptank_description gazebo.launch.py
        ;;
    bringup)
        echo "⚙️  Launching robot stack with mock hardware..."
        ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true rviz:=true
        ;;
    imu)
        echo "📊 Launching IMU sensor (mock mode)..."
        ros2 launch rasptank_imu imu.launch.py use_mock_hardware:=true
        ;;
    teleop)
        echo "🎮 Launching teleop (i/j/k/l to drive)..."
        ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
        ;;
    all)
        echo "🤖 Full virtual testing setup"
        echo ""
        echo "This will launch 4 windows. Close any to exit all."
        echo "  1. Gazebo simulation"
        echo "  2. Robot stack (RViz)"
        echo "  3. IMU sensor"
        echo "  4. Teleop keyboard control (i/j/k/l)"
        echo ""
        
        # Check if xterm is available
        if ! command -v xterm &> /dev/null; then
            echo "Installing xterm for multi-window launch..."
            sudo apt-get install -y xterm
        fi
        
        # Launch in separate terminals
        xterm -e "cd ${WORKSPACE_DIR} && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch rasptank_description gazebo.launch.py" &
        sleep 2
        
        xterm -e "cd ${WORKSPACE_DIR} && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch rasptank_bringup bringup.launch.py use_mock_hardware:=true rviz:=true" &
        sleep 2
        
        xterm -e "cd ${WORKSPACE_DIR} && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch rasptank_imu imu.launch.py use_mock_hardware:=true" &
        sleep 2
        
        xterm -e "cd ${WORKSPACE_DIR} && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true" &
        
        wait
        ;;
    *)
        echo "Usage: $0 [mode]"
        echo ""
        echo "Modes:"
        echo "  gazebo   - Start Gazebo simulation only"
        echo "  bringup  - Start robot stack with mock hardware (RViz)"
        echo "  imu      - Start IMU sensor node (mock mode)"
        echo "  teleop   - Start keyboard teleop (i/j/k/l)"
        echo "  all      - Launch everything in separate windows (default)"
        echo ""
        echo "Example: $0 all"
        exit 1
        ;;
esac
