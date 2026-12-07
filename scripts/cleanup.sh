#!/bin/bash
# Author: pguifon@idf.upv.es

set -e  
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m'

print_header() {
    echo -e "${BLUE}"
    echo "==============================================================================="
    echo "  iiwa14 Full Stack Reset (Gazebo + MoveIt2 + RViz2)"
    echo "  ROS2 Direct Application Method"
    echo "==============================================================================="
    echo -e "${NC}"
}
print_success() { echo -e "${GREEN}✓ $1${NC}"; }
print_warning() { echo -e "${YELLOW}⚠ $1${NC}"; }
print_error()   { echo -e "${RED}✗ $1${NC}"; }
print_info()    { echo -e "${CYAN}ℹ $1${NC}"; }
print_step() {
    echo ""
    echo -e "${BLUE}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo -e "${BLUE}  STEP: $1${NC}"
    echo -e "${BLUE}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
}

# patterns are anchored to executable paths so they never match unrelated shells
# (e.g. a terminal whose command line merely contains "ros2 launch")
PAT_LAUNCH='^[^ ]*python3 [^ ]*/ros2 (launch|run|bag) '
PAT_DEMO='^[^ ]*python3( -[^ ]+)* [^ ]*static_demo[0-9]*\.py'
PAT_RVIZ='(^|/)rviz2( |$)'
PAT_MOVE_GROUP='/moveit_ros_move_group/move_group( |$)'
PAT_RSP='/robot_state_publisher/robot_state_publisher( |$)'
PAT_BRIDGE='/ros_gz_bridge/parameter_bridge( |$)'
PAT_CREATE='/ros_gz_sim/create( |$)'
PAT_SPAWNER='/controller_manager/spawner( |$)'
PAT_CONTROL='/controller_manager/ros2_control_node( |$)'
PAT_GZ='^(/bin/sh -c )?(ruby [^ ]+/)?gz sim( |$)'
ALL_PATTERNS="$PAT_LAUNCH|$PAT_DEMO|$PAT_RVIZ|$PAT_MOVE_GROUP|$PAT_RSP|$PAT_BRIDGE|$PAT_CREATE|$PAT_SPAWNER|$PAT_CONTROL|$PAT_GZ"

kill_process() {
    local name=$1
    local pattern=$2
    local first_signal=${3:-SIGTERM}
    local wait_s=${4:-1}

    if pgrep -f "$pattern" > /dev/null 2>&1; then
        print_info "Killing: $name"
        pkill -"$first_signal" -f "$pattern" 2>/dev/null || true
        sleep "$wait_s"
        if pgrep -f "$pattern" > /dev/null 2>&1; then
            print_warning "$name didn't respond to $first_signal, forcing SIGKILL..."
            pkill -SIGKILL -f "$pattern" 2>/dev/null || true
            sleep 1
        fi
        if pgrep -f "$pattern" > /dev/null 2>&1; then
            print_error "Failed to kill $name — manual intervention may be needed"
        else
            print_success "$name stopped"
        fi
    else
        print_info "$name was not running, skipping"
    fi
}

print_header

# SIGINT first so launch files shut their children down cleanly
print_step "Stopping ros2 launch/run/bag and demos"
kill_process "ros2 launch/run/bag" "$PAT_LAUNCH" SIGINT 5
kill_process "static demos"        "$PAT_DEMO"   SIGINT 2

print_step "Stopping RViz2 and MoveIt2"
kill_process "RViz2"      "$PAT_RVIZ"
kill_process "move_group" "$PAT_MOVE_GROUP"

# children left alive when a launch is SIGKILLed; a surviving robot_state_publisher
# re-publishes the old URDF and Gazebo spawns a stale robot model
print_step "Cleaning up orphan ROS2 nodes"
kill_process "robot_state_publisher" "$PAT_RSP"
kill_process "ros_gz parameter_bridge" "$PAT_BRIDGE"
kill_process "ros_gz_sim create"     "$PAT_CREATE"
kill_process "controller spawner"    "$PAT_SPAWNER"
kill_process "ros2_control_node"     "$PAT_CONTROL"

print_step "Stopping Gazebo Harmonic"
kill_process "gz sim" "$PAT_GZ"

print_step "Resetting ROS2 daemon (stale node/topic cache)"
if command -v ros2 > /dev/null 2>&1; then
    ros2 daemon stop > /dev/null 2>&1 || true
    print_success "ros2 daemon stopped"
else
    print_info "ros2 not in PATH, skipping"
fi

print_step "Final verification"
sleep 2

REMAINING=$(pgrep -fa "$ALL_PATTERNS" 2>/dev/null || true)
if [ -n "$REMAINING" ]; then
    print_warning "Some processes may still be alive:"
    echo "$REMAINING"
    print_info "Run: kill -9 <PID> manually if needed"
else
    print_success "All processes confirmed dead"
fi

echo ""
print_success "Reset complete — safe to run run_simulation.sh again"
echo ""