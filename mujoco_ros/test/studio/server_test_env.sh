# Sourced by the mujoco_server shell tests.
# server_command <ros_version> <mujoco_server> <key:=value>... fills SERVER_CMD.
# Keys use '/' as separator. ROS 1 sets them as private parameters on a private rosmaster, ROS 2 as overrides.

start_ros1_master() {
	local port=$((20000 + $$ % 20000))
	export ROS_MASTER_URI=http://localhost:$port
	rosmaster --core -p "$port" >/dev/null 2>&1 &
	MASTER_PID=$!
	trap 'kill $MASTER_PID 2>/dev/null' EXIT
	for _ in $(seq 1 50); do
		rosparam list >/dev/null 2>&1 && return 0
		sleep 0.2
	done
	echo "FAIL: rosmaster did not come up on port $port"
	exit 1
}

server_command() {
	local ros_version=$1 binary=$2 kv key
	shift 2
	SERVER_CMD=("$binary")
	if [ "$ros_version" = 1 ]; then
		start_ros1_master
		for kv in "$@"; do
			rosparam set "/mujoco_server/${kv%%:=*}" "${kv#*:=}" || exit 1
		done
	else
		SERVER_CMD+=(--ros-args)
		for kv in "$@"; do
			key=${kv%%:=*}
			SERVER_CMD+=(-p "${key//\//.}:=${kv#*:=}")
		done
	fi
}
