# Source from a fresh Bash terminal after colcon build.
_mct_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash || return
source "$_mct_root/install/local_setup.bash" || return
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_BUILTIN_TRANSPORTS='LARGE_DATA?max_msg_size=1MB&sockets_size=4MB&non_blocking=false'
export OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=4
_mct_plugin="$_mct_root/.task2_scene_clock/lib/libgz-sim-scene-broadcaster-system.so"
if [[ ${MCT443S_WSL_CLOCK:-auto} == off ]]; then
    unset MCT443S_SCENE_BROADCASTER
elif [[ -d /mnt/wslg && -r $_mct_plugin && $(gz sim --versions) == 8.15.0 ]]; then
    export MCT443S_SCENE_BROADCASTER="${MCT443S_SCENE_BROADCASTER:-$_mct_plugin}"
fi
unset _mct_root _mct_plugin
