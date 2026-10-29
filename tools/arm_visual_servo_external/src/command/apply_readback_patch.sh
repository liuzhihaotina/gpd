set -u
PKG=/home/ubuntu/ros2_ws/install/ros_robot_controller/lib/python3.10/site-packages/ros_robot_controller
cd "$PKG" || exit 9
python3 /tmp/patch_readback_recoverable.py || exit 8
for f in driver_owned_servo_readback.py ros_robot_controller_sdk.py; do
  python3 -c 'import py_compile,sys; py_compile.compile(sys.argv[1], doraise=True)' "$f" || exit 4
done
echo CHECKS_OK
