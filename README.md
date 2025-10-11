<h1>bno055_usb_stick_ros2</h1>

<h2>Published Topics</h2>
<p>output (bno055_usb_stick_ros2_msgs/msg/Output)</p>
<p>imu (sensor_msgs/msg/Imu)</p>
pose (geometry_msgs/msg/PoseStamped)
magnetic_field (sensor_msgs/msg/MagneticField)
temperature (sensor_msgs/msg/Temperature)

Provided tf Transforms
fixed -> bno055
・never broadcasted unless ~publish_tf is true
・frame ids can be changed by ~tf_frame_id and ~tf_chiled_frame_id

Parameters
port (string, default: "/dev/ttyACM0")
timeout (float, default: 1.0)
mode (string, default: "ndof")
frame_id (string, default: "bno055")
pose_frame_id (string, default: "fixed")
publish_tf (bool, default: false)
tf_frame_id (string, default: "fixed")
tf_child_frame_id (string, default: "bno055")
invert_tf (bool, default: false)
