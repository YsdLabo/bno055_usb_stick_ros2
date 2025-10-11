<h1>bno055_usb_stick_ros2</h1>

<h2>Published Topics</h2>
<p>output (bno055_usb_stick_ros2_msgs/msg/Output)</p>
<p>imu (sensor_msgs/msg/Imu)</p>
<p>pose (geometry_msgs/msg/PoseStamped)</p>
<p>magnetic_field (sensor_msgs/msg/MagneticField)</p>
<p>temperature (sensor_msgs/msg/Temperature)</p>

<h2>Provided tf Transforms</h2>
<h3>fixed -> bno055</h3>
・never broadcasted unless ~publish_tf is true
・frame ids can be changed by ~tf_frame_id and ~tf_chiled_frame_id

<h2>Parameters</h2>
<p>port (string, default: "/dev/ttyACM0")</p>
<p>timeout (float, default: 1.0)</p>
<p>mode (string, default: "ndof")</p>
<p>frame_id (string, default: "bno055")</p>
<p>pose_frame_id (string, default: "fixed")</p>
<p>publish_tf (bool, default: false)</p>
<p>tf_frame_id (string, default: "fixed")</p>
<p>tf_child_frame_id (string, default: "bno055")</p>
<p>invert_tf (bool, default: false)</p>
