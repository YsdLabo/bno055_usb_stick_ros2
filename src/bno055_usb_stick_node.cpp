#include <memory>
#include <string>
#include <thread>
#include <functional>

// ROS 2 Headers
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <tf2_ros/transform_broadcaster.h>

// Local Headers (以前のステップでROS 2向けに更新済み)
#include <bno055_usb_stick_ros2/bno055_usb_stick_ros2.hpp>

// -------------------------------------------------------------------------
// BNO055USBStickNode クラスの定義 
// -------------------------------------------------------------------------

/**
 * @brief BNO055 USB Stickからデータを読み取り、ROS 2トピックとして公開するノード。
 * Boost.Asioをバックグラウンドスレッドで実行して非同期I/Oを処理します。
 */
class BNO055USBStickNode : public rclcpp::Node {
public:
  BNO055USBStickNode(const rclcpp::NodeOptions &options) : Node("bno055_usb_stick_node", options) {
    // --- 1. パラメータ宣言と取得 ---
    pose_frame_id_ = this->declare_parameter<std::string>("pose_frame_id", "fixed");
    const bool publish_tf = this->declare_parameter<bool>("publish_tf", false);
    tf_frame_id_ = this->declare_parameter<std::string>("tf_frame_id", "fixed");
    tf_child_frame_id_ = this->declare_parameter<std::string>("tf_child_frame_id", "bno055");
    invert_tf_ = this->declare_parameter<bool>("invert_tf", false);

    // --- パブリッシャーのセットアップ ---
    out_pub_ = this->create_publisher<bno055_usb_stick_ros2_msgs::msg::Output>("output", 1); 
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu", 1);
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 1);
    mag_pub_ = this->create_publisher<sensor_msgs::msg::MagneticField>("magnetic_field", 1);
    temp_pub_ = this->create_publisher<sensor_msgs::msg::Temperature>("temperature", 1);
    if (publish_tf) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    }

    // --- BNO055デバイスの初期化 ---
    // Boost.Asio I/Oサービスを初期化
    asio_service_ = std::make_shared<boost::asio::io_service>();
    
    // BNO055USBStickデバイスを初期化し、コールバック関数を設定
    try {
      device_ = std::make_unique<bno055_usb_stick_ros2::BNO055USBStick>(
          this,
          std::bind(&BNO055USBStickNode::publish_data, this, std::placeholders::_1)
        );
      RCLCPP_INFO(this->get_logger(), "BNO055 USB Stick Node initialized and attempting connection.");
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize BNO055: %s", e.what());
    }
  }

  ~BNO055USBStickNode() override {
    RCLCPP_INFO(this->get_logger(), "BNO055 USB Stick Node shutdown complete.");
  }

private:
  void publish_data(const bno055_usb_stick_ros2_msgs::msg::Output &output) {
    // Outputメッセージを公開
    if (out_pub_->get_subscription_count() > 0) {
      out_pub_->publish(output);
    }

    // IMUメッセージを公開
    if (imu_pub_->get_subscription_count() > 0) {
      imu_pub_->publish(bno055_usb_stick_ros2::Decoder::toImuMsg(output));
    }
    
    // PoseStampedメッセージを公開
    if (pose_pub_->get_subscription_count() > 0) {
      pose_pub_->publish(bno055_usb_stick_ros2::Decoder::toPoseMsg(output, pose_frame_id_));
    }
    
    // MagneticFieldメッセージを公開
    if (mag_pub_->get_subscription_count() > 0) {
      mag_pub_->publish(bno055_usb_stick_ros2::Decoder::toMagMsg(output));
    }
    
    // Temperatureメッセージを公開
    if (temp_pub_->get_subscription_count() > 0) {
      temp_pub_->publish(bno055_usb_stick_ros2::Decoder::toTempMsg(output));
    }

    // TFをブロードキャスト
    if (tf_broadcaster_) {
      tf_broadcaster_->sendTransform(
          bno055_usb_stick_ros2::Decoder::toTFTransform(output, tf_frame_id_, tf_child_frame_id_, invert_tf_));
    }
  }

  // ROS 2 Publishers
  rclcpp::Publisher<bno055_usb_stick_ros2_msgs::msg::Output>::SharedPtr out_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temp_pub_;

  // TF2
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Parameters
  std::string pose_frame_id_;
  std::string tf_frame_id_;
  std::string tf_child_frame_id_;
  bool invert_tf_;

  // Boost.Asio and Device
  std::shared_ptr<boost::asio::io_service> asio_service_;
  std::unique_ptr<bno055_usb_stick_ros2::BNO055USBStick> device_;
  std::unique_ptr<std::thread> io_thread_;
};

// -------------------------------------------------------------------------
// エントリーポイント
// -------------------------------------------------------------------------

int main(int argc, char *argv[]) {
  // ROS 2の初期化
  rclcpp::init(argc, argv);
  
  // ノードの作成と実行
  rclcpp::spin(std::make_shared<BNO055USBStickNode>(rclcpp::NodeOptions()));
  
  // ROS 2のシャットダウン
  rclcpp::shutdown();
  return 0;
}

