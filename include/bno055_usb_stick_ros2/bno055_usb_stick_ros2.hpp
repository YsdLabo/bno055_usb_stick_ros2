#ifndef BNO055_USB_STICK_BNO055_USB_STICK_NODE_HPP
#define BNO055_USB_STICK_BNO055_USB_STICK_NODE_HPP

#include <algorithm>
#include <deque>
#include <sstream>
#include <string>
#include <memory>
#include <chrono>
#include <thread>
#include <iomanip>

// ROS 2 Headers
#include <rclcpp/rclcpp.hpp>

// Local Headers (Dummy or Ported)
#include <bno055_usb_stick_ros2/constants.hpp>
#include <bno055_usb_stick_ros2/decoder.hpp>
#include <bno055_usb_stick_ros2/match_conditions.hpp>
#include <bno055_usb_stick_ros2_msgs/msg/output.hpp>

// Boost Headers (Serial communication logic retained)
#include <boost/asio.hpp>
#include <boost/asio/deadline_timer.hpp>
#include <boost/asio/io_service.hpp>
#include <boost/asio/read_until.hpp>
#include <boost/asio/serial_port.hpp>
#include <boost/asio/streambuf.hpp>
#include <boost/asio/write.hpp>
#include <boost/bind.hpp>
#include <boost/cstdint.hpp>
#include <boost/function.hpp>
#include <boost/system/error_code.hpp>
#include <boost/system/system_error.hpp>

using namespace std::chrono_literals;

namespace bno055_usb_stick_ros2 {

class BNO055USBStick {
public:
  using Callback = boost::function< void(const bno055_usb_stick_ros2_msgs::msg::Output &) >;

private:
  rclcpp::Node* node_;

  // Boost.Asioの非同期処理スレッド
  std::unique_ptr<std::thread> asio_thread_;

  // Boost.Asioオブジェクト
  std::unique_ptr<boost::asio::io_service> asio_service_;
  boost::asio::serial_port serial_;
  boost::asio::deadline_timer timer_;

  // Parameters
  std::string port_;
  double timeout_sec_;
  std::string mode_;
  
  // Buffers
  std::deque< const boost::uint8_t * > commands_;
  boost::asio::streambuf buffer_;

  // callback given by the user
  const Callback callback_;
  
  // Decoder
  Decoder decoder_;

public:
  BNO055USBStick(rclcpp::Node* node, const Callback &callback)
    : node_(node),
      asio_service_(std::make_unique<boost::asio::io_context>()), 
      serial_(*asio_service_), timer_(*asio_service_), 
      port_(node->declare_parameter("port", "/dev/ttyACM0")),
      timeout_sec_(node->declare_parameter("timeout", 1.0)),
      mode_(node->declare_parameter("mode", "ndof")),
      callback_(callback),
      decoder_(node)
      
  {
    RCLCPP_INFO(node_->get_logger(), "BNO055 Node initialized. Port: %s, Mode: %s", 
                port_.c_str(), mode_.c_str());

    // Initial start of the communication
    start();

    // Start Boost.Asio thread
    // io_serviceを別スレッドで実行し、ROS 2のExecutorと独立して非同期I/Oを処理
    asio_thread_ = std::make_unique<std::thread>([this]() {
      RCLCPP_INFO(node_->get_logger(), "Starting Boost.Asio service thread.");
      asio_service_->run();
      RCLCPP_INFO(node_->get_logger(), "Boost.Asio service thread finished.");
    });
  }

  virtual ~BNO055USBStick() { 
    RCLCPP_INFO(node_->get_logger(), "Shutting down BNO055 Node.");
    stop();
    
    // io_serviceを停止させ、実行スレッドを待機
    if (asio_service_ && !asio_service_->stopped()) {
      asio_service_->stop();
    }
    if (asio_thread_->joinable()) {
      asio_thread_->join();
    }
  }

private:
  void start() {
    stop(); // 前の操作を停止
    
    // シリアルポート設定
    try {
      serial_.open(port_);

      typedef boost::asio::serial_port Serial;
      serial_.set_option(Serial::baud_rate(115200));
      serial_.set_option(Serial::flow_control(Serial::flow_control::none));
      serial_.set_option(Serial::parity(Serial::parity::none));
      serial_.set_option(Serial::stop_bits(Serial::stop_bits::one));
      serial_.set_option(Serial::character_size(8));
    } catch (const boost::system::system_error &error) {
      RCLCPP_ERROR(node_->get_logger(), "Serial port open failed on %s: %s. Retrying...", 
                   port_.c_str(), error.what());
      restart(); 
      return;
    }

    // コマンドのパッキング
    commands_.clear();
    const boost::uint8_t **command_set = nullptr;
    if (mode_ == "ndof") {
        command_set = Constants::toNDOFCommands();
    } else if (mode_ == "imu") {
        command_set = Constants::toIMUCommands();
    } else {
        RCLCPP_WARN(node_->get_logger(), "Unknown mode \"%s\". Using default \"ndof\".", mode_.c_str());
        command_set = Constants::toNDOFCommands();
    }
    
    for (const boost::uint8_t **command = command_set; *command; ++command) {
        commands_.push_back(*command);
    }
    for (const boost::uint8_t **command = Constants::startStreamCommands(); *command; ++command) {
        commands_.push_back(*command);
    }

    // コマンド送信開始
    startSendCommand();
  }

  void startSendCommand() {
    if (commands_.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "startSendCommand: No command in the queue");
      restart();
      return;
    }

    const boost::uint8_t *command(commands_.front());
    boost::asio::async_write(serial_,
      boost::asio::buffer(command, Constants::getCommandLength(command)),
      boost::bind(&BNO055USBStick::handleSendCommand, this, _1, _2));

    startWaitDeadline(&BNO055USBStick::restart);
  }

  void handleSendCommand(const boost::system::error_code &error, const std::size_t bytes) {
    cancelWaitDeadline();

    if (error) {
      RCLCPP_ERROR(node_->get_logger(), "handleSendCommand: %s", error.message().c_str());
      restart();
      return;
    }

    commands_.pop_front();
    startWaitResponse();
  }

  void startWaitResponse() {
    boost::asio::async_read_until(serial_, buffer_, ResponseCondition(),
    boost::bind(&BNO055USBStick::handleWaitResponse, this, _1, _2));

    startWaitDeadline(&BNO055USBStick::restart);
  }

  void handleWaitResponse(const boost::system::error_code &error, const std::size_t bytes) {
    cancelWaitDeadline();

    if (error) {
      RCLCPP_ERROR(node_->get_logger(), "handleWaitResponse: %s", error.message().c_str());
      restart();
      return;
    }

    buffer_.consume(bytes);

    if (!commands_.empty()) {
      startSendCommand();
    } else {
      RCLCPP_INFO(node_->get_logger(), "BNO055 configuration complete. Starting data stream.");
      startWaitData();
    }
  }

  void startWaitData() {
    using boost::placeholders::_1;
    boost::asio::async_read_until(serial_, buffer_, DataCondition(),
    boost::bind(&BNO055USBStick::handleWaitData, this, _1, _2));

    startWaitDeadline(&BNO055USBStick::restart);
  }

  void handleWaitData(const boost::system::error_code &error, const std::size_t bytes) {
    cancelWaitDeadline();

    if (error) {
      RCLCPP_ERROR(node_->get_logger(), "handleWaitData: %s", error.message().c_str());
      restart();
      return;
    }

    if(callback_) {
      const boost::uint8_t *data_end(
        boost::asio::buffer_cast<const boost::uint8_t * >(buffer_.data()) + bytes);
      const boost::uint8_t *data_begin(data_end - Constants::DAT_LEN);
      const bno055_usb_stick_ros2_msgs::msg::Output output(decoder_.decode(data_begin));
      callback_(output);
    }

    buffer_.consume(bytes);
    startWaitData();
  }

  void stop() {
    try {
      timer_.cancel();
      
      if (serial_.is_open()) {
        serial_.cancel();
        serial_.close();
      }
    } catch (const boost::system::system_error &error) {
      RCLCPP_ERROR(node_->get_logger(), "Stop failed: %s", error.what());
    }
  }

  void restart() {
    RCLCPP_WARN(node_->get_logger(), "Attempting restart in %.1f seconds...", timeout_sec_);
    startWaitDeadline(&BNO055USBStick::start);
  }

  void startWaitDeadline(void (BNO055USBStick::*handler)()) {
    // ROS 1のDurationをBoostのtime_durationに変換
    timer_.expires_from_now(boost::posix_time::milliseconds(static_cast<long>(timeout_sec_ * 1000)));
    timer_.async_wait(boost::bind(&BNO055USBStick::handleWaitDeadline, this, boost::asio::placeholders::error, handler));
  }

  void cancelWaitDeadline() { timer_.cancel(); }

  void handleWaitDeadline(const boost::system::error_code &error,
                          void (BNO055USBStick::*handler)()) {
    if (error == boost::asio::error::operation_aborted) {
      return;
    } else if (error) {
      RCLCPP_ERROR(node_->get_logger(), "handleWaitDeadline error: %s", error.message().c_str());
      return;
    }

    // タイムアウト発生時にシリアル操作をキャンセル
    try {
      if (serial_.is_open()) {
        serial_.cancel();
      }
    } catch (const boost::system::system_error &error_on_cancel) {
      RCLCPP_ERROR(node_->get_logger(), "handleWaitDeadline (cancel) error: %s", error_on_cancel.what());
    }

    // startまたはrestartを実行
    if (handler) {
      (this->*handler)();
    }
  }
};
} // namespace bno055_usb_stick

#endif // BNO055_USB_STICK_BNO055_USB_STICK_NODE_HPP

