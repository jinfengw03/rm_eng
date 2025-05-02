#ifndef SERIAL_PORT_HPP
#define SERIAL_PORT_HPP

#include "serial_port/RMEngJointState.hpp"
#include "serial_port/serial_protocol.hpp"

#include <boost/asio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

class SerialPort : public rclcpp::Node {
public:
  using JointStateMsg = sensor_msgs::msg::JointState;
  using PacketBuffer = std::array<uint8_t, serial_protocol::kPacketSize>;
  using PacketPtr = std::shared_ptr<PacketBuffer>;

  explicit SerialPort(const rclcpp::NodeOptions& options);
  ~SerialPort() override;

  bool init();
  void enqueueWrite(const PacketPtr& packet);
  void close();

private:
  // All Boost.Asio serial_port operations run strictly on io_thread_
  // to avoid cross-thread data races.
  bool openSerialPortOnIoThread();
  void closeSerialPortOnIoThread();
  void scheduleReconnectOnIoThread();
  void startReadHeaderOnIoThread();
  void startReadPayloadOnIoThread();
  void startWriteNextOnIoThread();

  uint32_t baud_rate_{115200};
  bool configure_serial_options_{true};
  int reconnect_interval_ms_{1000};
  std::vector<std::string> port_names_;
  std::string port_name_;

  boost::asio::io_service io_service_;
  std::unique_ptr<boost::asio::io_service::work> work_guard_;
  boost::asio::steady_timer reconnect_timer_;
  std::shared_ptr<boost::asio::serial_port> serial_port_;
  std::thread io_thread_;
  std::atomic<bool> shutting_down_{false};
  bool reconnect_scheduled_{false};

  std::array<uint8_t, 1> header_buffer_{};
  std::array<uint8_t, serial_protocol::kPayloadSize> payload_buffer_{};
  std::deque<PacketPtr> write_queue_;
  static constexpr std::size_t kMaxWriteQueueSize = 64;

  rclcpp::Subscription<JointStateMsg>::SharedPtr goal_joint_state_subscription_;
  rclcpp::Publisher<JointStateMsg>::SharedPtr joint_state_publisher_;
};

#endif  // SERIAL_PORT_HPP
