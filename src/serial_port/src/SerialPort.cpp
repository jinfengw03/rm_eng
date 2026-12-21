#include "serial_port/SerialPort.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>
#include <future>

SerialPort::SerialPort(const rclcpp::NodeOptions& options)
: Node("serial_port", options),
  reconnect_timer_(io_service_)
{
  port_names_ = this->declare_parameter<std::vector<std::string>>(
    "port_names", {"/dev/ttyACM0", "/dev/ttyACM1"});
  baud_rate_ = static_cast<uint32_t>(
    this->declare_parameter<int64_t>("baud_rate", 115200));
  configure_serial_options_ = this->declare_parameter<bool>(
    "configure_serial_options", true);
  reconnect_interval_ms_ = static_cast<int>(
    this->declare_parameter<int64_t>("reconnect_interval_ms", 1000));
  if (reconnect_interval_ms_ < 100) {
    reconnect_interval_ms_ = 100;
  }

  joint_state_publisher_ = this->create_publisher<JointStateMsg>("joint_states", 50);
  goal_joint_state_subscription_ = this->create_subscription<JointStateMsg>(
    "goal_joint_states",
    10,
    [this](const JointStateMsg::SharedPtr msg) {
      joint_states_for_send js{};
      std::string err;
      if (!serial_protocol::encodeJointStatePacket(msg->name, msg->position, js, &err)) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Dropping invalid /goal_joint_states message: %s", err.c_str());
        return;
      }
      auto packet = std::make_shared<PacketBuffer>(serial_protocol::serializePacket(js));
      enqueueWrite(packet);
    });

  work_guard_ = std::make_unique<boost::asio::io_service::work>(io_service_);
  io_thread_ = std::thread([this]() {
    io_service_.run();
  });

  if (!init()) {
    RCLCPP_WARN(
      this->get_logger(),
      "No serial device opened on startup; retrying every %d ms",
      reconnect_interval_ms_);
  }
}

SerialPort::~SerialPort()
{
  shutting_down_.store(true);

  if (io_thread_.joinable()) {
    std::promise<void> done;
    auto future = done.get_future();
    io_service_.post([this, &done]() {
      boost::system::error_code ec;
      reconnect_timer_.cancel(ec);
      closeSerialPortOnIoThread();
      done.set_value();
    });
    future.wait_for(std::chrono::seconds(2));
  }

  work_guard_.reset();
  io_service_.stop();
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
}

bool SerialPort::init()
{
  if (shutting_down_.load()) {
    return false;
  }
  auto promise = std::make_shared<std::promise<bool>>();
  auto future = promise->get_future();
  io_service_.post([this, promise]() {
    const bool ok = openSerialPortOnIoThread();
    if (ok) {
      startReadHeaderOnIoThread();
    } else {
      scheduleReconnectOnIoThread();
    }
    promise->set_value(ok);
  });
  return future.get();
}

void SerialPort::enqueueWrite(const PacketPtr& packet)
{
  if (!packet || shutting_down_.load()) {
    return;
  }
  io_service_.post([this, packet]() {
    if (shutting_down_.load() || !serial_port_ || !serial_port_->is_open()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Serial port is not open; dropping outgoing joint command");
      return;
    }
    if (write_queue_.size() >= kMaxWriteQueueSize) {
      write_queue_.pop_front();
    }
    const bool write_in_progress = !write_queue_.empty();
    write_queue_.push_back(packet);
    if (!write_in_progress) {
      startWriteNextOnIoThread();
    }
  });
}

void SerialPort::close()
{
  if (shutting_down_.load()) {
    return;
  }
  io_service_.post([this]() {
    closeSerialPortOnIoThread();
  });
}

bool SerialPort::openSerialPortOnIoThread()
{
  if (serial_port_ && serial_port_->is_open()) {
    return true;
  }

  for (const auto& candidate : port_names_) {
    auto port = std::make_shared<boost::asio::serial_port>(io_service_);
    boost::system::error_code ec;
    port->open(candidate, ec);
    if (ec || !port->is_open()) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to open serial port '%s': %s",
        candidate.c_str(), ec.message().c_str());
      continue;
    }

    if (configure_serial_options_) {
      // PENDING: Confirm exact MCU firmware baud rate (default 115200) on hardware.
      port->set_option(boost::asio::serial_port::baud_rate(baud_rate_), ec);
      if (ec) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to set baud_rate=%u on '%s': %s",
          baud_rate_, candidate.c_str(), ec.message().c_str());
        boost::system::error_code close_ec;
        port->close(close_ec);
        continue;
      }
      port->set_option(boost::asio::serial_port::character_size(8), ec);
      if (!ec) {
        port->set_option(
          boost::asio::serial_port::flow_control(boost::asio::serial_port::flow_control::none), ec);
      }
      if (!ec) {
        port->set_option(
          boost::asio::serial_port::parity(boost::asio::serial_port::parity::none), ec);
      }
      if (!ec) {
        port->set_option(
          boost::asio::serial_port::stop_bits(boost::asio::serial_port::stop_bits::one), ec);
      }
      if (ec) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to configure serial options on '%s': %s",
          candidate.c_str(), ec.message().c_str());
        boost::system::error_code close_ec;
        port->close(close_ec);
        continue;
      }
    }

    serial_port_ = std::move(port);
    port_name_ = candidate;
    reconnect_scheduled_ = false;
    RCLCPP_INFO(
      this->get_logger(), "Opened serial port '%s' (baud_rate=%u, configure_options=%s)",
      port_name_.c_str(), baud_rate_, configure_serial_options_ ? "true" : "false");
    return true;
  }

  return false;
}

void SerialPort::closeSerialPortOnIoThread()
{
  write_queue_.clear();
  if (serial_port_) {
    boost::system::error_code ec;
    if (serial_port_->is_open()) {
      serial_port_->cancel(ec);
      serial_port_->close(ec);
    }
    serial_port_.reset();
  }
}

void SerialPort::scheduleReconnectOnIoThread()
{
  if (shutting_down_.load() || reconnect_scheduled_) {
    return;
  }
  reconnect_scheduled_ = true;
  reconnect_timer_.expires_after(std::chrono::milliseconds(reconnect_interval_ms_));
  reconnect_timer_.async_wait([this](const boost::system::error_code& ec) {
    reconnect_scheduled_ = false;
    if (ec || shutting_down_.load()) {
      return;
    }
    if (openSerialPortOnIoThread()) {
      startReadHeaderOnIoThread();
    } else {
      scheduleReconnectOnIoThread();
    }
  });
}

void SerialPort::startWriteNextOnIoThread()
{
  if (shutting_down_.load() || write_queue_.empty() || !serial_port_ || !serial_port_->is_open()) {
    write_queue_.clear();
    return;
  }

  PacketPtr buffer = write_queue_.front();
  auto port = serial_port_;
  boost::asio::async_write(
    *port,
    boost::asio::buffer(*buffer),
    boost::asio::transfer_exactly(serial_protocol::kPacketSize),
    [this, buffer](const boost::system::error_code& ec, std::size_t /*bytes_transferred*/) {
      if (shutting_down_.load() || ec == boost::asio::error::operation_aborted) {
        write_queue_.clear();
        return;
      }
      if (ec) {
        RCLCPP_ERROR(
          this->get_logger(), "Serial write failed on '%s': %s; reconnecting",
          port_name_.c_str(), ec.message().c_str());
        closeSerialPortOnIoThread();
        scheduleReconnectOnIoThread();
        return;
      }
      if (!write_queue_.empty()) {
        write_queue_.pop_front();
      }
      if (!write_queue_.empty()) {
        startWriteNextOnIoThread();
      }
    });
}

void SerialPort::startReadHeaderOnIoThread()
{
  if (shutting_down_.load() || !serial_port_ || !serial_port_->is_open()) {
    return;
  }
  auto port = serial_port_;
  boost::asio::async_read(
    *port,
    boost::asio::buffer(header_buffer_),
    [this](const boost::system::error_code& ec, std::size_t /*bytes_transferred*/) {
      if (shutting_down_.load() || ec == boost::asio::error::operation_aborted) {
        return;
      }
      if (ec) {
        RCLCPP_ERROR(
          this->get_logger(), "Serial header read failed on '%s': %s; reconnecting",
          port_name_.c_str(), ec.message().c_str());
        closeSerialPortOnIoThread();
        scheduleReconnectOnIoThread();
        return;
      }
      if (header_buffer_[0] == serial_protocol::kPacketHeader) {
        startReadPayloadOnIoThread();
      } else {
        startReadHeaderOnIoThread();
      }
    });
}

void SerialPort::startReadPayloadOnIoThread()
{
  if (shutting_down_.load() || !serial_port_ || !serial_port_->is_open()) {
    return;
  }
  auto port = serial_port_;
  boost::asio::async_read(
    *port,
    boost::asio::buffer(payload_buffer_),
    boost::asio::transfer_exactly(serial_protocol::kPayloadSize),
    [this](const boost::system::error_code& ec, std::size_t /*bytes_transferred*/) {
      if (shutting_down_.load() || ec == boost::asio::error::operation_aborted) {
        return;
      }
      if (ec) {
        RCLCPP_ERROR(
          this->get_logger(), "Serial payload read failed on '%s': %s; reconnecting",
          port_name_.c_str(), ec.message().c_str());
        closeSerialPortOnIoThread();
        scheduleReconnectOnIoThread();
        return;
      }

      JointStateMsg joint_state_msg;
      joint_state_msg.header.frame_id = "base_link";
      joint_state_msg.header.stamp = this->now();
      serial_protocol::decodeJointStatePayload(
        payload_buffer_, joint_state_msg.name, joint_state_msg.position);
      joint_state_publisher_->publish(joint_state_msg);
      startReadHeaderOnIoThread();
    });
}

RCLCPP_COMPONENTS_REGISTER_NODE(SerialPort)
