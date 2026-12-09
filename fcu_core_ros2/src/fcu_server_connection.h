#ifndef FCU_CORE__FCU_SERVER_CONNECTION_H_
#define FCU_CORE__FCU_SERVER_CONNECTION_H_

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "../mavlink/common/mavlink.h"

// Single-client, nonblocking TCP transport. All methods run on the ROS executor thread.
class FcuServerConnection
{
public:
  using Clock = std::chrono::steady_clock;
  using MessageHandler = std::function<void(const mavlink_message_t &)>;

  explicit FcuServerConnection(int port, double heartbeat_timeout = 5.0)
  : timeout_(make_timeout(heartbeat_timeout))
  {
    if (port < 0 || port > 65535) {
      throw std::invalid_argument("Invalid TCP port");
    }
    listener_ = socket(AF_INET, SOCK_STREAM, 0);
    if (listener_ < 0) {
      throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    }
    int opt = 1;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(static_cast<uint16_t>(port));
    if (setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0 ||
      !nonblocking(listener_) ||
      bind(listener_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0 ||
      listen(listener_, 1) < 0)
    {
      const std::string error = std::strerror(errno);
      close(listener_);
      listener_ = -1;
      throw std::runtime_error("TCP listen: " + error);
    }
    socklen_t length = sizeof(address);
    if (getsockname(listener_, reinterpret_cast<sockaddr *>(&address), &length) < 0) {
      const std::string error = std::strerror(errno);
      close(listener_);
      listener_ = -1;
      throw std::runtime_error("getsockname: " + error);
    }
    port_ = ntohs(address.sin_port);
  }

  ~FcuServerConnection()
  {
    if (client_ >= 0) {close(client_);}
    if (listener_ >= 0) {close(listener_);}
  }

  FcuServerConnection(const FcuServerConnection &) = delete;
  FcuServerConnection & operator=(const FcuServerConnection &) = delete;

  int port() const {return port_;}
  bool connected() const {return client_ >= 0;}
  bool ready() const {return connected() && heartbeat_received_;}

  std::string take_disconnect_reason()
  {
    std::string reason;
    reason.swap(disconnect_reason_);
    return reason;
  }

  void poll(const MessageHandler & handler, Clock::time_point now = Clock::now())
  {
    if (!connected()) {
      client_ = accept(listener_, nullptr, nullptr);
      if (client_ < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
          disconnect_reason_ = std::string("accept: ") + std::strerror(errno);
        }
        return;
      }
      int opt = 1;
      if (!nonblocking(client_) ||
        setsockopt(client_, IPPROTO_TCP, TCP_NODELAY, &opt, sizeof(opt)) < 0)
      {
        disconnect("Cannot configure TCP client");
        return;
      }
      last_heartbeat_ = now;
    }
    // Bound work per tick so an active peer cannot starve ROS callbacks.
    std::array<uint8_t, 8192> bytes{};
    for (int batch = 0; batch < 8 && connected(); ++batch) {
      const auto count = recv(client_, bytes.data(), bytes.size(), 0);
      if (count == 0) {
        disconnect("Client closed connection");
        return;
      }
      if (count < 0) {
        if (errno == EINTR) {continue;}
        if (errno == EAGAIN || errno == EWOULDBLOCK) {break;}
        disconnect(std::string("recv: ") + std::strerror(errno));
        return;
      }
      for (ssize_t i = 0; i < count && connected(); ++i) {
        mavlink_message_t message{};
        mavlink_status_t status{};
        if (mavlink_frame_char_buffer(
            &rx_message_, &rx_status_, bytes[i], &message, &status) == MAVLINK_FRAMING_OK)
        {
          if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            heartbeat_received_ = true;
            last_heartbeat_ = now;
          }
          handler(message);
        }
      }
    }
    // Also expire clients that connect but never send their first heartbeat.
    if (connected() && now - last_heartbeat_ >= timeout_) {
      disconnect("Remote heartbeat timed out");
    }
    flush();
  }

  bool enqueue(const mavlink_message_t & message)
  {
    if (!connected()) {return false;}
    std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto size = mavlink_msg_to_send_buffer(bytes.data(), &message);
    if (pending_.size() - sent_ + size > 32768) {
      disconnect("TCP send queue overflow");
      return false;
    }
    if (sent_ != 0) {
      pending_.erase(pending_.begin(), pending_.begin() + sent_);
      sent_ = 0;
    }
    pending_.insert(pending_.end(), bytes.begin(), bytes.begin() + size);
    return true;
  }

private:
  static Clock::duration make_timeout(double seconds)
  {
    if (!std::isfinite(seconds) || seconds <= 0.0 || seconds > 3600.0) {
      throw std::invalid_argument("Invalid heartbeat timeout");
    }
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
  }

  static bool nonblocking(int fd)
  {
    const int flags = fcntl(fd, F_GETFL, 0);
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) >= 0;
  }

  void disconnect(const std::string & reason)
  {
    if (client_ >= 0) {close(client_);}
    client_ = -1;
    heartbeat_received_ = false;
    rx_message_ = {};
    rx_status_ = {};
    pending_.clear();
    sent_ = 0;
    disconnect_reason_ = reason;
  }

  void flush()
  {
    while (connected() && sent_ < pending_.size()) {
      const auto count = send(
        client_, pending_.data() + sent_, pending_.size() - sent_, MSG_NOSIGNAL);
      if (count < 0) {
        if (errno == EINTR) {continue;}
        if (errno == EAGAIN || errno == EWOULDBLOCK) {return;}
        disconnect(std::string("send: ") + std::strerror(errno));
        return;
      }
      if (count == 0) {return;}
      sent_ += static_cast<size_t>(count);
    }
    if (sent_ == pending_.size()) {
      pending_.clear();
      sent_ = 0;
    }
  }

  int listener_ = -1;
  int client_ = -1;
  int port_ = 0;
  bool heartbeat_received_ = false;
  Clock::time_point last_heartbeat_{};
  Clock::duration timeout_;
  mavlink_message_t rx_message_{};
  mavlink_status_t rx_status_{};
  std::vector<uint8_t> pending_;
  size_t sent_ = 0;
  std::string disconnect_reason_;
};

#endif  // FCU_CORE__FCU_SERVER_CONNECTION_H_
