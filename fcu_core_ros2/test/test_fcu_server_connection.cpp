#include "../src/fcu_server_connection.h"

#include <poll.h>
#include <iostream>

namespace
{
void require(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

struct Client
{
  explicit Client(int port)
  {
    fd = socket(AF_INET, SOCK_STREAM, 0);
    require(fd >= 0, "client socket failed");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(port));
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    require(connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0,
      "client connect failed");
  }
  ~Client() {if (fd >= 0) {close(fd);}}
  void stop() {close(fd); fd = -1;}
  int fd = -1;
};

std::vector<uint8_t> packet(const mavlink_message_t & message)
{
  std::vector<uint8_t> bytes(MAVLINK_MAX_PACKET_LEN);
  bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &message));
  return bytes;
}

void send_bytes(int fd, const std::vector<uint8_t> & bytes)
{
  size_t sent = 0;
  while (sent < bytes.size()) {
    const auto count = send(fd, bytes.data() + sent, bytes.size() - sent, MSG_NOSIGNAL);
    require(count > 0, "client send failed");
    sent += static_cast<size_t>(count);
  }
}

std::vector<uint8_t> receive_bytes(int fd, size_t size)
{
  std::vector<uint8_t> bytes(size);
  size_t received = 0;
  while (received < size) {
    pollfd event{fd, POLLIN, 0};
    require(::poll(&event, 1, 1000) > 0, "receive timed out");
    const auto count = recv(fd, bytes.data() + received, size - received, 0);
    require(count > 0, "client receive failed");
    received += static_cast<size_t>(count);
  }
  return bytes;
}
}  // namespace

int main()
{
  try {
    FcuServerConnection server(0);
    std::vector<mavlink_message_t> received;
    const auto handler = [&received](const mavlink_message_t & message) {
        received.push_back(message);
      };
    auto now = FcuServerConnection::Clock::now();
    server.poll(handler, now);
    require(!server.connected(), "idle server connected unexpectedly");

    bool bind_failed = false;
    try {FcuServerConnection duplicate(server.port());}
    catch (const std::runtime_error &) {bind_failed = true;}
    require(bind_failed, "duplicate listener should fail to bind");

    Client client(server.port());
    server.poll(handler, now);
    require(server.connected() && !server.ready(), "new client must wait for heartbeat");

    mavlink_message_t heartbeat{};
    mavlink_heartbeat_t heartbeat_data{};
    mavlink_msg_heartbeat_encode(254, MAV_COMP_ID_MISSIONPLANNER, &heartbeat, &heartbeat_data);
    const auto heartbeat_bytes = packet(heartbeat);
    send_bytes(client.fd, {heartbeat_bytes.begin(), heartbeat_bytes.begin() + 3});
    server.poll(handler, now);
    require(received.empty(), "fragment must not decode as a frame");
    send_bytes(client.fd, {heartbeat_bytes.begin() + 3, heartbeat_bytes.end()});
    server.poll(handler, now);
    require(server.ready() && received.size() == 1, "split heartbeat did not decode");

    mavlink_message_t mode{};
    mavlink_set_mode_t mode_data{};
    mode_data.base_mode = MAV_MODE_AUTO_ARMED;
    mavlink_msg_set_mode_encode(254, MAV_COMP_ID_MISSIONPLANNER, &mode, &mode_data);
    const auto mode_bytes = packet(mode);
    auto corrupted = mode_bytes;
    corrupted.back() ^= 0xFF;
    std::vector<uint8_t> combined = corrupted;
    combined.insert(combined.end(), mode_bytes.begin(), mode_bytes.end());
    combined.insert(combined.end(), heartbeat_bytes.begin(), heartbeat_bytes.end());
    send_bytes(client.fd, combined);
    server.poll(handler, now);
    require(received.size() == 3, "coalesced frames or invalid CRC handling failed");
    require(received[1].msgid == MAVLINK_MSG_ID_SET_MODE, "mode frame was lost");
    require(server.enqueue(mode) && server.enqueue(heartbeat), "enqueue failed");
    server.poll(handler, now);
    auto expected = mode_bytes;
    expected.insert(expected.end(), heartbeat_bytes.begin(), heartbeat_bytes.end());
    require(receive_bytes(client.fd, expected.size()) == expected, "outgoing stream changed");

    // A truncated old session and unsent bytes must never leak to a new peer.
    send_bytes(client.fd, {heartbeat_bytes.begin(), heartbeat_bytes.begin() + 4});
    server.poll(handler, now);
    require(server.enqueue(mode), "enqueue before disconnect failed");
    client.stop();
    server.poll(handler, now);
    require(!server.connected() && !server.ready(), "EOF did not reset session");
    Client second(server.port());
    server.poll(handler, now);
    send_bytes(second.fd, heartbeat_bytes);
    server.poll(handler, now);
    require(server.ready() && received.size() == 4, "reconnect parser was not reset");
    pollfd no_stale_data{second.fd, POLLIN, 0};
    require(::poll(&no_stale_data, 1, 0) == 0, "stale queued data crossed sessions");

    now += std::chrono::seconds(4);
    send_bytes(second.fd, heartbeat_bytes);
    server.poll(handler, now);
    server.poll(handler, now + std::chrono::seconds(4));
    require(server.ready(), "heartbeat did not extend the deadline");
    server.poll(handler, now + std::chrono::seconds(5));
    require(!server.connected(), "missing heartbeat did not disconnect");
    second.stop();

    now += std::chrono::seconds(10);
    Client silent(server.port());
    server.poll(handler, now);
    server.poll(handler, now + std::chrono::seconds(5));
    require(!server.connected(), "client without first heartbeat did not expire");
    silent.stop();

    Client slow(server.port());
    server.poll(handler, now);
    for (int i = 0; i < 10000 && server.connected(); ++i) {server.enqueue(heartbeat);}
    require(!server.connected(), "send queue must be bounded");
    require(server.take_disconnect_reason() == "TCP send queue overflow", "wrong overflow reason");
    std::cout << "PASS: TCP framing, CRC, telemetry stream, reconnect, timeout and queue bounds\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
