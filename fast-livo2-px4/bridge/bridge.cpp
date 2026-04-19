// gz_tcp_relay - host-side bridge for FAST-LIVO2-on-PX4-rover.
//
// Subscribes to Gazebo Transport topics published by gz-sim for the rover
// (IMU, gpu_lidar PointCloudPacked, camera Image, optional CameraInfo) and
// forwards each message as a length-prefixed, tagged, serialized protobuf
// over a plain TCP stream. A matching receiver in the Docker container
// deserializes and republishes as ROS1 sensor_msgs for FAST-LIVO2.
//
// Wire framing (big-endian for length, one-byte tag, then raw protobuf bytes):
//   [uint32 payload_len][uint8 tag][payload_len-1 bytes of proto]
//
// Tags:
//   1 = gz::msgs::IMU
//   2 = gz::msgs::PointCloudPacked
//   3 = gz::msgs::Image
//   4 = gz::msgs::CameraInfo
//
// Only one client at a time: the bridge accepts a connection, streams until
// the client disconnects, then waits for the next one. This keeps the code
// trivial and matches our one-consumer topology (Docker receiver).

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>

#include <gz/transport/Node.hh>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/camera_info.pb.h>

namespace {

constexpr uint8_t kTagImu         = 1;
constexpr uint8_t kTagPointCloud  = 2;
constexpr uint8_t kTagImage       = 3;
constexpr uint8_t kTagCameraInfo  = 4;

std::atomic<int>   g_client_fd{-1};
std::mutex         g_write_mu;
std::atomic<bool>  g_shutdown{false};

// Write all bytes or fail. On any write error, close the client socket so the
// accept loop re-opens a fresh one. Never abort the process on client errors.
bool WriteAll(int fd, const void *buf, size_t len) {
  const uint8_t *p = static_cast<const uint8_t *>(buf);
  size_t off = 0;
  while (off < len) {
    ssize_t n = ::send(fd, p + off, len - off, 0);
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) return false;
    off += static_cast<size_t>(n);
  }
  return true;
}

void PublishFrame(uint8_t tag, const std::string &payload) {
  int fd = g_client_fd.load();
  if (fd < 0) return;  // No client connected; drop silently.

  // payload_len counts the tag byte plus the protobuf bytes.
  const uint32_t payload_len =
      static_cast<uint32_t>(payload.size() + 1);
  const uint32_t net_len = htonl(payload_len);

  std::lock_guard<std::mutex> lock(g_write_mu);
  // Re-check under lock: another callback may have closed the fd.
  fd = g_client_fd.load();
  if (fd < 0) return;

  if (!WriteAll(fd, &net_len, sizeof(net_len)) ||
      !WriteAll(fd, &tag, 1) ||
      (payload.size() && !WriteAll(fd, payload.data(), payload.size()))) {
    // Client went away mid-frame: close and let accept loop recover.
    ::shutdown(fd, SHUT_RDWR);
    ::close(fd);
    g_client_fd.store(-1);
    std::cerr << "[bridge] client write failed (errno=" << errno
              << "); closing\n";
  }
}

template <typename ProtoT>
auto MakeHandler(uint8_t tag) {
  return [tag](const ProtoT &msg) {
    std::string buf;
    if (!msg.SerializeToString(&buf)) return;
    PublishFrame(tag, buf);
  };
}

void HandleSignal(int) { g_shutdown.store(true); }

int AcceptOne(int listen_fd) {
  sockaddr_in peer{};
  socklen_t len = sizeof(peer);
  int fd = ::accept(listen_fd, reinterpret_cast<sockaddr *>(&peer), &len);
  if (fd < 0) return -1;
  // Low-latency writes; the receiver drains promptly.
  int one = 1;
  ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  char ip[INET_ADDRSTRLEN] = {};
  ::inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip));
  std::cerr << "[bridge] client connected from " << ip << ":"
            << ntohs(peer.sin_port) << "\n";
  return fd;
}

}  // namespace

int main(int argc, char **argv) {
  // Defaults assume PX4 launches with PX4_GZ_WORLD=rover_livo and
  // PX4_SIM_MODEL=rover_ackermann_livo. Override via env if you rename.
  const std::string world =
      std::getenv("LIVO_WORLD") ? std::getenv("LIVO_WORLD") : "rover_livo";
  const std::string model =
      std::getenv("LIVO_MODEL") ? std::getenv("LIVO_MODEL")
                                : "rover_ackermann_livo";
  const std::string base = "/world/" + world + "/model/" + model +
                           "/link/base_link/sensor/";
  const std::string imu_topic    = base + "imu_sensor/imu";
  const std::string lidar_topic  = base + "gpu_lidar_vlp16/scan/points";
  const std::string image_topic  = base + "camera_front/image";
  const std::string caminfo_topic = base + "camera_front/camera_info";

  const uint16_t port = static_cast<uint16_t>(
      std::getenv("LIVO_PORT") ? std::atoi(std::getenv("LIVO_PORT")) : 7400);

  gz::transport::Node node;
  if (!node.Subscribe<gz::msgs::IMU>(imu_topic,
          MakeHandler<gz::msgs::IMU>(kTagImu))) {
    std::cerr << "[bridge] failed to subscribe: " << imu_topic << "\n";
    return 1;
  }
  if (!node.Subscribe<gz::msgs::PointCloudPacked>(lidar_topic,
          MakeHandler<gz::msgs::PointCloudPacked>(kTagPointCloud))) {
    std::cerr << "[bridge] failed to subscribe: " << lidar_topic << "\n";
    return 1;
  }
  if (!node.Subscribe<gz::msgs::Image>(image_topic,
          MakeHandler<gz::msgs::Image>(kTagImage))) {
    std::cerr << "[bridge] failed to subscribe: " << image_topic << "\n";
    return 1;
  }
  // camera_info is optional - sensor may not publish it until first frame.
  // Subscribe but ignore failure.
  node.Subscribe<gz::msgs::CameraInfo>(caminfo_topic,
      MakeHandler<gz::msgs::CameraInfo>(kTagCameraInfo));

  std::cerr << "[bridge] subscribed. Listening on 0.0.0.0:" << port << "\n";
  std::cerr << "[bridge]   imu   -> " << imu_topic << "\n";
  std::cerr << "[bridge]   lidar -> " << lidar_topic << "\n";
  std::cerr << "[bridge]   image -> " << image_topic << "\n";
  std::cerr << "[bridge]   info  -> " << caminfo_topic << "\n";

  int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd < 0) {
    std::perror("socket");
    return 1;
  }
  int yes = 1;
  ::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port = htons(port);
  if (::bind(listen_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    std::perror("bind");
    return 1;
  }
  if (::listen(listen_fd, 1) < 0) {
    std::perror("listen");
    return 1;
  }

  std::signal(SIGINT,  HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  std::signal(SIGPIPE, SIG_IGN);  // Don't die on client hangup.

  while (!g_shutdown.load()) {
    int fd = AcceptOne(listen_fd);
    if (fd < 0) {
      if (g_shutdown.load()) break;
      if (errno == EINTR) continue;
      std::perror("accept");
      continue;
    }
    g_client_fd.store(fd);

    // Block on client fd readability until client hangs up or errors. The gz
    // subscription threads are independently pushing frames via PublishFrame.
    char throwaway[64];
    while (!g_shutdown.load()) {
      ssize_t n = ::recv(fd, throwaway, sizeof(throwaway), 0);
      if (n <= 0) break;  // hangup or error
    }

    // Detach and close; accept loop will pick up a new client.
    g_client_fd.store(-1);
    ::shutdown(fd, SHUT_RDWR);
    ::close(fd);
    std::cerr << "[bridge] client disconnected\n";
  }

  ::close(listen_fd);
  return 0;
}
