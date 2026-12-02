#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace diff_planner
{
struct LearnedConstraintRequest
{
  std::array<float, 64 * 10> trajectory{};
  std::array<std::uint8_t, 64> trajectory_mask{};
  std::array<float, 5 * 512 * 3> points{};
  std::array<std::uint8_t, 5 * 512> point_mask{};
  std::array<float, 5> history_age{};
  std::array<std::uint8_t, 5> history_mask{};
};

struct LearnedConstraintRoute
{
  bool guidance_planes_v5{false};
  bool route_guidance{false};
  std::array<float, 64 * 3> state_probability{};
  std::array<float, 64 * 8 * 3> direction{};
  std::array<float, 64 * 8 * 3> anchor{};
  std::array<float, 64 * 8> slot_logits{};
  float route_probability{0.0f};
  std::array<float, 8 * 3> guide{};
};

// DFO7 bundles an ordered list of independently decoded route proposals.
constexpr std::uint32_t kMaxLearnedRoutes = 3;
struct LearnedConstraintResponse : LearnedConstraintRoute
{
  std::vector<LearnedConstraintRoute> alternate_routes;
};

using InferenceClock = std::chrono::steady_clock;

inline bool waitForInferenceSocket(int fd, short events, InferenceClock::time_point deadline)
{
  for (;;)
  {
    int timeout_ms = -1;
    if (deadline != InferenceClock::time_point::max())
    {
      const auto remaining = deadline - InferenceClock::now();
      if (remaining <= InferenceClock::duration::zero())
        return false;
      const double rounded = std::ceil(std::chrono::duration<double, std::milli>(remaining).count());
      timeout_ms = rounded >= std::numeric_limits<int>::max()
          ? std::numeric_limits<int>::max() : static_cast<int>(rounded);
    }
    pollfd descriptor{fd, events, 0};
    const int result = ::poll(&descriptor, 1, timeout_ms);
    if (result < 0 && errno == EINTR)
      continue;
    return result > 0 && (descriptor.revents & events) && InferenceClock::now() < deadline;
  }
}

inline bool socketWriteAll(int fd, const void *data, std::size_t bytes,
                           InferenceClock::time_point deadline = InferenceClock::time_point::max())
{
  const char *cursor = static_cast<const char *>(data);
  while (bytes > 0)
  {
    if (InferenceClock::now() >= deadline)
      return false;
    const ssize_t count = ::send(fd, cursor, bytes, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (count < 0 && errno == EINTR)
      continue;
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) &&
        waitForInferenceSocket(fd, POLLOUT, deadline))
      continue;
    if (count <= 0)
      return false;
    cursor += count;
    bytes -= static_cast<std::size_t>(count);
  }
  return true;
}

inline bool socketReadAll(int fd, void *data, std::size_t bytes,
                          InferenceClock::time_point deadline = InferenceClock::time_point::max())
{
  char *cursor = static_cast<char *>(data);
  while (bytes > 0)
  {
    if (InferenceClock::now() >= deadline)
      return false;
    const ssize_t count = ::recv(fd, cursor, bytes, MSG_DONTWAIT);
    if (count < 0 && errno == EINTR)
      continue;
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) &&
        waitForInferenceSocket(fd, POLLIN, deadline))
      continue;
    if (count <= 0)
      return false;
    cursor += count;
    bytes -= static_cast<std::size_t>(count);
  }
  return true;
}

inline bool requestLearnedConstraints(const std::string &host, const int port,
                                      const LearnedConstraintRequest &request,
                                      LearnedConstraintResponse &response,
                                      const double timeout_seconds)
{
  if (!std::isfinite(timeout_seconds) || timeout_seconds <= 0.0 || timeout_seconds > 60.0 ||
      port <= 0 || port > 65535)
    return false;
  const auto deadline = InferenceClock::now() + std::chrono::duration_cast<InferenceClock::duration>(
      std::chrono::duration<double>(timeout_seconds));
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0)
    return false;
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<std::uint16_t>(port));
  const int original_flags = ::fcntl(fd, F_GETFL, 0);
  if (original_flags < 0 || ::fcntl(fd, F_SETFL, original_flags | O_NONBLOCK) < 0 ||
      ::inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1)
  {
    ::close(fd);
    return false;
  }
  int connect_status = ::connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address));
  if (connect_status < 0 && (errno == EINPROGRESS || errno == EINTR) &&
      waitForInferenceSocket(fd, POLLOUT, deadline))
  {
    int socket_error = 0;
    socklen_t error_size = sizeof(socket_error);
    connect_status = ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &error_size);
    if (socket_error != 0)
      connect_status = -1;
  }
  if (connect_status < 0)
  {
    ::close(fd);
    return false;
  }
  const char magic[] = {'D', 'F', 'N', '3'};
  const std::uint32_t dimensions[3] = {64, 5, 512};
  const bool sent = socketWriteAll(fd, magic, sizeof(magic), deadline) &&
                    socketWriteAll(fd, dimensions, sizeof(dimensions), deadline) &&
                    socketWriteAll(fd, request.trajectory.data(), sizeof(request.trajectory), deadline) &&
                    socketWriteAll(fd, request.trajectory_mask.data(), sizeof(request.trajectory_mask), deadline) &&
                    socketWriteAll(fd, request.points.data(), sizeof(request.points), deadline) &&
                    socketWriteAll(fd, request.point_mask.data(), sizeof(request.point_mask), deadline) &&
                    socketWriteAll(fd, request.history_age.data(), sizeof(request.history_age), deadline) &&
                    socketWriteAll(fd, request.history_mask.data(), sizeof(request.history_mask), deadline);
  char response_magic[4]{};
  std::uint32_t status = 1;
  const bool header_ok = sent && socketReadAll(fd, response_magic, sizeof(response_magic), deadline) &&
                         socketReadAll(fd, &status, sizeof(status), deadline);
  const bool multi_route = header_ok && std::memcmp(response_magic, "DFO7", 4) == 0;
  const bool guidance_v5 = header_ok && std::memcmp(response_magic, "DFO5", 4) == 0;
  const bool route_guidance = multi_route || (header_ok && std::memcmp(response_magic, "DFO6", 4) == 0);
  const bool known_contract = guidance_v5 || route_guidance || std::memcmp(response_magic, "DFO3", 4) == 0;
  std::uint32_t route_count = 1;
  bool payload_ok = header_ok && known_contract && status == 0;
  if (payload_ok && multi_route)
    payload_ok = socketReadAll(fd, &route_count, sizeof(route_count), deadline) &&
                 route_count >= 1 && route_count <= kMaxLearnedRoutes;
  const auto read_route = [&](LearnedConstraintRoute &route) {
    route.guidance_planes_v5 = guidance_v5;
    route.route_guidance = route_guidance;
    return socketReadAll(fd, route.state_probability.data(), sizeof(route.state_probability), deadline) &&
           socketReadAll(fd, route.direction.data(), sizeof(route.direction), deadline) &&
           socketReadAll(fd, route.anchor.data(), sizeof(route.anchor), deadline) &&
           socketReadAll(fd, route.slot_logits.data(), sizeof(route.slot_logits), deadline) &&
           (!route_guidance ||
            (socketReadAll(fd, &route.route_probability, sizeof(route.route_probability), deadline) &&
             socketReadAll(fd, route.guide.data(), sizeof(route.guide), deadline)));
  };
  response.alternate_routes.clear();
  if (payload_ok)
  {
    payload_ok = read_route(response);
    for (std::uint32_t index = 1; payload_ok && index < route_count; ++index)
    {
      response.alternate_routes.emplace_back();
      payload_ok = read_route(response.alternate_routes.back());
    }
  }
  ::close(fd);
  if (!payload_ok)
    return false;

  const auto valid_route = [](const LearnedConstraintRoute &route) {
    if (route.route_guidance)
    {
      if (!std::isfinite(route.route_probability) ||
          route.route_probability < 0.0f || route.route_probability > 1.0f)
        return false;
      for (float value : route.guide)
        if (!std::isfinite(value)) return false;
    }
    for (float value : route.state_probability)
      if (!std::isfinite(value)) return false;
    for (float value : route.direction)
      if (!std::isfinite(value)) return false;
    for (float value : route.anchor)
      if (!std::isfinite(value)) return false;
    for (float value : route.slot_logits)
      if (!std::isfinite(value)) return false;
    return true;
  };
  if (!valid_route(response))
    return false;
  for (const auto &route : response.alternate_routes)
    if (!valid_route(route)) return false;
  return true;
}
}  // namespace diff_planner
