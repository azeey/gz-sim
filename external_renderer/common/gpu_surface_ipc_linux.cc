#ifdef __linux__

#include "gpu_surface_ipc.hh"
#include "linux_ipc_protocol.h"

#include <cerrno>
#include <cstring>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

namespace gz::ext_render
{

namespace
{

bool SetSocketTimeouts(int fd, uint32_t timeout_ms)
{
  struct timeval tv{};
  tv.tv_sec = static_cast<time_t>(timeout_ms / 1000u);
  tv.tv_usec = static_cast<suseconds_t>((timeout_ms % 1000u) * 1000u);
  if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) != 0)
    return false;
  if (setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) != 0)
    return false;
  return true;
}

int ConnectAbstractUnix(const std::string &service_name, uint32_t timeout_ms)
{
  struct sockaddr_un addr{};
  socklen_t addr_len = 0;
  if (gz_linux_fill_sockaddr(service_name.c_str(), &addr, &addr_len) != 0)
    return -1;

  int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0)
    return -1;

  SetSocketTimeouts(fd, timeout_ms);
  if (connect(fd, reinterpret_cast<const struct sockaddr *>(&addr), addr_len) != 0)
  {
    close(fd);
    return -1;
  }
  return fd;
}

bool SendExact(int fd, const void *buf, size_t len)
{
  const uint8_t *p = static_cast<const uint8_t *>(buf);
  size_t sent = 0;
  while (sent < len)
  {
    ssize_t n = send(fd, p + sent, len - sent, MSG_NOSIGNAL);
    if (n < 0)
    {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) return false;
    sent += static_cast<size_t>(n);
  }
  return true;
}

bool RecvExact(int fd, void *buf, size_t len)
{
  uint8_t *p = static_cast<uint8_t *>(buf);
  size_t got = 0;
  while (got < len)
  {
    ssize_t n = recv(fd, p + got, len - got, 0);
    if (n < 0)
    {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) return false;
    got += static_cast<size_t>(n);
  }
  return true;
}

}  // namespace

bool IsExternalRendererAlive(const std::string &service_name)
{
  int fd = ConnectAbstractUnix(service_name, 250);
  if (fd < 0) return false;

  GzLinuxIpcRequest req{};
  req.magic = GZ_LINUX_IPC_MAGIC;
  req.msg_id = GZ_LINUX_MSG_PING_REQ;
  req.requested_generation = 0;

  bool alive = false;
  if (SendExact(fd, &req, sizeof(req)))
  {
    GzLinuxIpcPingReply rep{};
    if (RecvExact(fd, &rep, sizeof(rep)) &&
        rep.magic == GZ_LINUX_IPC_MAGIC &&
        rep.msg_id == GZ_LINUX_MSG_PING_REP &&
        rep.status == 0)
    {
      alive = true;
    }
  }
  close(fd);
  return alive;
}

bool FetchExternalSwapchain(
    const std::string &service_name,
    uint32_t requested_generation,
    ImportedSwapchainInfo &out_info,
    uint32_t timeout_ms)
{
  int sock = ConnectAbstractUnix(service_name, timeout_ms);
  if (sock < 0) return false;

  GzLinuxIpcRequest req{};
  req.magic = GZ_LINUX_IPC_MAGIC;
  req.msg_id = GZ_LINUX_MSG_FETCH_REQ;
  req.requested_generation = requested_generation;

  if (!SendExact(sock, &req, sizeof(req)))
  {
    close(sock);
    return false;
  }

  GzLinuxIpcFetchReply rep{};
  union {
    char buf[CMSG_SPACE(sizeof(int) * kSwapchainSlots)];
    struct cmsghdr align;
  } ctrl{};

  size_t got = 0;
  int received_fds[kSwapchainSlots] = {-1, -1, -1};
  int received_fd_count = 0;
  bool ok = true;

  while (got < sizeof(rep))
  {
    struct iovec iov{};
    iov.iov_base = reinterpret_cast<uint8_t *>(&rep) + got;
    iov.iov_len = sizeof(rep) - got;

    struct msghdr msg{};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = ctrl.buf;
    msg.msg_controllen = sizeof(ctrl.buf);

    ssize_t n = recvmsg(sock, &msg, MSG_CMSG_CLOEXEC);
    if (n < 0)
    {
      if (errno == EINTR) continue;
      ok = false;
      break;
    }
    if (n == 0)
    {
      ok = false;
      break;
    }
    got += static_cast<size_t>(n);

    for (struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr;
         cmsg = CMSG_NXTHDR(&msg, cmsg))
    {
      if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS)
      {
        const size_t data_bytes = cmsg->cmsg_len - CMSG_LEN(0);
        const size_t n_fds = data_bytes / sizeof(int);
        const int *fd_ptr = reinterpret_cast<const int *>(CMSG_DATA(cmsg));
        for (size_t i = 0; i < n_fds; ++i)
        {
          if (received_fd_count < static_cast<int>(kSwapchainSlots))
          {
            received_fds[received_fd_count++] = fd_ptr[i];
          }
          else if (fd_ptr[i] >= 0)
          {
            close(fd_ptr[i]);
          }
        }
      }
    }
  }
  close(sock);

  auto close_received = [&]() {
    for (int fd : received_fds)
    {
      if (fd >= 0) close(fd);
    }
  };

  if (!ok ||
      rep.magic != GZ_LINUX_IPC_MAGIC ||
      rep.msg_id != GZ_LINUX_MSG_FETCH_REP ||
      rep.status != 0 ||
      received_fd_count != static_cast<int>(kSwapchainSlots))
  {
    close_received();
    return false;
  }

  for (uint32_t i = 0; i < kSwapchainSlots; ++i)
  {
    if (received_fds[i] < 0)
    {
      close_received();
      return false;
    }
  }

  ImportedSwapchainInfo imported{};
  imported.generation = rep.generation;
  imported.width = rep.width;
  imported.height = rep.height;
  imported.pixel_format = rep.pixel_format;
  imported.handle_type = rep.handle_type;
  imported.tiling = rep.tiling;
  imported.stride = rep.stride;
  imported.dedicated_allocation = rep.dedicated_allocation;
  imported.drm_modifier = rep.drm_modifier;
  for (uint32_t i = 0; i < kSwapchainSlots; ++i)
  {
    imported.linux_fds[i] = received_fds[i];
    imported.native_handles[i] = reinterpret_cast<void *>(static_cast<intptr_t>(received_fds[i]));
    imported.allocation_sizes[i] = rep.allocation_sizes[i];
    imported.memory_offsets[i] = rep.memory_offsets[i];
  }

  ReleaseImportedSwapchain(out_info);
  out_info = imported;
  return true;
}

void ReleaseImportedSwapchain(ImportedSwapchainInfo &info)
{
  for (uint32_t i = 0; i < kSwapchainSlots; ++i)
  {
    if (info.linux_fds[i] >= 0)
    {
      close(info.linux_fds[i]);
      info.linux_fds[i] = -1;
    }
    info.native_handles[i] = nullptr;
    info.allocation_sizes[i] = 0;
    info.memory_offsets[i] = 0;
  }
  info.generation = 0;
  info.width = 0;
  info.height = 0;
  info.handle_type = 0;
  info.tiling = 0;
  info.stride = 0;
  info.dedicated_allocation = 1;
  info.drm_modifier = 0;
}

}  // namespace gz::ext_render

#endif  // __linux__
