#ifndef GZ_EXTERNAL_RENDERER_LINUX_IPC_PROTOCOL_H_
#define GZ_EXTERNAL_RENDERER_LINUX_IPC_PROTOCOL_H_

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GZ_LINUX_IPC_MAGIC 0x475A4C58u  /* "GZLX" */
#define GZ_LINUX_SWAPCHAIN_SLOTS 3u

#define GZ_LINUX_MSG_FETCH_REQ 0x475A0001u
#define GZ_LINUX_MSG_FETCH_REP 0x475A0002u
#define GZ_LINUX_MSG_PING_REQ 0x475A0003u
#define GZ_LINUX_MSG_PING_REP 0x475A0004u

enum GzLinuxHandleType
{
  GZ_LINUX_HANDLE_OPAQUE_FD = 1,
  GZ_LINUX_HANDLE_DMABUF_FD = 2,
};

enum GzLinuxImageTiling
{
  GZ_LINUX_TILING_LINEAR = 0,
  GZ_LINUX_TILING_OPTIMAL = 1,
};

typedef struct GzLinuxIpcRequest
{
  uint32_t magic;
  uint32_t msg_id;
  uint32_t requested_generation;
  uint32_t reserved;
} GzLinuxIpcRequest;

typedef struct GzLinuxIpcPingReply
{
  uint32_t magic;
  uint32_t msg_id;
  uint32_t generation;
  uint32_t status;  /* 0 = OK */
} GzLinuxIpcPingReply;

typedef struct GzLinuxIpcFetchReply
{
  uint32_t magic;
  uint32_t msg_id;
  uint32_t generation;
  uint32_t width;
  uint32_t height;
  uint32_t pixel_format;  /* DRM/FourCC or VkFormat tag (e.g. 'AB24' / RGBA8) */
  uint32_t handle_type;   /* GzLinuxHandleType */
  uint32_t tiling;        /* GzLinuxImageTiling */
  uint32_t stride;        /* Linear row pitch in bytes (0 if optimal) */
  uint32_t dedicated_allocation;
  uint32_t status;        /* 0 = OK */
  uint32_t reserved;
  uint64_t allocation_sizes[GZ_LINUX_SWAPCHAIN_SLOTS];
  uint64_t memory_offsets[GZ_LINUX_SWAPCHAIN_SLOTS];
  uint64_t drm_modifier;
} GzLinuxIpcFetchReply;

/* Fill an AF_UNIX abstract namespace sockaddr_un for service_name.
 * Abstract sockets have sun_path[0] == '\0' and auto-cleanup on process exit.
 */
static inline int gz_linux_fill_sockaddr(
    const char *service_name,
    struct sockaddr_un *addr,
    socklen_t *out_len)
{
  if (!service_name || !service_name[0] || !addr || !out_len)
  {
    return -1;
  }
  size_t name_len = strlen(service_name);
  if (name_len + 1 >= sizeof(addr->sun_path))
  {
    name_len = sizeof(addr->sun_path) - 2;
  }
  memset(addr, 0, sizeof(*addr));
  addr->sun_family = AF_UNIX;
  addr->sun_path[0] = '\0';
  memcpy(addr->sun_path + 1, service_name, name_len);
  *out_len = (socklen_t)(offsetof(struct sockaddr_un, sun_path) + 1 + name_len);
  return 0;
}

#ifdef __cplusplus
}
#endif

#endif  /* GZ_EXTERNAL_RENDERER_LINUX_IPC_PROTOCOL_H_ */
