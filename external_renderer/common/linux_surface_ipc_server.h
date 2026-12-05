#ifndef GZ_EXTERNAL_RENDERER_LINUX_SURFACE_IPC_SERVER_H_
#define GZ_EXTERNAL_RENDERER_LINUX_SURFACE_IPC_SERVER_H_

#include "linux_ipc_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct LinuxSwapchainServer LinuxSwapchainServer;

LinuxSwapchainServer *linux_swapchain_server_start(const char *service_name);

bool linux_swapchain_set_slots(
    LinuxSwapchainServer *srv,
    uint32_t generation,
    uint32_t width,
    uint32_t height,
    uint32_t pixel_format,
    uint32_t tiling,
    uint32_t stride,
    uint32_t dedicated_allocation,
    const int fds[GZ_LINUX_SWAPCHAIN_SLOTS],
    const uint64_t allocation_sizes[GZ_LINUX_SWAPCHAIN_SLOTS],
    const uint64_t memory_offsets[GZ_LINUX_SWAPCHAIN_SLOTS]);

void linux_swapchain_server_stop(LinuxSwapchainServer *srv);

#ifdef __cplusplus
}
#endif

#endif  // GZ_EXTERNAL_RENDERER_LINUX_SURFACE_IPC_SERVER_H_
