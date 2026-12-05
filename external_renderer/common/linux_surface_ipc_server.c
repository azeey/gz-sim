#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "linux_surface_ipc_server.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

struct LinuxSwapchainServer {
    pthread_mutex_t mtx;
    pthread_t thread;
    bool running;
    int listen_fd;
    char service_name[256];

    uint32_t generation;
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;
    uint32_t tiling;
    uint32_t stride;
    uint32_t dedicated_allocation;
    uint64_t drm_modifier;
    int fds[GZ_LINUX_SWAPCHAIN_SLOTS];
    uint64_t allocation_sizes[GZ_LINUX_SWAPCHAIN_SLOTS];
    uint64_t memory_offsets[GZ_LINUX_SWAPCHAIN_SLOTS];
};

static bool send_exact(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, p + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        sent += (size_t)n;
    }
    return true;
}

static bool recv_exact(int fd, void *buf, size_t len) {
    uint8_t *p = (uint8_t *)buf;
    size_t got = 0;
    while (got < len) {
        ssize_t n = recv(fd, p + got, len - got, 0);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        got += (size_t)n;
    }
    return true;
}

static void handle_client(LinuxSwapchainServer *srv, int client_fd) {
    GzLinuxIpcRequest req;
    memset(&req, 0, sizeof(req));
    if (!recv_exact(client_fd, &req, sizeof(req))) {
        return;
    }
    if (req.magic != GZ_LINUX_IPC_MAGIC) {
        return;
    }

    if (req.msg_id == GZ_LINUX_MSG_PING_REQ) {
        GzLinuxIpcPingReply rep;
        memset(&rep, 0, sizeof(rep));
        rep.magic = GZ_LINUX_IPC_MAGIC;
        rep.msg_id = GZ_LINUX_MSG_PING_REP;
        pthread_mutex_lock(&srv->mtx);
        rep.generation = srv->generation;
        rep.status = 0;
        pthread_mutex_unlock(&srv->mtx);
        send_exact(client_fd, &rep, sizeof(rep));
        return;
    }

    if (req.msg_id == GZ_LINUX_MSG_FETCH_REQ) {
        GzLinuxIpcFetchReply rep;
        memset(&rep, 0, sizeof(rep));
        rep.magic = GZ_LINUX_IPC_MAGIC;
        rep.msg_id = GZ_LINUX_MSG_FETCH_REP;

        int send_fds[GZ_LINUX_SWAPCHAIN_SLOTS] = {-1, -1, -1};
        bool ready = false;

        pthread_mutex_lock(&srv->mtx);
        ready = (srv->generation > 0 &&
                 srv->fds[0] >= 0 && srv->fds[1] >= 0 && srv->fds[2] >= 0);
        if (ready) {
            rep.generation = srv->generation;
            rep.width = srv->width;
            rep.height = srv->height;
            rep.pixel_format = srv->pixel_format;
            rep.handle_type = GZ_LINUX_HANDLE_OPAQUE_FD;
            rep.tiling = srv->tiling;
            rep.stride = srv->stride;
            rep.dedicated_allocation = srv->dedicated_allocation;
            rep.drm_modifier = srv->drm_modifier;
            rep.status = 0;
            for (uint32_t i = 0; i < GZ_LINUX_SWAPCHAIN_SLOTS; ++i) {
                rep.allocation_sizes[i] = srv->allocation_sizes[i];
                rep.memory_offsets[i] = srv->memory_offsets[i];
                send_fds[i] = srv->fds[i];
            }
        } else {
            rep.status = 1;
        }
        pthread_mutex_unlock(&srv->mtx);

        if (!ready) {
            send_exact(client_fd, &rep, sizeof(rep));
            return;
        }

        struct iovec iov;
        iov.iov_base = &rep;
        iov.iov_len = sizeof(rep);

        union {
            char buf[CMSG_SPACE(sizeof(int) * GZ_LINUX_SWAPCHAIN_SLOTS)];
            struct cmsghdr align;
        } ctrl;
        memset(&ctrl, 0, sizeof(ctrl));

        struct msghdr msg;
        memset(&msg, 0, sizeof(msg));
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = ctrl.buf;
        msg.msg_controllen = sizeof(ctrl.buf);

        struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int) * GZ_LINUX_SWAPCHAIN_SLOTS);
        memcpy(CMSG_DATA(cmsg), send_fds, sizeof(int) * GZ_LINUX_SWAPCHAIN_SLOTS);

        while (sendmsg(client_fd, &msg, MSG_NOSIGNAL) < 0 && errno == EINTR) {}
    }
}

static void *server_loop(void *arg) {
    LinuxSwapchainServer *srv = (LinuxSwapchainServer *)arg;
    while (srv->running) {
        struct pollfd pfd;
        pfd.fd = srv->listen_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int rc = poll(&pfd, 1, 200);
        if (rc <= 0) {
            continue;
        }
        int client_fd = accept4(srv->listen_fd, NULL, NULL, SOCK_CLOEXEC);
        if (client_fd < 0) {
            if (errno == EINTR || errno == EAGAIN) continue;
            if (!srv->running) break;
            continue;
        }
        handle_client(srv, client_fd);
        close(client_fd);
    }
    return NULL;
}

LinuxSwapchainServer *linux_swapchain_server_start(const char *service_name) {
    if (!service_name || !service_name[0]) return NULL;
    LinuxSwapchainServer *srv = (LinuxSwapchainServer *)calloc(1, sizeof(LinuxSwapchainServer));
    if (!srv) return NULL;
    pthread_mutex_init(&srv->mtx, NULL);
    snprintf(srv->service_name, sizeof(srv->service_name), "%s", service_name);
    for (uint32_t i = 0; i < GZ_LINUX_SWAPCHAIN_SLOTS; ++i) {
        srv->fds[i] = -1;
    }

    struct sockaddr_un addr;
    socklen_t addr_len = 0;
    if (gz_linux_fill_sockaddr(srv->service_name, &addr, &addr_len) != 0) {
        pthread_mutex_destroy(&srv->mtx);
        free(srv);
        return NULL;
    }

    srv->listen_fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (srv->listen_fd < 0) {
        perror("[linux_surface_ipc] socket");
        pthread_mutex_destroy(&srv->mtx);
        free(srv);
        return NULL;
    }

    if (bind(srv->listen_fd, (const struct sockaddr *)&addr, addr_len) != 0) {
        fprintf(stderr, "[linux_surface_ipc] bind(@%s) failed: %s\n",
                srv->service_name, strerror(errno));
        close(srv->listen_fd);
        pthread_mutex_destroy(&srv->mtx);
        free(srv);
        return NULL;
    }

    if (listen(srv->listen_fd, 16) != 0) {
        perror("[linux_surface_ipc] listen");
        close(srv->listen_fd);
        pthread_mutex_destroy(&srv->mtx);
        free(srv);
        return NULL;
    }

    srv->running = true;
    pthread_create(&srv->thread, NULL, server_loop, srv);
    return srv;
}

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
    const uint64_t memory_offsets[GZ_LINUX_SWAPCHAIN_SLOTS]) {
    if (!srv || !fds || !allocation_sizes || !memory_offsets || width == 0 || height == 0) {
        return false;
    }

    int dup_fds[GZ_LINUX_SWAPCHAIN_SLOTS] = {-1, -1, -1};
    for (uint32_t i = 0; i < GZ_LINUX_SWAPCHAIN_SLOTS; ++i) {
        if (fds[i] < 0) {
            for (uint32_t j = 0; j < i; ++j) close(dup_fds[j]);
            return false;
        }
        dup_fds[i] = fcntl(fds[i], F_DUPFD_CLOEXEC, 0);
        if (dup_fds[i] < 0) {
            for (uint32_t j = 0; j < i; ++j) close(dup_fds[j]);
            return false;
        }
    }

    pthread_mutex_lock(&srv->mtx);
    for (uint32_t i = 0; i < GZ_LINUX_SWAPCHAIN_SLOTS; ++i) {
        if (srv->fds[i] >= 0) {
            close(srv->fds[i]);
        }
        srv->fds[i] = dup_fds[i];
        srv->allocation_sizes[i] = allocation_sizes[i];
        srv->memory_offsets[i] = memory_offsets[i];
    }
    srv->generation = generation;
    srv->width = width;
    srv->height = height;
    srv->pixel_format = pixel_format;
    srv->tiling = tiling;
    srv->stride = stride;
    srv->dedicated_allocation = dedicated_allocation;
    srv->drm_modifier = 0;
    pthread_mutex_unlock(&srv->mtx);
    return true;
}

void linux_swapchain_server_stop(LinuxSwapchainServer *srv) {
    if (!srv) return;
    srv->running = false;
    pthread_join(srv->thread, NULL);
    pthread_mutex_lock(&srv->mtx);
    for (uint32_t i = 0; i < GZ_LINUX_SWAPCHAIN_SLOTS; ++i) {
        if (srv->fds[i] >= 0) {
            close(srv->fds[i]);
            srv->fds[i] = -1;
        }
    }
    pthread_mutex_unlock(&srv->mtx);
    if (srv->listen_fd >= 0) {
        close(srv->listen_fd);
        srv->listen_fd = -1;
    }
    pthread_mutex_destroy(&srv->mtx);
    free(srv);
}
