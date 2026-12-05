#ifndef GZ_EXTERNAL_RENDERER_OGRE2_VULKAN_GL_SWAPCHAIN_HH_
#define GZ_EXTERNAL_RENDERER_OGRE2_VULKAN_GL_SWAPCHAIN_HH_

#ifdef __linux__

#include <vulkan/vulkan.h>

#include <array>
#include <cstdint>
#include <string>

#include "linux_surface_ipc_server.h"
#include "protocol.hh"

namespace gz::ext_render::ogre2
{

// Triple-buffered zero-copy GPU swapchain for an OpenGL-based external renderer (Ogre2) on Linux.
//
// Allocates 3 Vulkan device-local OPTIMAL VkImages with VK_KHR_external_memory_fd,
// exports their opaque POSIX FDs to ExternalRendererGui via the shared abstract AF_UNIX
// SCM_RIGHTS server (common/linux_surface_ipc_server.c), AND imports duplicates of those
// same 3 FDs into Ogre2's active OpenGL context via GL_EXT_memory_object_fd.
//
// Each rendered frame is transferred GPU-to-GPU from Ogre2's RenderTextureGLId() into the
// active swapchain slot using glBlitFramebuffer (zero CPU pixel readback).
class VulkanGlSwapchain
{
 public:
  VulkanGlSwapchain() = default;
  ~VulkanGlSwapchain();

  VulkanGlSwapchain(const VulkanGlSwapchain &) = delete;
  VulkanGlSwapchain &operator=(const VulkanGlSwapchain &) = delete;

  // Must be called AFTER Ogre2 has created and made current its OpenGL context.
  bool Init(const std::string &serviceName, uint32_t width, uint32_t height);

  // Resize swapchain (allocates new Vulkan images, re-imports into GL, bumps generation).
  bool Resize(uint32_t width, uint32_t height);

  // GPU-to-GPU blit from Ogre2's GL render texture into swapchain slot [0..2], followed by glFinish().
  bool BlitFromOgreTexture(uint32_t srcGlTex, uint32_t slot, uint32_t srcW, uint32_t srcH);

  // Read back a swapchain slot to disk as PNG (for SaveScreenshot / headless verification).
  bool SaveSlotPng(uint32_t slot, const std::string &path) const;

  void Shutdown();

  uint32_t Generation() const { return generation_; }
  uint32_t Width() const { return width_; }
  uint32_t Height() const { return height_; }
  bool IsInitialized() const { return initialized_; }

 private:
  struct Slot
  {
    VkImage vkImage = VK_NULL_HANDLE;
    VkDeviceMemory vkMemory = VK_NULL_HANDLE;
    VkDeviceSize allocSize = 0;
    int exportFd = -1;

    uint32_t glMemObj = 0;
    uint32_t glTex = 0;
    uint32_t glFbo = 0;
  };

  bool InitVulkan();
  bool LoadGlProcs();
  bool AllocateSlots(uint32_t width, uint32_t height);
  void DestroySlot(Slot &s);

  bool initialized_ = false;
  std::string serviceName_;
  LinuxSwapchainServer *ipcServer_ = nullptr;

  VkInstance vkInstance_ = VK_NULL_HANDLE;
  VkPhysicalDevice vkPhys_ = VK_NULL_HANDLE;
  VkDevice vkDevice_ = VK_NULL_HANDLE;
  PFN_vkGetMemoryFdKHR pfnGetMemoryFd_ = nullptr;

  uint32_t generation_ = 0;
  uint32_t width_ = 0;
  uint32_t height_ = 0;
  uint32_t readFbo_ = 0;
  std::array<Slot, kSwapchainSlots> slots_{};

  struct GlProcs;
  GlProcs *gl_ = nullptr;
};

}  // namespace gz::ext_render::ogre2

#endif  // __linux__
#endif  // GZ_EXTERNAL_RENDERER_OGRE2_VULKAN_GL_SWAPCHAIN_HH_
