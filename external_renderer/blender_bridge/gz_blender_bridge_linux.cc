#ifdef __linux__

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <png.h>
#include <pthread.h>
#include <unistd.h>
#include <vulkan/vulkan.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "linux_ipc_protocol.h"
#include "linux_surface_ipc_server.h"
#include "protocol.hh"
#include "zenoh_transport.hh"

namespace
{

constexpr uint32_t kSlots = gz::ext_render::kSwapchainSlots;

struct BridgePacket
{
  std::vector<uint8_t> data;
  bool is_shm = false;
};

struct VkSlot
{
  VkImage image = VK_NULL_HANDLE;
  VkDeviceMemory memory = VK_NULL_HANDLE;
  void *mapped = nullptr;
  VkDeviceSize alloc_size = 0;
  VkDeviceSize layout_offset = 0;
  VkDeviceSize row_pitch = 0;
  int fd = -1;
};

struct GzBlenderBridge
{
  std::string session;
  std::string endpoint;
  std::string service_name;

  // Vulkan external-memory device for linear RGBA8 swapchain allocation
  VkInstance vk_instance = VK_NULL_HANDLE;
  VkPhysicalDevice vk_phys = VK_NULL_HANDLE;
  VkDevice vk_device = VK_NULL_HANDLE;
  PFN_vkGetMemoryFdKHR pfn_get_memory_fd = nullptr;

  // Shared abstract AF_UNIX SCM_RIGHTS swapchain server (common/linux_surface_ipc_server.c)
  pthread_mutex_t surf_mtx = PTHREAD_MUTEX_INITIALIZER;
  LinuxSwapchainServer *ipc_server = nullptr;

  uint32_t generation = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  VkSlot slots[kSlots]{};

  // Triple-buffer mailbox coordination
  std::atomic<uint32_t> qt_active_gen{0};
  std::atomic<uint32_t> qt_active_slot{kSlots};
  uint32_t last_ready_slot = kSlots;
  uint64_t frame_id = 0;

  // Zenoh 1.8 POSIX SHM session
  gz::ext_render::ZenohNode zenoh;
  std::shared_ptr<gz::ext_render::ZenohNode::Publisher> snapshot_pub;
  std::shared_ptr<gz::ext_render::ZenohNode::Publisher> frame_pub;
  std::shared_ptr<gz::ext_render::ZenohNode::Publisher> sensor_data_pub;
  gz::ext_render::PacketBuilder builder;
  gz::ext_render::PacketBuilder sensor_builder;

  // Thread-safe queues drained by Python
  std::mutex scene_mtx;
  std::deque<BridgePacket> scene_queue;
  std::vector<uint8_t> last_scene_buf;

  std::mutex input_mtx;
  std::deque<BridgePacket> input_queue;
  std::vector<uint8_t> last_input_buf;

  std::mutex sensor_trig_mtx;
  std::deque<BridgePacket> sensor_trig_queue;
  std::vector<uint8_t> last_sensor_trig_buf;

  // Reusable file read scratch buffer
  std::vector<uint8_t> tga_scratch;
};

void DestroyVkSlot(VkDevice dev, VkSlot &s)
{
  if (s.fd >= 0)
  {
    close(s.fd);
    s.fd = -1;
  }
  if (s.mapped && s.memory != VK_NULL_HANDLE && dev != VK_NULL_HANDLE)
  {
    vkUnmapMemory(dev, s.memory);
    s.mapped = nullptr;
  }
  if (s.image != VK_NULL_HANDLE && dev != VK_NULL_HANDLE)
  {
    vkDestroyImage(dev, s.image, nullptr);
    s.image = VK_NULL_HANDLE;
  }
  if (s.memory != VK_NULL_HANDLE && dev != VK_NULL_HANDLE)
  {
    vkFreeMemory(dev, s.memory, nullptr);
    s.memory = VK_NULL_HANDLE;
  }
  s.alloc_size = 0;
  s.layout_offset = 0;
  s.row_pitch = 0;
}

bool HasExtension(const std::vector<VkExtensionProperties> &exts, const char *name)
{
  for (const auto &e : exts)
  {
    if (std::strcmp(e.extensionName, name) == 0) return true;
  }
  return false;
}

bool InitVulkanDevice(GzBlenderBridge *b)
{
  VkApplicationInfo appInfo{};
  appInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
  appInfo.pApplicationName = "gz_blender_bridge";
  appInfo.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
  appInfo.pEngineName = "gz_external_renderer";
  appInfo.engineVersion = VK_MAKE_VERSION(1, 0, 0);
  appInfo.apiVersion = VK_API_VERSION_1_1;

  VkInstanceCreateInfo instInfo{};
  instInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  instInfo.pApplicationInfo = &appInfo;

  if (vkCreateInstance(&instInfo, nullptr, &b->vk_instance) != VK_SUCCESS)
  {
    std::cerr << "[gz_blender_bridge] vkCreateInstance failed" << std::endl;
    return false;
  }

  uint32_t devCount = 0;
  vkEnumeratePhysicalDevices(b->vk_instance, &devCount, nullptr);
  if (devCount == 0)
  {
    std::cerr << "[gz_blender_bridge] No Vulkan physical devices found" << std::endl;
    return false;
  }
  std::vector<VkPhysicalDevice> physDevs(devCount);
  vkEnumeratePhysicalDevices(b->vk_instance, &devCount, physDevs.data());

  // Prefer hardware GPU (discrete > integrated > virtual > other > CPU/llvmpipe)
  auto scoreDevice = [](VkPhysicalDeviceType t) -> int {
    switch (t)
    {
      case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU: return 5;
      case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU: return 4;
      case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU: return 3;
      case VK_PHYSICAL_DEVICE_TYPE_OTHER: return 2;
      case VK_PHYSICAL_DEVICE_TYPE_CPU: return 1;
      default: return 0;
    }
  };

  int bestScore = -1;
  uint32_t bestQueueFamily = 0;
  for (VkPhysicalDevice pd : physDevs)
  {
    uint32_t extCount = 0;
    vkEnumerateDeviceExtensionProperties(pd, nullptr, &extCount, nullptr);
    std::vector<VkExtensionProperties> exts(extCount);
    vkEnumerateDeviceExtensionProperties(pd, nullptr, &extCount, exts.data());
    if (!HasExtension(exts, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME)) continue;

    // Verify LINEAR R8G8B8A8_UNORM supports SAMPLED_IMAGE
    VkFormatProperties fp{};
    vkGetPhysicalDeviceFormatProperties(pd, VK_FORMAT_R8G8B8A8_UNORM, &fp);
    if ((fp.linearTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT) == 0) continue;

    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(pd, &props);
    int sc = scoreDevice(props.deviceType);
    if (sc > bestScore)
    {
      uint32_t qfCount = 0;
      vkGetPhysicalDeviceQueueFamilyProperties(pd, &qfCount, nullptr);
      if (qfCount == 0) continue;
      bestScore = sc;
      b->vk_phys = pd;
      bestQueueFamily = 0;
    }
  }

  if (b->vk_phys == VK_NULL_HANDLE)
  {
    std::cerr << "[gz_blender_bridge] No Vulkan device supports VK_KHR_external_memory_fd"
              << std::endl;
    return false;
  }

  float qPrio = 1.0f;
  VkDeviceQueueCreateInfo qInfo{};
  qInfo.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
  qInfo.queueFamilyIndex = bestQueueFamily;
  qInfo.queueCount = 1;
  qInfo.pQueuePriorities = &qPrio;

  const char *devExts[] = {
      VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
  };
  VkDeviceCreateInfo devInfo{};
  devInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
  devInfo.queueCreateInfoCount = 1;
  devInfo.pQueueCreateInfos = &qInfo;
  devInfo.enabledExtensionCount = 1;
  devInfo.ppEnabledExtensionNames = devExts;

  if (vkCreateDevice(b->vk_phys, &devInfo, nullptr, &b->vk_device) != VK_SUCCESS)
  {
    std::cerr << "[gz_blender_bridge] vkCreateDevice failed" << std::endl;
    return false;
  }

  b->pfn_get_memory_fd = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
      vkGetDeviceProcAddr(b->vk_device, "vkGetMemoryFdKHR"));
  if (!b->pfn_get_memory_fd)
  {
    std::cerr << "[gz_blender_bridge] Failed to resolve vkGetMemoryFdKHR" << std::endl;
    return false;
  }

  return true;
}

bool AllocateSwapchain(GzBlenderBridge *b, uint32_t width, uint32_t height)
{
  if (!b || b->vk_device == VK_NULL_HANDLE || width == 0 || height == 0) return false;

  VkPhysicalDeviceMemoryProperties memProps{};
  vkGetPhysicalDeviceMemoryProperties(b->vk_phys, &memProps);

  VkSlot newSlots[kSlots]{};
  auto cleanupNew = [&]() {
    for (uint32_t i = 0; i < kSlots; ++i)
    {
      DestroyVkSlot(b->vk_device, newSlots[i]);
    }
  };

  for (uint32_t i = 0; i < kSlots; ++i)
  {
    VkExternalMemoryImageCreateInfo extImgInfo{};
    extImgInfo.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
    extImgInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

    VkImageCreateInfo imgInfo{};
    imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    imgInfo.pNext = &extImgInfo;
    imgInfo.imageType = VK_IMAGE_TYPE_2D;
    imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
    imgInfo.extent = {width, height, 1};
    imgInfo.mipLevels = 1;
    imgInfo.arrayLayers = 1;
    imgInfo.samples = VK_SAMPLE_COUNT_1_BIT;
    imgInfo.tiling = VK_IMAGE_TILING_LINEAR;
    imgInfo.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    imgInfo.initialLayout = VK_IMAGE_LAYOUT_PREINITIALIZED;

    if (vkCreateImage(b->vk_device, &imgInfo, nullptr, &newSlots[i].image) != VK_SUCCESS)
    {
      cleanupNew();
      return false;
    }

    VkMemoryRequirements memReqs{};
    vkGetImageMemoryRequirements(b->vk_device, newSlots[i].image, &memReqs);
    newSlots[i].alloc_size = memReqs.size;

    const VkMemoryPropertyFlags desired =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    const VkMemoryPropertyFlags preferred = desired | VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;

    uint32_t memTypeIdx = UINT32_MAX;
    for (uint32_t m = 0; m < memProps.memoryTypeCount; ++m)
    {
      if ((memReqs.memoryTypeBits & (1u << m)) &&
          (memProps.memoryTypes[m].propertyFlags & preferred) == preferred)
      {
        memTypeIdx = m;
        break;
      }
    }
    if (memTypeIdx == UINT32_MAX)
    {
      for (uint32_t m = 0; m < memProps.memoryTypeCount; ++m)
      {
        if ((memReqs.memoryTypeBits & (1u << m)) &&
            (memProps.memoryTypes[m].propertyFlags & desired) == desired)
        {
          memTypeIdx = m;
          break;
        }
      }
    }
    if (memTypeIdx == UINT32_MAX)
    {
      std::cerr << "[gz_blender_bridge] No host-visible Vulkan memory type for linear image"
                << std::endl;
      cleanupNew();
      return false;
    }

    VkMemoryDedicatedAllocateInfo dedicatedInfo{};
    dedicatedInfo.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicatedInfo.image = newSlots[i].image;

    VkExportMemoryAllocateInfo exportInfo{};
    exportInfo.sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO;
    exportInfo.pNext = &dedicatedInfo;
    exportInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

    VkMemoryAllocateInfo allocInfo{};
    allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    allocInfo.pNext = &exportInfo;
    allocInfo.allocationSize = memReqs.size;
    allocInfo.memoryTypeIndex = memTypeIdx;

    if (vkAllocateMemory(b->vk_device, &allocInfo, nullptr, &newSlots[i].memory) != VK_SUCCESS)
    {
      cleanupNew();
      return false;
    }

    if (vkBindImageMemory(b->vk_device, newSlots[i].image, newSlots[i].memory, 0) != VK_SUCCESS)
    {
      cleanupNew();
      return false;
    }

    VkImageSubresource subres{};
    subres.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    subres.mipLevel = 0;
    subres.arrayLayer = 0;
    VkSubresourceLayout subLayout{};
    vkGetImageSubresourceLayout(b->vk_device, newSlots[i].image, &subres, &subLayout);
    newSlots[i].layout_offset = subLayout.offset;
    newSlots[i].row_pitch = subLayout.rowPitch;

    if (vkMapMemory(b->vk_device, newSlots[i].memory, 0, memReqs.size, 0, &newSlots[i].mapped) !=
        VK_SUCCESS)
    {
      cleanupNew();
      return false;
    }

    VkMemoryGetFdInfoKHR fdInfo{};
    fdInfo.sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR;
    fdInfo.memory = newSlots[i].memory;
    fdInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
    if (b->pfn_get_memory_fd(b->vk_device, &fdInfo, &newSlots[i].fd) != VK_SUCCESS ||
        newSlots[i].fd < 0)
    {
      cleanupNew();
      return false;
    }

    // Initialize to dark opaque slate RGBA=(0x1A, 0x1D, 0x24, 0xFF)
    uint8_t *base = static_cast<uint8_t *>(newSlots[i].mapped) + newSlots[i].layout_offset;
    const uint32_t fillPixel = 0xFF241D1Au;  // little-endian bytes: 1A, 1D, 24, FF
    for (uint32_t y = 0; y < height; ++y)
    {
      uint32_t *row =
          reinterpret_cast<uint32_t *>(base + static_cast<size_t>(y) * newSlots[i].row_pitch);
      std::fill_n(row, width, fillPixel);
    }
  }

  VkSlot oldSlots[kSlots]{};
  int newFds[kSlots] = {newSlots[0].fd, newSlots[1].fd, newSlots[2].fd};
  uint64_t newSizes[kSlots] = {newSlots[0].alloc_size, newSlots[1].alloc_size, newSlots[2].alloc_size};
  uint64_t newOffsets[kSlots] = {
      newSlots[0].layout_offset, newSlots[1].layout_offset, newSlots[2].layout_offset};
  uint32_t newGen = 0;

  pthread_mutex_lock(&b->surf_mtx);
  for (uint32_t i = 0; i < kSlots; ++i)
  {
    oldSlots[i] = b->slots[i];
    b->slots[i] = newSlots[i];
  }
  b->width = width;
  b->height = height;
  b->generation += 1;
  newGen = b->generation;
  b->last_ready_slot = kSlots;
  pthread_mutex_unlock(&b->surf_mtx);

  if (b->ipc_server)
  {
    linux_swapchain_set_slots(
        b->ipc_server,
        newGen,
        width,
        height,
        0x34324152u,  // RGBA8
        GZ_LINUX_TILING_LINEAR,
        static_cast<uint32_t>(newSlots[0].row_pitch),
        1u,
        newFds,
        newSizes,
        newOffsets);
  }

  for (uint32_t i = 0; i < kSlots; ++i)
  {
    DestroyVkSlot(b->vk_device, oldSlots[i]);
  }
  return true;
}

uint32_t PickNextSlot(GzBlenderBridge *b)
{
  const uint32_t qtGen = b->qt_active_gen.load(std::memory_order_acquire);
  const uint32_t qtSlot =
      (qtGen == b->generation) ? b->qt_active_slot.load(std::memory_order_acquire) : kSlots;
  for (uint32_t s = 0; s < kSlots; ++s)
  {
    if (s != qtSlot && s != b->last_ready_slot)
    {
      return s;
    }
  }
  return (b->last_ready_slot + 1) % kSlots;
}

// Fast bilinear upscale or exact-size blit of TGA BGRA8/BGR8 pixels into RGBA8 mapped Vulkan memory.
void BlitBgraToRgbaSlot(uint8_t *dstBase,
                        size_t dstStride,
                        uint32_t dstW,
                        uint32_t dstH,
                        const uint8_t *srcPixels,
                        uint32_t srcW,
                        uint32_t srcH,
                        uint32_t srcBppBytes,
                        bool srcTopDown)
{
  const size_t srcRowBytes = static_cast<size_t>(srcW) * srcBppBytes;

  if (srcW == dstW && srcH == dstH && srcBppBytes == 4)
  {
    for (uint32_t y = 0; y < dstH; ++y)
    {
      const uint32_t sy = srcTopDown ? y : (srcH - 1 - y);
      const uint8_t *srcRow = srcPixels + static_cast<size_t>(sy) * srcRowBytes;
      uint8_t *dstRow = dstBase + static_cast<size_t>(y) * dstStride;
      for (uint32_t x = 0; x < dstW; ++x)
      {
        const uint8_t *s = srcRow + static_cast<size_t>(x) * 4;
        uint8_t *d = dstRow + static_cast<size_t>(x) * 4;
        d[0] = s[2];  // R <- B
        d[1] = s[1];  // G <- G
        d[2] = s[0];  // B <- R
        d[3] = 255;   // Opaque alpha for Qt compositing
      }
    }
  }
  else
  {
    const float scaleX =
        (dstW > 1) ? static_cast<float>(srcW - 1) / static_cast<float>(dstW - 1) : 0.0f;
    const float scaleY =
        (dstH > 1) ? static_cast<float>(srcH - 1) / static_cast<float>(dstH - 1) : 0.0f;

    std::vector<uint32_t> x0Arr(dstW), x1Arr(dstW), wxArr(dstW);
    for (uint32_t x = 0; x < dstW; ++x)
    {
      const float fx = static_cast<float>(x) * scaleX;
      const uint32_t x0 = std::min(static_cast<uint32_t>(fx), srcW - 1);
      const uint32_t x1 = std::min(x0 + 1, srcW - 1);
      x0Arr[x] = x0 * srcBppBytes;
      x1Arr[x] = x1 * srcBppBytes;
      wxArr[x] = static_cast<uint32_t>((fx - static_cast<float>(x0)) * 256.0f + 0.5f);
    }

    for (uint32_t y = 0; y < dstH; ++y)
    {
      const float fy = static_cast<float>(y) * scaleY;
      const uint32_t y0Raw = std::min(static_cast<uint32_t>(fy), srcH - 1);
      const uint32_t y1Raw = std::min(y0Raw + 1, srcH - 1);
      const uint32_t wy = static_cast<uint32_t>((fy - static_cast<float>(y0Raw)) * 256.0f + 0.5f);
      const uint32_t wyInv = 256u - wy;

      const uint32_t sy0 = srcTopDown ? y0Raw : (srcH - 1 - y0Raw);
      const uint32_t sy1 = srcTopDown ? y1Raw : (srcH - 1 - y1Raw);
      const uint8_t *row0 = srcPixels + static_cast<size_t>(sy0) * srcRowBytes;
      const uint8_t *row1 = srcPixels + static_cast<size_t>(sy1) * srcRowBytes;
      uint8_t *dstRow = dstBase + static_cast<size_t>(y) * dstStride;

      for (uint32_t x = 0; x < dstW; ++x)
      {
        const uint32_t o0 = x0Arr[x];
        const uint32_t o1 = x1Arr[x];
        const uint32_t wx = wxArr[x];
        const uint32_t wxInv = 256u - wx;

        const uint32_t w00 = wxInv * wyInv;
        const uint32_t w10 = wx * wyInv;
        const uint32_t w01 = wxInv * wy;
        const uint32_t w11 = wx * wy;

        const uint8_t *p00 = row0 + o0;
        const uint8_t *p10 = row0 + o1;
        const uint8_t *p01 = row1 + o0;
        const uint8_t *p11 = row1 + o1;

        uint8_t *d = dstRow + static_cast<size_t>(x) * 4;
        d[0] = static_cast<uint8_t>((p00[2] * w00 + p10[2] * w10 + p01[2] * w01 + p11[2] * w11) >> 16);
        d[1] = static_cast<uint8_t>((p00[1] * w00 + p10[1] * w10 + p01[1] * w01 + p11[1] * w11) >> 16);
        d[2] = static_cast<uint8_t>((p00[0] * w00 + p10[0] * w10 + p01[0] * w01 + p11[0] * w11) >> 16);
        d[3] = 255;
      }
    }
  }
}

void PublishFrameReady(GzBlenderBridge *b,
                       uint32_t slot,
                       float render_ms,
                       float fps,
                       uint32_t entity_count,
                       uint32_t quality_flags,
                       uint8_t refining,
                       uint16_t sample_count)
{
  b->last_ready_slot = slot;
  b->frame_id += 1;

  if (!b->frame_pub) return;

  gz::ext_render::FrameReadyWire fw{};
  fw.generation = b->generation;
  fw.slot = slot;
  fw.width = b->width;
  fw.height = b->height;
  fw.frame_id = b->frame_id;
  fw.render_ms = render_ms;
  fw.fps = fps;
  fw.entity_count = entity_count;
  fw.quality_flags = quality_flags;
  fw.backend = static_cast<uint8_t>(gz::ext_render::RendererBackend::Blender);
  fw.refining = refining;
  fw.sample_count = sample_count;

  b->builder.Reset(gz::ext_render::MsgType::FrameReady, 1);
  b->builder.AppendPod(fw);
  b->frame_pub->Publish(b->builder.Finish(), false);
}

bool WritePngRgba(const char *path, const uint8_t *base, uint32_t w, uint32_t h, size_t stride)
{
  FILE *fp = std::fopen(path, "wb");
  if (!fp) return false;

  png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
  if (!png)
  {
    std::fclose(fp);
    return false;
  }
  png_infop info = png_create_info_struct(png);
  if (!info)
  {
    png_destroy_write_struct(&png, nullptr);
    std::fclose(fp);
    return false;
  }
  if (setjmp(png_jmpbuf(png)))
  {
    png_destroy_write_struct(&png, &info);
    std::fclose(fp);
    return false;
  }

  png_init_io(png, fp);
  png_set_IHDR(png, info, w, h, 8, PNG_COLOR_TYPE_RGBA, PNG_INTERLACE_NONE,
               PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
  png_write_info(png, info);

  std::vector<png_bytep> rows(h);
  for (uint32_t y = 0; y < h; ++y)
  {
    rows[y] = const_cast<png_bytep>(base + static_cast<size_t>(y) * stride);
  }
  png_write_image(png, rows.data());
  png_write_end(png, nullptr);
  png_destroy_write_struct(&png, &info);
  std::fclose(fp);
  return true;
}

}  // namespace

extern "C" {

GzBlenderBridge *gz_blender_bridge_create(const char *session,
                                          const char *endpoint,
                                          uint32_t width,
                                          uint32_t height)
{
  auto b = std::make_unique<GzBlenderBridge>();
  b->session = (session && session[0]) ? session : "default";
  b->endpoint = (endpoint && endpoint[0]) ? endpoint : "tcp/127.0.0.1:17447";
  b->service_name = "org.gazebosim.ext_renderer." + b->session;

  if (!InitVulkanDevice(b.get()))
  {
    if (b->vk_device != VK_NULL_HANDLE) vkDestroyDevice(b->vk_device, nullptr);
    if (b->vk_instance != VK_NULL_HANDLE) vkDestroyInstance(b->vk_instance, nullptr);
    return nullptr;
  }

  b->ipc_server = linux_swapchain_server_start(b->service_name.c_str());
  if (!b->ipc_server)
  {
    std::cerr << "[gz_blender_bridge] Shared Linux IPC server start failed for @"
              << b->service_name << std::endl;
    vkDestroyDevice(b->vk_device, nullptr);
    vkDestroyInstance(b->vk_instance, nullptr);
    return nullptr;
  }

  if (!AllocateSwapchain(b.get(), std::max(width, 64u), std::max(height, 64u)))
  {
    std::cerr << "[gz_blender_bridge] Initial Vulkan external-memory swapchain allocation failed"
              << std::endl;
    linux_swapchain_server_stop(b->ipc_server);
    b->ipc_server = nullptr;
    vkDestroyDevice(b->vk_device, nullptr);
    vkDestroyInstance(b->vk_instance, nullptr);
    return nullptr;
  }

  if (!b->zenoh.Open(b->endpoint, true, 64 * 1024 * 1024))
  {
    std::cerr << "[gz_blender_bridge] Zenoh open failed on " << b->endpoint << std::endl;
    linux_swapchain_server_stop(b->ipc_server);
    b->ipc_server = nullptr;
    for (uint32_t i = 0; i < kSlots; ++i) DestroyVkSlot(b->vk_device, b->slots[i]);
    vkDestroyDevice(b->vk_device, nullptr);
    vkDestroyInstance(b->vk_instance, nullptr);
    return nullptr;
  }

  const std::string prefix = "gz_ext/" + b->session;
  b->snapshot_pub = b->zenoh.DeclarePublisher(prefix + "/scene/snapshot_req");
  b->frame_pub = b->zenoh.DeclarePublisher(prefix + "/gui/frame_ready");
  b->sensor_data_pub = b->zenoh.DeclarePublisher(prefix + "/sensor/data");

  GzBlenderBridge *raw = b.get();
  b->zenoh.DeclareSubscriber(
      prefix + "/scene/events",
      [raw](const uint8_t *data, size_t len, bool is_shm) {
        BridgePacket pkt;
        pkt.data.assign(data, data + len);
        pkt.is_shm = is_shm;
        std::lock_guard<std::mutex> lk(raw->scene_mtx);
        raw->scene_queue.push_back(std::move(pkt));
      });

  b->zenoh.DeclareSubscriber(
      prefix + "/sensor/trigger",
      [raw](const uint8_t *data, size_t len, bool is_shm) {
        BridgePacket pkt;
        pkt.data.assign(data, data + len);
        pkt.is_shm = is_shm;
        std::lock_guard<std::mutex> lk(raw->sensor_trig_mtx);
        raw->sensor_trig_queue.push_back(std::move(pkt));
      });

  b->zenoh.DeclareSubscriber(
      prefix + "/gui/input",
      [raw](const uint8_t *data, size_t len, bool is_shm) {
        BridgePacket pkt;
        pkt.data.assign(data, data + len);
        pkt.is_shm = is_shm;
        std::lock_guard<std::mutex> lk(raw->input_mtx);
        raw->input_queue.push_back(std::move(pkt));
      });

  b->zenoh.DeclareSubscriber(
      prefix + "/gui/slot_acquired",
      [raw](const uint8_t *data, size_t len, bool /*is_shm*/) {
        if (len < sizeof(gz::ext_render::MsgHeader) + sizeof(gz::ext_render::SlotAcquiredWire))
          return;
        gz::ext_render::MsgHeader hdr{};
        std::memcpy(&hdr, data, sizeof(hdr));
        if (hdr.magic != gz::ext_render::kProtocolMagic ||
            hdr.msg_type != static_cast<uint16_t>(gz::ext_render::MsgType::SlotAcquired))
          return;
        gz::ext_render::SlotAcquiredWire wire{};
        std::memcpy(&wire, data + sizeof(hdr), sizeof(wire));
        raw->qt_active_gen.store(wire.generation, std::memory_order_release);
        raw->qt_active_slot.store(wire.active_slot, std::memory_order_release);
      });

  std::cerr << "[gz_blender_bridge] Ready: service='@" << b->service_name
            << "' zenoh='" << b->endpoint << "' swapchain="
            << b->width << "x" << b->height << " (gen=" << b->generation << ")" << std::endl;

  return b.release();
}

void gz_blender_bridge_destroy(GzBlenderBridge *b)
{
  if (!b) return;
  b->zenoh.Close();
  if (b->ipc_server)
  {
    linux_swapchain_server_stop(b->ipc_server);
    b->ipc_server = nullptr;
  }
  pthread_mutex_lock(&b->surf_mtx);
  for (uint32_t i = 0; i < kSlots; ++i)
  {
    DestroyVkSlot(b->vk_device, b->slots[i]);
  }
  pthread_mutex_unlock(&b->surf_mtx);
  if (b->vk_device != VK_NULL_HANDLE)
  {
    vkDestroyDevice(b->vk_device, nullptr);
    b->vk_device = VK_NULL_HANDLE;
  }
  if (b->vk_instance != VK_NULL_HANDLE)
  {
    vkDestroyInstance(b->vk_instance, nullptr);
    b->vk_instance = VK_NULL_HANDLE;
  }
  pthread_mutex_destroy(&b->surf_mtx);
  delete b;
}

bool gz_blender_bridge_resize(GzBlenderBridge *b, uint32_t width, uint32_t height)
{
  if (!b) return false;
  width = std::clamp(width, 64u, 3840u);
  height = std::clamp(height, 64u, 2160u);
  if (width == b->width && height == b->height) return true;
  bool ok = AllocateSwapchain(b, width, height);
  if (ok)
  {
    std::cerr << "[gz_blender_bridge] Resized triple-buffered Vulkan external-memory swapchain to "
              << width << "x" << height << " (gen=" << b->generation << ")" << std::endl;
  }
  return ok;
}

uint32_t gz_blender_bridge_width(GzBlenderBridge *b) { return b ? b->width : 0; }
uint32_t gz_blender_bridge_height(GzBlenderBridge *b) { return b ? b->height : 0; }

bool gz_blender_bridge_request_snapshot(GzBlenderBridge *b, uint64_t client_id)
{
  if (!b || !b->snapshot_pub) return false;
  gz::ext_render::SnapshotRequestWire req{client_id};
  b->builder.Reset(gz::ext_render::MsgType::SnapshotRequest, 1);
  b->builder.AppendPod(req);
  return b->snapshot_pub->Publish(b->builder.Finish(), false);
}

bool gz_blender_bridge_pop_scene(GzBlenderBridge *b,
                                 const uint8_t **out_data,
                                 uint32_t *out_len,
                                 uint8_t *out_is_shm)
{
  if (!b || !out_data || !out_len) return false;
  std::lock_guard<std::mutex> lk(b->scene_mtx);
  if (b->scene_queue.empty()) return false;
  BridgePacket pkt = std::move(b->scene_queue.front());
  b->scene_queue.pop_front();
  b->last_scene_buf = std::move(pkt.data);
  *out_data = b->last_scene_buf.data();
  *out_len = static_cast<uint32_t>(b->last_scene_buf.size());
  if (out_is_shm) *out_is_shm = pkt.is_shm ? 1 : 0;
  return true;
}

bool gz_blender_bridge_pop_input(GzBlenderBridge *b,
                                 const uint8_t **out_data,
                                 uint32_t *out_len)
{
  if (!b || !out_data || !out_len) return false;
  std::lock_guard<std::mutex> lk(b->input_mtx);
  if (b->input_queue.empty()) return false;
  BridgePacket pkt = std::move(b->input_queue.front());
  b->input_queue.pop_front();
  b->last_input_buf = std::move(pkt.data);
  *out_data = b->last_input_buf.data();
  *out_len = static_cast<uint32_t>(b->last_input_buf.size());
  return true;
}

bool gz_blender_bridge_pop_sensor_trigger(GzBlenderBridge *b,
                                          const uint8_t **out_data,
                                          uint32_t *out_len)
{
  if (!b || !out_data || !out_len) return false;
  std::lock_guard<std::mutex> lk(b->sensor_trig_mtx);
  if (b->sensor_trig_queue.empty()) return false;
  BridgePacket pkt = std::move(b->sensor_trig_queue.front());
  b->sensor_trig_queue.pop_front();
  b->last_sensor_trig_buf = std::move(pkt.data);
  *out_data = b->last_sensor_trig_buf.data();
  *out_len = static_cast<uint32_t>(b->last_sensor_trig_buf.size());
  return true;
}

bool gz_blender_bridge_publish_sensor_data(GzBlenderBridge *b,
                                           uint64_t entity_id,
                                           uint64_t seq,
                                           double sim_time,
                                           uint8_t kind,
                                           uint32_t width,
                                           uint32_t height,
                                           float render_ms,
                                           const uint8_t *rgb_ptr,
                                           uint32_t rgb_bytes,
                                           const uint8_t *depth_ptr,
                                           uint32_t depth_bytes,
                                           const uint8_t *intensity_ptr,
                                           uint32_t intensity_bytes)
{
  if (!b || !b->sensor_data_pub) return false;
  gz::ext_render::SensorDataWire hdr{};
  hdr.entity_id = entity_id;
  hdr.seq = seq;
  hdr.sim_time = sim_time;
  hdr.kind = kind;
  hdr.has_rgb = (rgb_ptr && rgb_bytes > 0) ? 1 : 0;
  hdr.has_depth = (depth_ptr && depth_bytes > 0) ? 1 : 0;
  hdr.has_intensity = (intensity_ptr && intensity_bytes > 0) ? 1 : 0;
  hdr.width = width;
  hdr.height = height;
  hdr.render_ms = render_ms;
  hdr.rgb_bytes = hdr.has_rgb ? rgb_bytes : 0;
  hdr.depth_bytes = hdr.has_depth ? depth_bytes : 0;
  hdr.intensity_bytes = hdr.has_intensity ? intensity_bytes : 0;

  b->sensor_builder.Reset(gz::ext_render::MsgType::SensorData, 1);
  b->sensor_builder.AppendPod(hdr);
  if (hdr.has_rgb) b->sensor_builder.AppendBytes(rgb_ptr, rgb_bytes);
  if (hdr.has_depth) b->sensor_builder.AppendBytes(depth_ptr, depth_bytes);
  if (hdr.has_intensity) b->sensor_builder.AppendBytes(intensity_ptr, intensity_bytes);
  return b->sensor_data_pub->Publish(b->sensor_builder.Finish(), true);
}

bool gz_blender_bridge_has_pending(GzBlenderBridge *b)
{
  if (!b) return false;
  {
    std::lock_guard<std::mutex> lk(b->input_mtx);
    if (!b->input_queue.empty()) return true;
  }
  {
    std::lock_guard<std::mutex> lk(b->scene_mtx);
    if (!b->scene_queue.empty()) return true;
  }
  {
    std::lock_guard<std::mutex> lk(b->sensor_trig_mtx);
    if (!b->sensor_trig_queue.empty()) return true;
  }
  return false;
}

bool gz_blender_bridge_present_tga_file(GzBlenderBridge *b,
                                        const char *tga_path,
                                        float render_ms,
                                        float fps,
                                        uint32_t entity_count,
                                        uint32_t quality_flags,
                                        uint8_t refining,
                                        uint16_t sample_count)
{
  if (!b || !tga_path) return false;

  std::ifstream ifs(tga_path, std::ios::binary | std::ios::ate);
  if (!ifs) return false;
  const std::streamsize sz = ifs.tellg();
  if (sz < 18) return false;
  ifs.seekg(0, std::ios::beg);
  b->tga_scratch.resize(static_cast<size_t>(sz));
  if (!ifs.read(reinterpret_cast<char *>(b->tga_scratch.data()), sz)) return false;

  const uint8_t *hdr = b->tga_scratch.data();
  const uint8_t idLen = hdr[0];
  const uint8_t imgType = hdr[2];
  const uint32_t srcW = static_cast<uint32_t>(hdr[12]) | (static_cast<uint32_t>(hdr[13]) << 8);
  const uint32_t srcH = static_cast<uint32_t>(hdr[14]) | (static_cast<uint32_t>(hdr[15]) << 8);
  const uint8_t bpp = hdr[16];
  const bool topDown = (hdr[17] & 0x20u) != 0;

  if (imgType != 2 || srcW == 0 || srcH == 0 || (bpp != 32 && bpp != 24))
  {
    std::cerr << "[gz_blender_bridge] Unsupported TGA format: type=" << int(imgType)
              << " bpp=" << int(bpp) << " size=" << srcW << "x" << srcH << std::endl;
    return false;
  }

  const uint32_t bppBytes = bpp / 8;
  const size_t dataOffset = 18u + idLen;
  const size_t needed = dataOffset + static_cast<size_t>(srcW) * srcH * bppBytes;
  if (b->tga_scratch.size() < needed) return false;

  const uint32_t slot = PickNextSlot(b);
  pthread_mutex_lock(&b->surf_mtx);
  uint8_t *dstBase = b->slots[slot].mapped
                         ? (static_cast<uint8_t *>(b->slots[slot].mapped) +
                            b->slots[slot].layout_offset)
                         : nullptr;
  const size_t dstStride = static_cast<size_t>(b->slots[slot].row_pitch);
  const uint32_t dstW = b->width;
  const uint32_t dstH = b->height;
  if (dstBase)
  {
    BlitBgraToRgbaSlot(dstBase, dstStride, dstW, dstH,
                       b->tga_scratch.data() + dataOffset,
                       srcW, srcH, bppBytes, topDown);
  }
  pthread_mutex_unlock(&b->surf_mtx);
  if (!dstBase) return false;

  PublishFrameReady(b, slot, render_ms, fps, entity_count, quality_flags, refining, sample_count);
  return true;
}

bool gz_blender_bridge_reannounce_frame(GzBlenderBridge *b,
                                        float render_ms,
                                        float fps,
                                        uint32_t entity_count,
                                        uint32_t quality_flags,
                                        uint8_t refining,
                                        uint16_t sample_count)
{
  if (!b || b->last_ready_slot >= kSlots) return false;
  PublishFrameReady(b, b->last_ready_slot, render_ms, fps, entity_count,
                    quality_flags, refining, sample_count);
  return true;
}

bool gz_blender_bridge_save_png(GzBlenderBridge *b, const char *png_path)
{
  if (!b || !png_path || !png_path[0]) return false;

  const uint32_t slot = (b->last_ready_slot < kSlots) ? b->last_ready_slot : 0;
  pthread_mutex_lock(&b->surf_mtx);
  const uint8_t *base = b->slots[slot].mapped
                            ? (static_cast<const uint8_t *>(b->slots[slot].mapped) +
                               b->slots[slot].layout_offset)
                            : nullptr;
  const size_t stride = static_cast<size_t>(b->slots[slot].row_pitch);
  const uint32_t w = b->width;
  const uint32_t h = b->height;
  bool ok = (base != nullptr && w > 0 && h > 0) ? WritePngRgba(png_path, base, w, h, stride) : false;
  pthread_mutex_unlock(&b->surf_mtx);
  return ok;
}

}  // extern "C"

#endif  // __linux__
