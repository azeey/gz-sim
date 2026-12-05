#ifdef __linux__

#include <vulkan/vulkan.h>

#include "MetalTextureBridge.hh"
#include "linux_ipc_protocol.h"

#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QQuickWindow>
#include <QSGRendererInterface>
#include <QSGTexture>
#include <QSize>

#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 0
#endif
#include <GL/gl.h>
#include <GL/glext.h>

#if QT_CONFIG(vulkan)
#include <QVulkanInstance>
#endif

#include <unistd.h>

#include <array>
#include <cstdint>
#include <iostream>

namespace gz::gui::plugins
{

namespace
{

struct GlExtMemProcs
{
  PFNGLCREATEMEMORYOBJECTSEXTPROC CreateMemoryObjectsEXT = nullptr;
  PFNGLDELETEMEMORYOBJECTSEXTPROC DeleteMemoryObjectsEXT = nullptr;
  PFNGLMEMORYOBJECTPARAMETERIVEXTPROC MemoryObjectParameterivEXT = nullptr;
  PFNGLIMPORTMEMORYFDEXTPROC ImportMemoryFdEXT = nullptr;
  PFNGLTEXSTORAGEMEM2DEXTPROC TexStorageMem2DEXT = nullptr;

  bool Load(QOpenGLContext *ctx)
  {
    if (!ctx) return false;
    CreateMemoryObjectsEXT = reinterpret_cast<PFNGLCREATEMEMORYOBJECTSEXTPROC>(
        ctx->getProcAddress("glCreateMemoryObjectsEXT"));
    DeleteMemoryObjectsEXT = reinterpret_cast<PFNGLDELETEMEMORYOBJECTSEXTPROC>(
        ctx->getProcAddress("glDeleteMemoryObjectsEXT"));
    MemoryObjectParameterivEXT = reinterpret_cast<PFNGLMEMORYOBJECTPARAMETERIVEXTPROC>(
        ctx->getProcAddress("glMemoryObjectParameterivEXT"));
    ImportMemoryFdEXT = reinterpret_cast<PFNGLIMPORTMEMORYFDEXTPROC>(
        ctx->getProcAddress("glImportMemoryFdEXT"));
    TexStorageMem2DEXT = reinterpret_cast<PFNGLTEXSTORAGEMEM2DEXTPROC>(
        ctx->getProcAddress("glTexStorageMem2DEXT"));
    return CreateMemoryObjectsEXT && DeleteMemoryObjectsEXT && MemoryObjectParameterivEXT &&
           ImportMemoryFdEXT && TexStorageMem2DEXT;
  }
};

}  // namespace

class LinuxTextureBridge final : public ExternalTextureBridge
{
 public:
  ~LinuxTextureBridge() override { Release(); }

  bool ImportSwapchain(
      QQuickWindow *window,
      const gz::ext_render::ImportedSwapchainInfo &info) override
  {
    if (!window || info.width == 0 || info.height == 0) return false;

    auto *rif = window->rendererInterface();
    if (!rif) return false;

    const auto api = rif->graphicsApi();
    if (api == QSGRendererInterface::OpenGL)
    {
      return ImportOpenGL(window, info);
    }
#if QT_CONFIG(vulkan)
    if (api == QSGRendererInterface::VulkanRhi)
    {
      return ImportVulkan(window, rif, info);
    }
#endif

    std::cerr << "[ExternalRendererGui] Unsupported Qt Quick graphics API on Linux: "
              << static_cast<int>(api) << std::endl;
    return false;
  }

  QSGTexture *TextureForSlot(uint32_t slot) const override
  {
    if (slot >= gz::ext_render::kSwapchainSlots) return nullptr;
    return qsgTextures_[slot];
  }

  uint32_t Generation() const override { return generation_; }

  void Release() override
  {
    for (auto &t : qsgTextures_)
    {
      delete t;
      t = nullptr;
    }

    if (auto *ctx = QOpenGLContext::currentContext())
    {
      if (auto *f = ctx->functions())
      {
        for (GLuint &tex : glTextures_)
        {
          if (tex != 0)
          {
            f->glDeleteTextures(1, &tex);
            tex = 0;
          }
        }
      }
      if (glProcs_.DeleteMemoryObjectsEXT)
      {
        for (GLuint &mem : glMemoryObjects_)
        {
          if (mem != 0)
          {
            glProcs_.DeleteMemoryObjectsEXT(1, &mem);
            mem = 0;
          }
        }
      }
    }
    glTextures_.fill(0);
    glMemoryObjects_.fill(0);

#if QT_CONFIG(vulkan)
    if (vkDevice_ != VK_NULL_HANDLE)
    {
      for (uint32_t i = 0; i < gz::ext_render::kSwapchainSlots; ++i)
      {
        if (vkImages_[i] != VK_NULL_HANDLE)
        {
          vkDestroyImage(vkDevice_, vkImages_[i], nullptr);
          vkImages_[i] = VK_NULL_HANDLE;
        }
        if (vkMemories_[i] != VK_NULL_HANDLE)
        {
          vkFreeMemory(vkDevice_, vkMemories_[i], nullptr);
          vkMemories_[i] = VK_NULL_HANDLE;
        }
      }
      vkDevice_ = VK_NULL_HANDLE;
    }
#endif

    generation_ = 0;
  }

 private:
  bool ImportOpenGL(QQuickWindow *window, const gz::ext_render::ImportedSwapchainInfo &info)
  {
    QOpenGLContext *ctx = QOpenGLContext::currentContext();
    if (!ctx)
    {
      std::cerr << "[ExternalRendererGui] No current QOpenGLContext during ImportSwapchain"
                << std::endl;
      return false;
    }
    if (!ctx->hasExtension("GL_EXT_memory_object") ||
        !ctx->hasExtension("GL_EXT_memory_object_fd"))
    {
      std::cerr << "[ExternalRendererGui] OpenGL context lacks GL_EXT_memory_object_fd"
                << std::endl;
      return false;
    }
    if (!glProcs_.Load(ctx))
    {
      std::cerr << "[ExternalRendererGui] Failed to load GL_EXT_memory_object_fd functions"
                << std::endl;
      return false;
    }

    QOpenGLFunctions *f = ctx->functions();
    if (!f) return false;

    Release();

    // Drain any pre-existing GL error before checking our import calls
    while (f->glGetError() != GL_NO_ERROR) {}

    const QSize sz(static_cast<int>(info.width), static_cast<int>(info.height));
    const GLint glTiling = (info.tiling == GZ_LINUX_TILING_LINEAR)
                               ? GL_LINEAR_TILING_EXT
                               : GL_OPTIMAL_TILING_EXT;

    for (uint32_t i = 0; i < gz::ext_render::kSwapchainSlots; ++i)
    {
      const int srcFd = info.linux_fds[i];
      if (srcFd < 0 || info.allocation_sizes[i] == 0)
      {
        Release();
        return false;
      }

      int dupFd = ::dup(srcFd);
      if (dupFd < 0)
      {
        std::cerr << "[ExternalRendererGui] dup(fd) failed for slot " << i << std::endl;
        Release();
        return false;
      }

      GLuint memObj = 0;
      glProcs_.CreateMemoryObjectsEXT(1, &memObj);
      if (memObj == 0)
      {
        ::close(dupFd);
        Release();
        return false;
      }
      glMemoryObjects_[i] = memObj;

      if (info.dedicated_allocation)
      {
        GLint dedicated = GL_TRUE;
        glProcs_.MemoryObjectParameterivEXT(memObj, GL_DEDICATED_MEMORY_OBJECT_EXT, &dedicated);
      }

      glProcs_.ImportMemoryFdEXT(
          memObj,
          static_cast<GLuint64>(info.allocation_sizes[i]),
          GL_HANDLE_TYPE_OPAQUE_FD_EXT,
          dupFd);
      GLenum err = f->glGetError();
      if (err != GL_NO_ERROR)
      {
        // Per GL_EXT_memory_object_fd, fd ownership is NOT transferred on error
        ::close(dupFd);
        std::cerr << "[ExternalRendererGui] glImportMemoryFdEXT failed for slot " << i
                  << " err=0x" << std::hex << err << std::dec << std::endl;
        Release();
        return false;
      }

      GLuint tex = 0;
      f->glGenTextures(1, &tex);
      if (tex == 0)
      {
        Release();
        return false;
      }
      glTextures_[i] = tex;

      f->glBindTexture(GL_TEXTURE_2D, tex);
      f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_TILING_EXT, glTiling);
      f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
      f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
      f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

      // Producers write sRGB-encoded RGBA8 bytes; wrap as non-sRGB GL_RGBA8 so Qt Quick
      // composites them bit-exact without double gamma-darkening.
      glProcs_.TexStorageMem2DEXT(
          GL_TEXTURE_2D,
          1,
          GL_RGBA8,
          static_cast<GLsizei>(info.width),
          static_cast<GLsizei>(info.height),
          memObj,
          static_cast<GLuint64>(info.memory_offsets[i]));
      err = f->glGetError();
      f->glBindTexture(GL_TEXTURE_2D, 0);
      if (err != GL_NO_ERROR)
      {
        std::cerr << "[ExternalRendererGui] glTexStorageMem2DEXT failed for slot " << i
                  << " err=0x" << std::hex << err << std::dec << std::endl;
        Release();
        return false;
      }

      QSGTexture *qsgTex = QNativeInterface::QSGOpenGLTexture::fromNative(tex, window, sz);
      if (!qsgTex)
      {
        std::cerr << "[ExternalRendererGui] QSGOpenGLTexture::fromNative failed for slot "
                  << i << std::endl;
        Release();
        return false;
      }
      qsgTextures_[i] = qsgTex;
    }

    generation_ = info.generation;
    return true;
  }

#if QT_CONFIG(vulkan)
  bool ImportVulkan(QQuickWindow *window,
                    QSGRendererInterface *rif,
                    const gz::ext_render::ImportedSwapchainInfo &info)
  {
    auto *devPtr = static_cast<VkDevice *>(
        rif->getResource(window, QSGRendererInterface::DeviceResource));
    auto *physPtr = static_cast<VkPhysicalDevice *>(
        rif->getResource(window, QSGRendererInterface::PhysicalDeviceResource));
    if (!devPtr || !*devPtr || !physPtr || !*physPtr)
    {
      std::cerr << "[ExternalRendererGui] Could not acquire Qt VkDevice / VkPhysicalDevice"
                << std::endl;
      return false;
    }

    VkDevice vkDev = *devPtr;
    VkPhysicalDevice vkPhys = *physPtr;

    auto pfnGetFdProps = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
        vkGetDeviceProcAddr(vkDev, "vkGetMemoryFdPropertiesKHR"));

    Release();
    vkDevice_ = vkDev;

    const QSize sz(static_cast<int>(info.width), static_cast<int>(info.height));
    const VkImageTiling tiling = (info.tiling == GZ_LINUX_TILING_LINEAR)
                                     ? VK_IMAGE_TILING_LINEAR
                                     : VK_IMAGE_TILING_OPTIMAL;

    VkPhysicalDeviceMemoryProperties memProps{};
    vkGetPhysicalDeviceMemoryProperties(vkPhys, &memProps);

    for (uint32_t i = 0; i < gz::ext_render::kSwapchainSlots; ++i)
    {
      const int srcFd = info.linux_fds[i];
      if (srcFd < 0 || info.allocation_sizes[i] == 0)
      {
        Release();
        return false;
      }

      int dupFd = ::dup(srcFd);
      if (dupFd < 0)
      {
        Release();
        return false;
      }

      VkExternalMemoryImageCreateInfo extImgInfo{};
      extImgInfo.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
      extImgInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

      VkImageCreateInfo imgInfo{};
      imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
      imgInfo.pNext = &extImgInfo;
      imgInfo.imageType = VK_IMAGE_TYPE_2D;
      imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
      imgInfo.extent = {info.width, info.height, 1};
      imgInfo.mipLevels = 1;
      imgInfo.arrayLayers = 1;
      imgInfo.samples = VK_SAMPLE_COUNT_1_BIT;
      imgInfo.tiling = tiling;
      imgInfo.usage = VK_IMAGE_USAGE_SAMPLED_BIT;
      imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
      imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

      VkImage image = VK_NULL_HANDLE;
      if (vkCreateImage(vkDev, &imgInfo, nullptr, &image) != VK_SUCCESS)
      {
        ::close(dupFd);
        Release();
        return false;
      }
      vkImages_[i] = image;

      VkMemoryRequirements memReqs{};
      vkGetImageMemoryRequirements(vkDev, image, &memReqs);

      uint32_t typeMask = memReqs.memoryTypeBits;
      if (pfnGetFdProps)
      {
        VkMemoryFdPropertiesKHR fdProps{};
        fdProps.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
        if (pfnGetFdProps(vkDev, VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT, dupFd, &fdProps) ==
            VK_SUCCESS)
        {
          typeMask &= fdProps.memoryTypeBits;
        }
      }

      uint32_t memTypeIdx = UINT32_MAX;
      for (uint32_t m = 0; m < memProps.memoryTypeCount; ++m)
      {
        if (typeMask & (1u << m))
        {
          memTypeIdx = m;
          break;
        }
      }
      if (memTypeIdx == UINT32_MAX)
      {
        ::close(dupFd);
        Release();
        return false;
      }

      VkMemoryDedicatedAllocateInfo dedicatedInfo{};
      dedicatedInfo.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
      dedicatedInfo.image = image;

      VkImportMemoryFdInfoKHR importInfo{};
      importInfo.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
      importInfo.pNext = info.dedicated_allocation ? &dedicatedInfo : nullptr;
      importInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
      importInfo.fd = dupFd;

      VkMemoryAllocateInfo allocInfo{};
      allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
      allocInfo.pNext = &importInfo;
      allocInfo.allocationSize = info.allocation_sizes[i];
      allocInfo.memoryTypeIndex = memTypeIdx;

      VkDeviceMemory mem = VK_NULL_HANDLE;
      if (vkAllocateMemory(vkDev, &allocInfo, nullptr, &mem) != VK_SUCCESS)
      {
        ::close(dupFd);
        Release();
        return false;
      }
      vkMemories_[i] = mem;

      if (vkBindImageMemory(vkDev, image, mem, info.memory_offsets[i]) != VK_SUCCESS)
      {
        Release();
        return false;
      }

      QSGTexture *qsgTex = QNativeInterface::QSGVulkanTexture::fromNative(
          image, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, window, sz);
      if (!qsgTex)
      {
        Release();
        return false;
      }
      qsgTextures_[i] = qsgTex;
    }

    generation_ = info.generation;
    return true;
  }
#endif

  uint32_t generation_ = 0;
  GlExtMemProcs glProcs_{};
  std::array<GLuint, gz::ext_render::kSwapchainSlots> glMemoryObjects_ = {0, 0, 0};
  std::array<GLuint, gz::ext_render::kSwapchainSlots> glTextures_ = {0, 0, 0};
#if QT_CONFIG(vulkan)
  VkDevice vkDevice_ = VK_NULL_HANDLE;
  std::array<VkImage, gz::ext_render::kSwapchainSlots> vkImages_ = {
      VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE};
  std::array<VkDeviceMemory, gz::ext_render::kSwapchainSlots> vkMemories_ = {
      VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE};
#endif
  std::array<QSGTexture *, gz::ext_render::kSwapchainSlots> qsgTextures_ = {
      nullptr, nullptr, nullptr};
};

std::unique_ptr<ExternalTextureBridge> CreatePlatformTextureBridge()
{
  return std::make_unique<LinuxTextureBridge>();
}

}  // namespace gz::gui::plugins

#endif  // __linux__
