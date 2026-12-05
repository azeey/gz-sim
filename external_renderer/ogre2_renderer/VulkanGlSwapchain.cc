#ifdef __linux__

#include "VulkanGlSwapchain.hh"

#include <EGL/egl.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#include <png.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <vector>

namespace gz::ext_render::ogre2
{

struct VulkanGlSwapchain::GlProcs
{
  PFNGLCREATEMEMORYOBJECTSEXTPROC CreateMemoryObjectsEXT = nullptr;
  PFNGLDELETEMEMORYOBJECTSEXTPROC DeleteMemoryObjectsEXT = nullptr;
  PFNGLMEMORYOBJECTPARAMETERIVEXTPROC MemoryObjectParameterivEXT = nullptr;
  PFNGLIMPORTMEMORYFDEXTPROC ImportMemoryFdEXT = nullptr;
  PFNGLTEXSTORAGEMEM2DEXTPROC TexStorageMem2DEXT = nullptr;

  PFNGLGENFRAMEBUFFERSPROC GenFramebuffers = nullptr;
  PFNGLDELETEFRAMEBUFFERSPROC DeleteFramebuffers = nullptr;
  PFNGLBINDFRAMEBUFFERPROC BindFramebuffer = nullptr;
  PFNGLFRAMEBUFFERTEXTURE2DPROC FramebufferTexture2D = nullptr;
  PFNGLCHECKFRAMEBUFFERSTATUSPROC CheckFramebufferStatus = nullptr;
  PFNGLBLITFRAMEBUFFERPROC BlitFramebuffer = nullptr;
};

namespace
{

bool HasVkExtension(const std::vector<VkExtensionProperties> &exts, const char *name)
{
  for (const auto &e : exts)
  {
    if (std::strcmp(e.extensionName, name) == 0) return true;
  }
  return false;
}

void *LookupGlProc(const char *name)
{
  if (eglGetCurrentContext() != EGL_NO_CONTEXT)
  {
    if (auto p = eglGetProcAddress(name)) return reinterpret_cast<void *>(p);
  }
  if (auto p = glXGetProcAddressARB(reinterpret_cast<const GLubyte *>(name)))
  {
    return reinterpret_cast<void *>(p);
  }
  if (auto p = eglGetProcAddress(name))
  {
    return reinterpret_cast<void *>(p);
  }
  return nullptr;
}

bool HasGlExtension(const char *extName)
{
  auto pfnGetStringi = reinterpret_cast<PFNGLGETSTRINGIPROC>(LookupGlProc("glGetStringi"));
  GLint numExts = 0;
  glGetIntegerv(GL_NUM_EXTENSIONS, &numExts);
  if (pfnGetStringi && numExts > 0)
  {
    for (GLint i = 0; i < numExts; ++i)
    {
      const char *e = reinterpret_cast<const char *>(pfnGetStringi(GL_EXTENSIONS, static_cast<GLuint>(i)));
      if (e && std::strcmp(e, extName) == 0) return true;
    }
    return false;
  }
  const char *exts = reinterpret_cast<const char *>(glGetString(GL_EXTENSIONS));
  return exts && std::strstr(exts, extName) != nullptr;
}

}  // namespace

VulkanGlSwapchain::~VulkanGlSwapchain()
{
  Shutdown();
}

bool VulkanGlSwapchain::Init(const std::string &serviceName, uint32_t width, uint32_t height)
{
  if (initialized_) return true;
  serviceName_ = serviceName;

  if (!LoadGlProcs()) return false;
  if (!InitVulkan()) return false;

  ipcServer_ = linux_swapchain_server_start(serviceName_.c_str());
  if (!ipcServer_)
  {
    std::cerr << "[gz_ogre2_renderer] Failed to start Linux IPC server @" << serviceName_
              << std::endl;
    Shutdown();
    return false;
  }

  gl_->GenFramebuffers(1, &readFbo_);
  if (readFbo_ == 0)
  {
    std::cerr << "[gz_ogre2_renderer] glGenFramebuffers failed for readFbo" << std::endl;
    Shutdown();
    return false;
  }

  width = std::clamp(width, 64u, 3840u);
  height = std::clamp(height, 64u, 2160u);
  if (!AllocateSlots(width, height))
  {
    Shutdown();
    return false;
  }

  initialized_ = true;
  std::cerr << "[gz_ogre2_renderer] Zero-copy Vulkan->GL swapchain ready: service='@"
            << serviceName_ << "' " << width_ << "x" << height_ << " (gen=" << generation_ << ")"
            << std::endl;
  return true;
}

bool VulkanGlSwapchain::LoadGlProcs()
{
  const bool hasEgl = (eglGetCurrentContext() != EGL_NO_CONTEXT);
  const bool hasGlx = (glXGetCurrentContext() != nullptr);
  if (!hasEgl && !hasGlx)
  {
    std::cerr << "[gz_ogre2_renderer] No active OpenGL (GLX/EGL) context!" << std::endl;
    return false;
  }

  if (!HasGlExtension("GL_EXT_memory_object") || !HasGlExtension("GL_EXT_memory_object_fd"))
  {
    std::cerr << "[gz_ogre2_renderer] Active Ogre2 OpenGL context lacks GL_EXT_memory_object_fd"
              << std::endl;
    return false;
  }

  delete gl_;
  gl_ = new GlProcs();

#define LOAD_GL(field, sym)                                                               \
  gl_->field = reinterpret_cast<decltype(gl_->field)>(LookupGlProc(sym));                 \
  if (!gl_->field)                                                                        \
  {                                                                                       \
    std::cerr << "[gz_ogre2_renderer] Missing GL symbol: " << sym << std::endl;           \
    return false;                                                                         \
  }

  LOAD_GL(CreateMemoryObjectsEXT, "glCreateMemoryObjectsEXT");
  LOAD_GL(DeleteMemoryObjectsEXT, "glDeleteMemoryObjectsEXT");
  LOAD_GL(MemoryObjectParameterivEXT, "glMemoryObjectParameterivEXT");
  LOAD_GL(ImportMemoryFdEXT, "glImportMemoryFdEXT");
  LOAD_GL(TexStorageMem2DEXT, "glTexStorageMem2DEXT");

  LOAD_GL(GenFramebuffers, "glGenFramebuffers");
  LOAD_GL(DeleteFramebuffers, "glDeleteFramebuffers");
  LOAD_GL(BindFramebuffer, "glBindFramebuffer");
  LOAD_GL(FramebufferTexture2D, "glFramebufferTexture2D");
  LOAD_GL(CheckFramebufferStatus, "glCheckFramebufferStatus");
  LOAD_GL(BlitFramebuffer, "glBlitFramebuffer");

#undef LOAD_GL
  return true;
}

bool VulkanGlSwapchain::InitVulkan()
{
  VkApplicationInfo appInfo{};
  appInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
  appInfo.pApplicationName = "gz_ogre2_renderer";
  appInfo.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
  appInfo.pEngineName = "gz_external_renderer";
  appInfo.engineVersion = VK_MAKE_VERSION(1, 0, 0);
  appInfo.apiVersion = VK_API_VERSION_1_1;

  VkInstanceCreateInfo instInfo{};
  instInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  instInfo.pApplicationInfo = &appInfo;

  if (vkCreateInstance(&instInfo, nullptr, &vkInstance_) != VK_SUCCESS)
  {
    std::cerr << "[gz_ogre2_renderer] vkCreateInstance failed" << std::endl;
    return false;
  }

  uint32_t devCount = 0;
  vkEnumeratePhysicalDevices(vkInstance_, &devCount, nullptr);
  if (devCount == 0)
  {
    std::cerr << "[gz_ogre2_renderer] No Vulkan physical devices found" << std::endl;
    return false;
  }
  std::vector<VkPhysicalDevice> physDevs(devCount);
  vkEnumeratePhysicalDevices(vkInstance_, &devCount, physDevs.data());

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
    if (!HasVkExtension(exts, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME)) continue;

    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(pd, &props);
    int sc = scoreDevice(props.deviceType);
    if (sc > bestScore)
    {
      uint32_t qfCount = 0;
      vkGetPhysicalDeviceQueueFamilyProperties(pd, &qfCount, nullptr);
      if (qfCount == 0) continue;
      bestScore = sc;
      vkPhys_ = pd;
      bestQueueFamily = 0;
    }
  }

  if (vkPhys_ == VK_NULL_HANDLE)
  {
    std::cerr << "[gz_ogre2_renderer] No Vulkan device supports VK_KHR_external_memory_fd"
              << std::endl;
    return false;
  }

  float qPrio = 1.0f;
  VkDeviceQueueCreateInfo qInfo{};
  qInfo.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
  qInfo.queueFamilyIndex = bestQueueFamily;
  qInfo.queueCount = 1;
  qInfo.pQueuePriorities = &qPrio;

  const char *devExts[] = {VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME};
  VkDeviceCreateInfo devInfo{};
  devInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
  devInfo.queueCreateInfoCount = 1;
  devInfo.pQueueCreateInfos = &qInfo;
  devInfo.enabledExtensionCount = 1;
  devInfo.ppEnabledExtensionNames = devExts;

  if (vkCreateDevice(vkPhys_, &devInfo, nullptr, &vkDevice_) != VK_SUCCESS)
  {
    std::cerr << "[gz_ogre2_renderer] vkCreateDevice failed" << std::endl;
    return false;
  }

  pfnGetMemoryFd_ = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
      vkGetDeviceProcAddr(vkDevice_, "vkGetMemoryFdKHR"));
  if (!pfnGetMemoryFd_)
  {
    std::cerr << "[gz_ogre2_renderer] Missing vkGetMemoryFdKHR" << std::endl;
    return false;
  }
  return true;
}

void VulkanGlSwapchain::DestroySlot(Slot &s)
{
  if (gl_)
  {
    if (s.glFbo != 0)
    {
      gl_->DeleteFramebuffers(1, &s.glFbo);
      s.glFbo = 0;
    }
    if (s.glTex != 0)
    {
      GLuint t = s.glTex;
      glDeleteTextures(1, &t);
      s.glTex = 0;
    }
    if (s.glMemObj != 0)
    {
      GLuint m = s.glMemObj;
      gl_->DeleteMemoryObjectsEXT(1, &m);
      s.glMemObj = 0;
    }
  }
  if (s.exportFd >= 0)
  {
    close(s.exportFd);
    s.exportFd = -1;
  }
  if (vkDevice_ != VK_NULL_HANDLE)
  {
    if (s.vkImage != VK_NULL_HANDLE)
    {
      vkDestroyImage(vkDevice_, s.vkImage, nullptr);
      s.vkImage = VK_NULL_HANDLE;
    }
    if (s.vkMemory != VK_NULL_HANDLE)
    {
      vkFreeMemory(vkDevice_, s.vkMemory, nullptr);
      s.vkMemory = VK_NULL_HANDLE;
    }
  }
  s.allocSize = 0;
}

bool VulkanGlSwapchain::AllocateSlots(uint32_t width, uint32_t height)
{
  if (vkDevice_ == VK_NULL_HANDLE || !gl_ || width == 0 || height == 0) return false;

  // Preserve Ogre2's GL bindings
  GLint prevTex = 0;
  GLint prevDrawFbo = 0;
  GLint prevReadFbo = 0;
  glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex);
  glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prevDrawFbo);
  glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prevReadFbo);
  while (glGetError() != GL_NO_ERROR) {}

  auto restoreGl = [&]() {
    glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(prevTex));
    gl_->BindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(prevDrawFbo));
    gl_->BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prevReadFbo));
  };

  VkPhysicalDeviceMemoryProperties memProps{};
  vkGetPhysicalDeviceMemoryProperties(vkPhys_, &memProps);

  std::array<Slot, kSwapchainSlots> newSlots{};
  auto cleanupNew = [&]() {
    for (auto &s : newSlots) DestroySlot(s);
    restoreGl();
  };

  for (uint32_t i = 0; i < kSwapchainSlots; ++i)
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
    imgInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
    imgInfo.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                    VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    if (vkCreateImage(vkDevice_, &imgInfo, nullptr, &newSlots[i].vkImage) != VK_SUCCESS)
    {
      cleanupNew();
      return false;
    }

    VkMemoryRequirements memReqs{};
    vkGetImageMemoryRequirements(vkDevice_, newSlots[i].vkImage, &memReqs);
    newSlots[i].allocSize = memReqs.size;

    uint32_t memTypeIdx = UINT32_MAX;
    for (uint32_t m = 0; m < memProps.memoryTypeCount; ++m)
    {
      if ((memReqs.memoryTypeBits & (1u << m)) &&
          (memProps.memoryTypes[m].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))
      {
        memTypeIdx = m;
        break;
      }
    }
    if (memTypeIdx == UINT32_MAX)
    {
      for (uint32_t m = 0; m < memProps.memoryTypeCount; ++m)
      {
        if (memReqs.memoryTypeBits & (1u << m))
        {
          memTypeIdx = m;
          break;
        }
      }
    }
    if (memTypeIdx == UINT32_MAX)
    {
      cleanupNew();
      return false;
    }

    VkMemoryDedicatedAllocateInfo dedicatedInfo{};
    dedicatedInfo.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicatedInfo.image = newSlots[i].vkImage;

    VkExportMemoryAllocateInfo exportInfo{};
    exportInfo.sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO;
    exportInfo.pNext = &dedicatedInfo;
    exportInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

    VkMemoryAllocateInfo allocInfo{};
    allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    allocInfo.pNext = &exportInfo;
    allocInfo.allocationSize = memReqs.size;
    allocInfo.memoryTypeIndex = memTypeIdx;

    if (vkAllocateMemory(vkDevice_, &allocInfo, nullptr, &newSlots[i].vkMemory) != VK_SUCCESS ||
        vkBindImageMemory(vkDevice_, newSlots[i].vkImage, newSlots[i].vkMemory, 0) != VK_SUCCESS)
    {
      cleanupNew();
      return false;
    }

    VkMemoryGetFdInfoKHR fdInfo{};
    fdInfo.sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR;
    fdInfo.memory = newSlots[i].vkMemory;
    fdInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
    if (pfnGetMemoryFd_(vkDevice_, &fdInfo, &newSlots[i].exportFd) != VK_SUCCESS ||
        newSlots[i].exportFd < 0)
    {
      cleanupNew();
      return false;
    }

    // Import a dup() of the FD into Ogre2's active OpenGL context
    int glFd = dup(newSlots[i].exportFd);
    if (glFd < 0)
    {
      cleanupNew();
      return false;
    }

    GLuint memObj = 0;
    gl_->CreateMemoryObjectsEXT(1, &memObj);
    if (memObj == 0)
    {
      close(glFd);
      cleanupNew();
      return false;
    }
    newSlots[i].glMemObj = memObj;

    GLint dedicated = GL_TRUE;
    gl_->MemoryObjectParameterivEXT(memObj, GL_DEDICATED_MEMORY_OBJECT_EXT, &dedicated);
    gl_->ImportMemoryFdEXT(memObj, static_cast<GLuint64>(newSlots[i].allocSize),
                           GL_HANDLE_TYPE_OPAQUE_FD_EXT, glFd);
    GLenum err = glGetError();
    if (err != GL_NO_ERROR)
    {
      close(glFd);
      std::cerr << "[gz_ogre2_renderer] glImportMemoryFdEXT failed slot=" << i
                << " err=0x" << std::hex << err << std::dec << std::endl;
      cleanupNew();
      return false;
    }

    GLuint tex = 0;
    glGenTextures(1, &tex);
    if (tex == 0)
    {
      cleanupNew();
      return false;
    }
    newSlots[i].glTex = tex;

    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_TILING_EXT, GL_OPTIMAL_TILING_EXT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    gl_->TexStorageMem2DEXT(GL_TEXTURE_2D, 1, GL_RGBA8,
                            static_cast<GLsizei>(width), static_cast<GLsizei>(height),
                            memObj, 0);
    err = glGetError();
    if (err != GL_NO_ERROR)
    {
      std::cerr << "[gz_ogre2_renderer] glTexStorageMem2DEXT failed slot=" << i
                << " err=0x" << std::hex << err << std::dec << std::endl;
      cleanupNew();
      return false;
    }

    GLuint fbo = 0;
    gl_->GenFramebuffers(1, &fbo);
    newSlots[i].glFbo = fbo;
    gl_->BindFramebuffer(GL_DRAW_FRAMEBUFFER, fbo);
    gl_->FramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    GLenum status = gl_->CheckFramebufferStatus(GL_DRAW_FRAMEBUFFER);
    if (status != GL_FRAMEBUFFER_COMPLETE)
    {
      std::cerr << "[gz_ogre2_renderer] Slot draw FBO incomplete status=0x"
                << std::hex << status << std::dec << std::endl;
      cleanupNew();
      return false;
    }
  }

  restoreGl();

  int fds[kSwapchainSlots] = {
      newSlots[0].exportFd, newSlots[1].exportFd, newSlots[2].exportFd};
  uint64_t sizes[kSwapchainSlots] = {
      newSlots[0].allocSize, newSlots[1].allocSize, newSlots[2].allocSize};
  uint64_t offsets[kSwapchainSlots] = {0, 0, 0};

  const uint32_t nextGen = generation_ + 1;
  if (ipcServer_)
  {
    if (!linux_swapchain_set_slots(
            ipcServer_, nextGen, width, height,
            0x34324152u,  // RGBA8
            GZ_LINUX_TILING_OPTIMAL,
            width * 4u,
            1u,  // dedicated allocation
            fds, sizes, offsets))
    {
      cleanupNew();
      return false;
    }
  }

  for (uint32_t i = 0; i < kSwapchainSlots; ++i)
  {
    DestroySlot(slots_[i]);
    slots_[i] = newSlots[i];
  }
  width_ = width;
  height_ = height;
  generation_ = nextGen;
  return true;
}

bool VulkanGlSwapchain::Resize(uint32_t width, uint32_t height)
{
  width = std::clamp(width, 64u, 3840u);
  height = std::clamp(height, 64u, 2160u);
  if (width == width_ && height == height_) return true;
  if (!AllocateSlots(width, height)) return false;
  std::cerr << "[gz_ogre2_renderer] Resized Vulkan->GL swapchain to " << width_ << "x" << height_
            << " (gen=" << generation_ << ")" << std::endl;
  return true;
}

bool VulkanGlSwapchain::BlitFromOgreTexture(
    uint32_t srcGlTex, uint32_t slot, uint32_t srcW, uint32_t srcH)
{
  if (!initialized_ || !gl_ || srcGlTex == 0 || slot >= kSwapchainSlots) return false;
  if (slots_[slot].glFbo == 0 || width_ == 0 || height_ == 0) return false;

  GLint prevReadFbo = 0;
  GLint prevDrawFbo = 0;
  GLboolean prevSrgb = glIsEnabled(GL_FRAMEBUFFER_SRGB);
  GLboolean prevScissor = glIsEnabled(GL_SCISSOR_TEST);
  glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prevReadFbo);
  glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prevDrawFbo);

  // Disable sRGB conversion so Ogre2's already sRGB-encoded PFG_RGBA8_UNORM_SRGB bytes
  // copy bit-for-bit into our GL_RGBA8 shared texture (matching Qt Quick & Bevy).
  if (prevSrgb) glDisable(GL_FRAMEBUFFER_SRGB);
  if (prevScissor) glDisable(GL_SCISSOR_TEST);

  gl_->BindFramebuffer(GL_READ_FRAMEBUFFER, readFbo_);
  gl_->FramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, srcGlTex, 0);
  gl_->BindFramebuffer(GL_DRAW_FRAMEBUFFER, slots_[slot].glFbo);

  const GLint sw = static_cast<GLint>(srcW > 0 ? srcW : width_);
  const GLint sh = static_cast<GLint>(srcH > 0 ? srcH : height_);
  const GLint dw = static_cast<GLint>(width_);
  const GLint dh = static_cast<GLint>(height_);

  // Copy 1:1 (Ogre2 offscreen RTT matches Qt Quick / Vulkan top-left orientation)
  gl_->BlitFramebuffer(0, 0, sw, sh, 0, 0, dw, dh, GL_COLOR_BUFFER_BIT,
                       (sw == dw && sh == dh) ? GL_NEAREST : GL_LINEAR);

  // Detach Ogre2 texture before restoring bindings so Ogre2 never sees our readFbo holding it
  gl_->FramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, 0, 0);
  gl_->BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prevReadFbo));
  gl_->BindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(prevDrawFbo));
  if (prevSrgb) glEnable(GL_FRAMEBUFFER_SRGB);
  if (prevScissor) glEnable(GL_SCISSOR_TEST);

  // Ensure blit is visible in cross-process external memory before signaling FrameReady
  glFinish();
  return true;
}

bool VulkanGlSwapchain::SaveSlotPng(uint32_t slot, const std::string &path) const
{
  if (!initialized_ || !gl_ || slot >= kSwapchainSlots || slots_[slot].glFbo == 0) return false;
  if (width_ == 0 || height_ == 0 || path.empty()) return false;

  GLint prevReadFbo = 0;
  GLint prevPackAlign = 4;
  glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prevReadFbo);
  glGetIntegerv(GL_PACK_ALIGNMENT, &prevPackAlign);

  std::vector<uint8_t> pixels(static_cast<size_t>(width_) * height_ * 4u);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  gl_->BindFramebuffer(GL_READ_FRAMEBUFFER, slots_[slot].glFbo);
  glReadPixels(0, 0, static_cast<GLsizei>(width_), static_cast<GLsizei>(height_),
               GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
  gl_->BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prevReadFbo));
  glPixelStorei(GL_PACK_ALIGNMENT, prevPackAlign);

  FILE *fp = std::fopen(path.c_str(), "wb");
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
  png_set_IHDR(png, info, width_, height_, 8, PNG_COLOR_TYPE_RGBA,
               PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
  png_write_info(png, info);

  std::vector<png_bytep> rows(height_);
  for (uint32_t y = 0; y < height_; ++y)
  {
    rows[y] = pixels.data() + static_cast<size_t>(y) * width_ * 4u;
  }
  png_write_image(png, rows.data());
  png_write_end(png, nullptr);
  png_destroy_write_struct(&png, &info);
  std::fclose(fp);
  return true;
}

void VulkanGlSwapchain::Shutdown()
{
  if (ipcServer_)
  {
    linux_swapchain_server_stop(ipcServer_);
    ipcServer_ = nullptr;
  }
  for (auto &s : slots_) DestroySlot(s);
  if (gl_ && readFbo_ != 0)
  {
    gl_->DeleteFramebuffers(1, &readFbo_);
    readFbo_ = 0;
  }
  delete gl_;
  gl_ = nullptr;

  if (vkDevice_ != VK_NULL_HANDLE)
  {
    vkDestroyDevice(vkDevice_, nullptr);
    vkDevice_ = VK_NULL_HANDLE;
  }
  if (vkInstance_ != VK_NULL_HANDLE)
  {
    vkDestroyInstance(vkInstance_, nullptr);
    vkInstance_ = VK_NULL_HANDLE;
  }
  vkPhys_ = VK_NULL_HANDLE;
  pfnGetMemoryFd_ = nullptr;
  generation_ = 0;
  width_ = 0;
  height_ = 0;
  initialized_ = false;
}

}  // namespace gz::ext_render::ogre2

#endif  // __linux__
