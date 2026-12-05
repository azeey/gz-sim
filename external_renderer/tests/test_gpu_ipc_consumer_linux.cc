#ifdef __linux__

#include <EGL/egl.h>
#include <EGL/eglext.h>
#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 0
#endif
#include <GL/gl.h>
#include <GL/glext.h>
#include <png.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gpu_surface_ipc.hh"
#include "linux_ipc_protocol.h"
#include "protocol.hh"
#include "zenoh_transport.hh"

namespace
{

struct HeadlessGl
{
  EGLDisplay display = EGL_NO_DISPLAY;
  EGLContext context = EGL_NO_CONTEXT;

  PFNGLCREATEMEMORYOBJECTSEXTPROC CreateMemoryObjectsEXT = nullptr;
  PFNGLDELETEMEMORYOBJECTSEXTPROC DeleteMemoryObjectsEXT = nullptr;
  PFNGLMEMORYOBJECTPARAMETERIVEXTPROC MemoryObjectParameterivEXT = nullptr;
  PFNGLIMPORTMEMORYFDEXTPROC ImportMemoryFdEXT = nullptr;
  PFNGLTEXSTORAGEMEM2DEXTPROC TexStorageMem2DEXT = nullptr;

  bool Init()
  {
    auto getPlatformDisplay = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    if (getPlatformDisplay)
    {
      display = getPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    }
    if (display == EGL_NO_DISPLAY)
    {
      display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    }
    if (display == EGL_NO_DISPLAY || !eglInitialize(display, nullptr, nullptr))
    {
      std::cerr << "[consumer_test] eglInitialize failed\n";
      return false;
    }
    if (!eglBindAPI(EGL_OPENGL_API))
    {
      std::cerr << "[consumer_test] eglBindAPI(EGL_OPENGL_API) failed\n";
      return false;
    }

    const EGLint cfgAttribs[] = {
        EGL_SURFACE_TYPE, 0,
        EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
        EGL_NONE,
    };
    EGLConfig cfg = nullptr;
    EGLint numCfg = 0;
    if (!eglChooseConfig(display, cfgAttribs, &cfg, 1, &numCfg) || numCfg == 0)
    {
      // Fallback: pick any config when surfaceless
      const EGLint anyAttribs[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
      eglChooseConfig(display, anyAttribs, &cfg, 1, &numCfg);
    }

    const EGLint ctxAttribs[] = {
        EGL_CONTEXT_MAJOR_VERSION, 4,
        EGL_CONTEXT_MINOR_VERSION, 6,
        EGL_CONTEXT_OPENGL_PROFILE_MASK, EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT,
        EGL_NONE,
    };
    context = eglCreateContext(display, cfg, EGL_NO_CONTEXT, ctxAttribs);
    if (context == EGL_NO_CONTEXT)
    {
      // Retry without explicit 4.6 mask
      const EGLint minCtx[] = {EGL_NONE};
      context = eglCreateContext(display, cfg, EGL_NO_CONTEXT, minCtx);
    }
    if (context == EGL_NO_CONTEXT || !eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context))
    {
      std::cerr << "[consumer_test] Failed to create/makeCurrent headless EGL OpenGL context\n";
      return false;
    }

    CreateMemoryObjectsEXT = reinterpret_cast<PFNGLCREATEMEMORYOBJECTSEXTPROC>(
        eglGetProcAddress("glCreateMemoryObjectsEXT"));
    DeleteMemoryObjectsEXT = reinterpret_cast<PFNGLDELETEMEMORYOBJECTSEXTPROC>(
        eglGetProcAddress("glDeleteMemoryObjectsEXT"));
    MemoryObjectParameterivEXT = reinterpret_cast<PFNGLMEMORYOBJECTPARAMETERIVEXTPROC>(
        eglGetProcAddress("glMemoryObjectParameterivEXT"));
    ImportMemoryFdEXT = reinterpret_cast<PFNGLIMPORTMEMORYFDEXTPROC>(
        eglGetProcAddress("glImportMemoryFdEXT"));
    TexStorageMem2DEXT = reinterpret_cast<PFNGLTEXSTORAGEMEM2DEXTPROC>(
        eglGetProcAddress("glTexStorageMem2DEXT"));

    if (!CreateMemoryObjectsEXT || !DeleteMemoryObjectsEXT || !MemoryObjectParameterivEXT ||
        !ImportMemoryFdEXT || !TexStorageMem2DEXT)
    {
      std::cerr << "[consumer_test] OpenGL context missing GL_EXT_memory_object_fd entrypoints\n";
      return false;
    }
    return true;
  }

  ~HeadlessGl()
  {
    if (display != EGL_NO_DISPLAY)
    {
      eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
      if (context != EGL_NO_CONTEXT) eglDestroyContext(display, context);
      eglTerminate(display);
    }
  }
};

bool WritePngRgba(const char *path, const uint8_t *rgba, uint32_t w, uint32_t h)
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
    rows[y] = const_cast<png_bytep>(rgba + static_cast<size_t>(y) * w * 4);
  }
  png_write_image(png, rows.data());
  png_write_end(png, nullptr);
  png_destroy_write_struct(&png, &info);
  std::fclose(fp);
  return true;
}

}  // namespace

int main(int argc, char **argv)
{
  std::string session = gz::ext_render::DefaultSessionName();
  std::string endpoint = gz::ext_render::DefaultZenohEndpoint();
  int timeoutSec = 30;
  uint64_t minFrames = 2;
  std::string dumpPngPath;

  for (int i = 1; i + 1 < argc; ++i)
  {
    if (std::string(argv[i]) == "--session") session = argv[++i];
    else if (std::string(argv[i]) == "--endpoint") endpoint = argv[++i];
    else if (std::string(argv[i]) == "--timeout") timeoutSec = std::stoi(argv[++i]);
    else if (std::string(argv[i]) == "--min-frames") minFrames = std::stoull(argv[++i]);
    else if (std::string(argv[i]) == "--dump-png") dumpPngPath = argv[++i];
  }

  const std::string serviceName = gz::ext_render::GpuIpcServiceName(session);
  const std::string prefix = "gz_ext/" + session;

  gz::ext_render::ZenohNode zenoh;
  if (!zenoh.Open(endpoint, false, 0))
  {
    std::cerr << "[consumer_test] Zenoh open failed\n";
    return 1;
  }

  auto slotPub = zenoh.DeclarePublisher(prefix + "/gui/slot_acquired");
  std::mutex mtx;
  gz::ext_render::FrameReadyWire latest{};
  std::atomic<uint64_t> framesReceived{0};

  zenoh.DeclareSubscriber(
      prefix + "/gui/frame_ready",
      [&](const uint8_t *data, size_t len, bool) {
        if (len < sizeof(gz::ext_render::MsgHeader) + 40) return;
        gz::ext_render::MsgHeader hdr{};
        std::memcpy(&hdr, data, sizeof(hdr));
        if (hdr.magic != gz::ext_render::kProtocolMagic ||
            hdr.msg_type != static_cast<uint16_t>(gz::ext_render::MsgType::FrameReady))
          return;
        gz::ext_render::FrameReadyWire fw{};
        const size_t avail = len - sizeof(hdr);
        std::memcpy(&fw, data + sizeof(hdr), std::min(avail, sizeof(fw)));
        {
          std::lock_guard<std::mutex> lk(mtx);
          latest = fw;
        }
        framesReceived.fetch_add(1, std::memory_order_release);
      });

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeoutSec);
  while (framesReceived.load(std::memory_order_acquire) < minFrames &&
         std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  if (framesReceived.load() == 0)
  {
    std::cerr << "[consumer_test] Timed out waiting for FrameReady from external renderer\n";
    return 2;
  }

  gz::ext_render::FrameReadyWire fw{};
  {
    std::lock_guard<std::mutex> lk(mtx);
    fw = latest;
  }

  const char *backendStr =
      (fw.backend == static_cast<uint8_t>(gz::ext_render::RendererBackend::Blender)) ? "Blender"
                                                                                     : "Bevy";
  std::cout << "[consumer_test] Received " << framesReceived.load() << " FrameReady events ("
            << backendStr << "). Latest: gen=" << fw.generation << " slot=" << fw.slot
            << " size=" << fw.width << "x" << fw.height << " fps=" << fw.fps
            << " render_ms=" << fw.render_ms << " spp=" << fw.sample_count
            << " refining=" << static_cast<int>(fw.refining) << " entities=" << fw.entity_count
            << std::endl;

  if (!gz::ext_render::IsExternalRendererAlive(serviceName))
  {
    std::cerr << "[consumer_test] AF_UNIX ping failed for @" << serviceName << std::endl;
    return 3;
  }

  gz::ext_render::ImportedSwapchainInfo info{};
  if (!gz::ext_render::FetchExternalSwapchain(serviceName, fw.generation, info, 3000))
  {
    std::cerr << "[consumer_test] FetchExternalSwapchain failed\n";
    return 4;
  }

  HeadlessGl gl;
  if (!gl.Init())
  {
    gz::ext_render::ReleaseImportedSwapchain(info);
    return 5;
  }

  while (glGetError() != GL_NO_ERROR) {}

  std::array<GLuint, gz::ext_render::kSwapchainSlots> memObjs{0, 0, 0};
  std::array<GLuint, gz::ext_render::kSwapchainSlots> textures{0, 0, 0};
  const GLint glTiling =
      (info.tiling == GZ_LINUX_TILING_LINEAR) ? GL_LINEAR_TILING_EXT : GL_OPTIMAL_TILING_EXT;

  auto cleanupGl = [&]() {
    for (GLuint t : textures)
    {
      if (t) glDeleteTextures(1, &t);
    }
    for (GLuint m : memObjs)
    {
      if (m) gl.DeleteMemoryObjectsEXT(1, &m);
    }
  };

  for (uint32_t i = 0; i < gz::ext_render::kSwapchainSlots; ++i)
  {
    int dupFd = ::dup(info.linux_fds[i]);
    if (dupFd < 0)
    {
      cleanupGl();
      gz::ext_render::ReleaseImportedSwapchain(info);
      return 6;
    }

    gl.CreateMemoryObjectsEXT(1, &memObjs[i]);
    if (info.dedicated_allocation)
    {
      GLint ded = GL_TRUE;
      gl.MemoryObjectParameterivEXT(memObjs[i], GL_DEDICATED_MEMORY_OBJECT_EXT, &ded);
    }
    gl.ImportMemoryFdEXT(memObjs[i], static_cast<GLuint64>(info.allocation_sizes[i]),
                         GL_HANDLE_TYPE_OPAQUE_FD_EXT, dupFd);
    GLenum err = glGetError();
    if (err != GL_NO_ERROR)
    {
      ::close(dupFd);
      std::cerr << "[consumer_test] glImportMemoryFdEXT failed for slot " << i << " err=0x"
                << std::hex << err << std::dec << std::endl;
      cleanupGl();
      gz::ext_render::ReleaseImportedSwapchain(info);
      return 6;
    }

    glGenTextures(1, &textures[i]);
    glBindTexture(GL_TEXTURE_2D, textures[i]);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_TILING_EXT, glTiling);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    gl.TexStorageMem2DEXT(GL_TEXTURE_2D, 1, GL_RGBA8, static_cast<GLsizei>(info.width),
                          static_cast<GLsizei>(info.height), memObjs[i],
                          static_cast<GLuint64>(info.memory_offsets[i]));
    err = glGetError();
    glBindTexture(GL_TEXTURE_2D, 0);
    if (err != GL_NO_ERROR)
    {
      std::cerr << "[consumer_test] glTexStorageMem2DEXT failed for slot " << i << " err=0x"
                << std::hex << err << std::dec << std::endl;
      cleanupGl();
      gz::ext_render::ReleaseImportedSwapchain(info);
      return 6;
    }
  }

  std::cout << "[consumer_test] Imported all 3 FDs & created 3 GL textures (" << info.width << "x"
            << info.height << ", tiling=" << (info.tiling == GZ_LINUX_TILING_LINEAR ? "LINEAR" : "OPTIMAL")
            << ", gen=" << info.generation << ")\n";

  // Send SlotAcquired ack back to renderer
  {
    gz::ext_render::SlotAcquiredWire ack{info.generation, fw.slot};
    gz::ext_render::PacketBuilder pb;
    pb.Reset(gz::ext_render::MsgType::SlotAcquired, 1);
    pb.AppendPod(ack);
    slotPub->Publish(pb.Finish(), false);
  }

  // Read back active slot directly from imported GL texture
  const uint32_t slot = std::min<uint32_t>(fw.slot, gz::ext_render::kSwapchainSlots - 1);
  std::vector<uint8_t> rgba(static_cast<size_t>(info.width) * info.height * 4);
  glBindTexture(GL_TEXTURE_2D, textures[slot]);
  glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
  glBindTexture(GL_TEXTURE_2D, 0);
  GLenum readErr = glGetError();
  if (readErr != GL_NO_ERROR)
  {
    std::cerr << "[consumer_test] glGetTexImage failed err=0x" << std::hex << readErr << std::dec
              << std::endl;
    cleanupGl();
    gz::ext_render::ReleaseImportedSwapchain(info);
    return 7;
  }

  if (!dumpPngPath.empty())
  {
    if (WritePngRgba(dumpPngPath.c_str(), rgba.data(), info.width, info.height))
    {
      std::cout << "[consumer_test] Dumped imported GL texture to " << dumpPngPath << std::endl;
    }
    else
    {
      std::cerr << "[consumer_test] Failed to dump PNG to " << dumpPngPath << std::endl;
    }
  }

  uint64_t sumR = 0, sumG = 0, sumB = 0;
  uint64_t nonZeroPixels = 0;
  uint8_t minLuma = 255, maxLuma = 0;
  const uint32_t step = 4;
  uint64_t sampled = 0;
  for (uint32_t y = 0; y < info.height; y += step)
  {
    const uint8_t *row = rgba.data() + static_cast<size_t>(y) * info.width * 4;
    for (uint32_t x = 0; x < info.width; x += step)
    {
      uint8_t r = row[x * 4 + 0];
      uint8_t g = row[x * 4 + 1];
      uint8_t b = row[x * 4 + 2];
      sumR += r;
      sumG += g;
      sumB += b;
      if (r || g || b) ++nonZeroPixels;
      uint8_t luma = static_cast<uint8_t>((r + g + b) / 3);
      if (luma < minLuma) minLuma = luma;
      if (luma > maxLuma) maxLuma = luma;
      ++sampled;
    }
  }

  cleanupGl();
  gz::ext_render::ReleaseImportedSwapchain(info);

  std::cout << "[consumer_test] Shared GL/VK slot=" << slot << " meanRGB=(" << (sumR / sampled)
            << "," << (sumG / sampled) << "," << (sumB / sampled) << ") lumaRange=["
            << static_cast<int>(minLuma) << "," << static_cast<int>(maxLuma)
            << "] nonZero=" << nonZeroPixels << "/" << sampled << std::endl;

  if (nonZeroPixels == 0 || maxLuma == minLuma)
  {
    std::cerr << "[consumer_test] Image appears blank or uniform!\n";
    return 8;
  }

  std::cout << "[consumer_test] PASS: Cross-process " << backendStr
            << " -> Vulkan FD -> OpenGL verified!\n";
  return 0;
}

#endif  // __linux__
