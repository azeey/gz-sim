#include "Ogre2ExternalRenderer.hh"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>

namespace
{

std::atomic<bool> gStop{false};

void OnSignal(int)
{
  gStop.store(true, std::memory_order_release);
}

void PrintUsage(const char *argv0)
{
  std::cout << "Usage: " << argv0 << " [options]\n"
            << "  --session <name>               Session name (default: GZ_EXT_RENDER_SESSION or 'default')\n"
            << "  --endpoint <zenoh_ep>          Zenoh listen endpoint (default: tcp/127.0.0.1:17447)\n"
            << "  --width <px>                   Initial viewport width (default: 1280)\n"
            << "  --height <px>                  Initial viewport height (default: 720)\n"
            << "  --camera-pose x y z r p yaw    Initial Gazebo Z-up camera pose\n"
            << "  --camera-hfov <rad_or_deg>     Initial horizontal FOV\n"
            << "  --headless                     Force Ogre2 headless EGL mode\n"
            << "  --no-viewport                  Run sensors only without viewport swapchain\n"
            << "  --target-fps <hz>              Viewport FPS cap (0 = unthrottled, default: 60)\n"
            << "  --screenshot-path <png>        Save a PNG screenshot after N frames\n"
            << "  --screenshot-after-frames <n>  Frame index at which to save screenshot\n"
            << "  --max-frames <n>               Exit after rendering N frames\n";
}

}  // namespace

int main(int argc, char **argv)
{
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);

  gz::ext_render::ogre2::RendererOptions opts;

  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help")
    {
      PrintUsage(argv[0]);
      return 0;
    }
    else if (arg == "--session" && i + 1 < argc)
    {
      opts.session = argv[++i];
    }
    else if (arg == "--endpoint" && i + 1 < argc)
    {
      opts.endpoint = argv[++i];
    }
    else if (arg == "--width" && i + 1 < argc)
    {
      opts.width = static_cast<uint32_t>(std::stoul(argv[++i]));
    }
    else if (arg == "--height" && i + 1 < argc)
    {
      opts.height = static_cast<uint32_t>(std::stoul(argv[++i]));
    }
    else if (arg == "--camera-pose" && i + 6 < argc)
    {
      const double x = std::stod(argv[++i]);
      const double y = std::stod(argv[++i]);
      const double z = std::stod(argv[++i]);
      const double r = std::stod(argv[++i]);
      const double p = std::stod(argv[++i]);
      const double yaw = std::stod(argv[++i]);
      opts.cameraPose.Set(x, y, z, r, p, yaw);
      opts.hasCameraPose = true;
    }
    else if (arg == "--camera-hfov" && i + 1 < argc)
    {
      double v = std::stod(argv[++i]);
      if (v > 3.2) v = v * 3.14159265358979323846 / 180.0;
      opts.cameraHfov = static_cast<float>(v);
    }
    else if (arg == "--headless")
    {
      opts.headless = true;
    }
    else if (arg == "--no-viewport")
    {
      opts.noViewport = true;
    }
    else if (arg == "--target-fps" && i + 1 < argc)
    {
      opts.targetFps = std::stod(argv[++i]);
    }
    else if (arg == "--screenshot-path" && i + 1 < argc)
    {
      opts.screenshotPath = argv[++i];
    }
    else if (arg == "--screenshot-after-frames" && i + 1 < argc)
    {
      opts.screenshotAfterFrames = std::stoull(argv[++i]);
    }
    else if (arg == "--max-frames" && i + 1 < argc)
    {
      opts.maxFrames = std::stoull(argv[++i]);
    }
  }

  gz::ext_render::ogre2::Ogre2ExternalRenderer renderer(opts);
  if (!renderer.Init())
  {
    std::cerr << "[gz_ogre2_renderer] Initialization failed" << std::endl;
    return 1;
  }

  const int rc = renderer.Run(gStop);
  renderer.Shutdown();
  return rc;
}
