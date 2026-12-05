/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#include "RemoteOgre2Server.hh"

#include <atomic>
#include <cmath>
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

void PrintUsage(const char *_argv0)
{
  std::cout
      << "Usage: " << _argv0 << " [options]\n"
      << "  --session <name>               Session name (default: "
         "GZ_RENDERING_REMOTE_SESSION or 'default')\n"
      << "  --endpoint <zenoh_ep>          Zenoh listen endpoint (default: "
         "tcp/127.0.0.1:17447)\n"
      << "  --width <px>                   Default viewport width (default: "
         "1280)\n"
      << "  --height <px>                  Default viewport height (default: "
         "720)\n"
      << "  --target-fps <hz>              Viewport FPS cap (0 = unthrottled, "
         "default: 60)\n"
      << "  --backend <metal|opengl|vulkan> Ogre2 render backend (default: "
         "metal on macOS, opengl on Linux)\n"
      << "  --headless                     Enable headless EGL mode (Linux "
         "OpenGL)\n"
      << "  --default-viewport             Create a default camera_id=0 SHM "
         "viewport at startup\n"
      << "  --camera-pose x y z r p yaw    Initial default viewport camera "
         "pose\n"
      << "  --camera-hfov <rad_or_deg>     Initial default viewport horizontal "
         "FOV\n"
      << "  --client-timeout <sec>         Idle GUI client GC timeout in "
         "seconds (0 = disabled, default: 600)\n"
      << "  --screenshot-path <png>        Save a viewport PNG screenshot "
         "after N frames\n"
      << "  --screenshot-after-frames <n>  Viewport frame count at which to "
         "save screenshot\n"
      << "  --max-frames <n>               Exit after rendering N viewport "
         "frames\n"
      << "  --verbose                      Enable verbose protocol/lifecycle "
         "logging\n";
}

}  // namespace

int main(int argc, char **argv)
{
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);

  gz::ext_render::remote_server::ServerOptions opts;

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
    else if (arg == "--target-fps" && i + 1 < argc)
    {
      opts.targetFps = std::stod(argv[++i]);
    }
    else if (arg == "--backend" && i + 1 < argc)
    {
      opts.backend = argv[++i];
    }
    else if (arg == "--headless")
    {
      opts.headless = true;
    }
    else if (arg == "--default-viewport")
    {
      opts.enableDefaultViewport = true;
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
      if (v > 3.2)
        v = v * M_PI / 180.0;
      opts.cameraHfov = v;
    }
    else if (arg == "--client-timeout" && i + 1 < argc)
    {
      opts.clientTimeoutSec = std::stod(argv[++i]);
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
    else if (arg == "--verbose" || arg == "-v")
    {
      opts.verbose = true;
    }
    else
    {
      std::cerr << "[gz_remote_ogre2_server] Unknown argument: " << arg
                << std::endl;
      PrintUsage(argv[0]);
      return 1;
    }
  }

  gz::ext_render::remote_server::RemoteOgre2Server server(opts);
  if (!server.Init())
  {
    std::cerr << "[gz_remote_ogre2_server] Initialization failed" << std::endl;
    return 1;
  }

  const int rc = server.Run(gStop);
  server.Shutdown();
  return rc;
}
