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
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <utils/Panic.h>

#include "RemoteFilamentServer.hh"

namespace fs = std::filesystem;
namespace proto = gz::rendering::remote;

namespace
{

std::atomic<bool> gStopFlag{false};

void SignalHandler(int)
{
  gStopFlag.store(true, std::memory_order_release);
}

std::string ToLower(std::string _s)
{
  std::transform(_s.begin(), _s.end(), _s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return _s;
}

bool ParseQualityTier(const std::string &_raw, proto::QualityTier &_out)
{
  const std::string s = ToLower(_raw);
  if (s == "low" || s == "0" || s == "fast")
  {
    _out = proto::QualityTier::Low;
    return true;
  }
  if (s == "medium" || s == "med" || s == "1" || s == "strict")
  {
    _out = proto::QualityTier::Medium;
    return true;
  }
  if (s == "high" || s == "2" || s == "default" || s == "ssao")
  {
    _out = proto::QualityTier::High;
    return true;
  }
  if (s == "ultra" || s == "3" || s == "max")
  {
    _out = proto::QualityTier::Ultra;
    return true;
  }
  return false;
}

bool ParseOnOff(const std::string &_raw, bool &_out)
{
  const std::string s = ToLower(_raw);
  if (s == "on" || s == "1" || s == "true" || s == "yes")
  {
    _out = true;
    return true;
  }
  if (s == "off" || s == "0" || s == "false" || s == "no")
  {
    _out = false;
    return true;
  }
  return false;
}

bool ParsePose6(const std::string &_raw, gz::math::Pose3d &_out)
{
  std::string norm = _raw;
  for (char &c : norm)
    if (c == ',')
      c = ' ';
  std::istringstream iss(norm);
  double v[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  for (int i = 0; i < 6; ++i)
  {
    if (!(iss >> v[i]))
      return false;
  }
  _out.Set(v[0], v[1], v[2], v[3], v[4], v[5]);
  return true;
}

bool ParseRectLight(
    const std::string &_raw,
    gz::ext_render::filament_server::CliRectLightSpec &_out)
{
  std::string norm = _raw;
  for (char &c : norm)
    if (c == ',')
      c = ' ';
  std::istringstream iss(norm);
  double v[13] = {};
  for (int i = 0; i < 13; ++i)
  {
    if (!(iss >> v[i]))
      return false;
  }
  _out.pose.Set(v[0], v[1], v[2], v[3], v[4], v[5]);
  _out.width = static_cast<float>(v[6]);
  _out.height = static_cast<float>(v[7]);
  _out.r = static_cast<float>(v[8]);
  _out.g = static_cast<float>(v[9]);
  _out.b = static_cast<float>(v[10]);
  _out.intensity = static_cast<float>(v[11]);
  _out.range = static_cast<float>(v[12]);
  return true;
}

void PrintUsage(const char *_prog)
{
  std::cout
      << "Usage: " << _prog << " [options]\n\n"
      << "Native Google Filament Wire Protocol v2 External Renderer Server\n"
      << "(Metal on macOS, Vulkan/OpenGL on Linux; Tier 1 CPU SHM Viewport\n"
      << "Rings + Zero-Copy IOSurface/POSIX-SHM Sensor Buffer Rings +\n"
      << "Single-Frame Batched Sensors + Multi-Threaded 2-Level SAH BVH)\n\n"
      << "Options:\n"
      << "  --session <name>            Zenoh session name (default: default)\n"
      << "  --endpoint <uri>            Zenoh listen endpoint (default: tcp/127.0.0.1:17447)\n"
      << "  --backend <api>             Graphics API: metal | vulkan | opengl\n"
      << "  --quality <tier>            Quality tier: low | medium | high | ultra (default: high)\n"
      << "  --preset <name>             Alias for --quality\n"
      << "  --env-map <path.hdr|none>   Runtime HDRI equirectangular map (.hdr/.png)\n"
      << "  --ibl-hdr <path.hdr>        Alias for --env-map\n"
      << "  --ibl-intensity <lux>       IBL illuminance in lux (default: 1000)\n"
      << "  --exposure-ev <ev100>       Physical camera EV100 exposure (default: 9.7)\n"
      << "  --no-default-ibl            Disable procedural studio IBL when no HDRI is set\n"
      << "  --gi <on|off>               Toggle GTAO bent normals + SSCT contact shadows\n"
      << "  --bloom <on|off>            Toggle HDR bloom\n"
      << "  --rect-light <13 csv>       Add rect area light: x,y,z,r,p,y,w,h,R,G,B,intensity,range\n"
      << "  --width <px>                Default viewport width (default: 1280)\n"
      << "  --height <px>               Default viewport height (default: 720)\n"
      << "  --target-fps <fps>          Target viewport FPS, 0=unthrottled (default: 60)\n"
      << "  --client-timeout <sec>      Idle overlay client GC timeout, 0=off (default: 600)\n"
      << "  --default-viewport          Create default SHM viewport (cam 0) on startup\n"
      << "  --camera-pose <6 floats>    Default viewport camera pose \"x y z r p y\"\n"
      << "  --camera-hfov <rad|deg>     Default viewport horizontal FOV (default: 1.0472)\n"
      << "  --screenshot <path.png>     Save viewport PNG screenshot after N frames\n"
      << "  --screenshot-after-frames N Frame count before saving screenshot\n"
      << "  --exit-after-screenshot     Exit cleanly after saving screenshot\n"
      << "  --max-frames <N>            Stop after N rendered viewport frames\n"
      << "  --materials-dir <dir>       Directory containing compiled .filamat files\n"
      << "  --verbose                   Enable verbose diagnostic logging\n"
      << "  -h, --help                  Show this help\n";
}

}  // namespace

int main(int argc, char **argv)
{
  gz::ext_render::filament_server::FilamentServerOptions opts;

#ifdef FILAMENT_MATERIALS_DIR
  opts.engineOpts.materialsDir = FILAMENT_MATERIALS_DIR;
#endif
  if (const char *envMat = std::getenv("GZ_FILAMENT_MATERIALS_DIR");
      envMat && envMat[0] != '\0')
  {
    opts.engineOpts.materialsDir = envMat;
  }
  if (const char *envQ = std::getenv("GZ_FILAMENT_QUALITY");
      envQ && envQ[0] != '\0')
  {
    ParseQualityTier(envQ, opts.engineOpts.quality);
  }

  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    auto needVal = [&](const char *_flag) -> const char * {
      if (i + 1 >= argc)
      {
        std::cerr << "Error: " << _flag << " requires an argument\n";
        std::exit(2);
      }
      return argv[++i];
    };

    if (arg == "-h" || arg == "--help")
    {
      PrintUsage(argv[0]);
      return 0;
    }
    else if (arg == "--session")
    {
      opts.session = needVal("--session");
    }
    else if (arg == "--endpoint")
    {
      opts.endpoint = needVal("--endpoint");
    }
    else if (arg == "--backend")
    {
      opts.engineOpts.backend = ToLower(needVal("--backend"));
    }
    else if (arg == "--quality" || arg == "--quality-preset" || arg == "--preset")
    {
      const std::string val = needVal(arg.c_str());
      if (!ParseQualityTier(val, opts.engineOpts.quality))
      {
        std::cerr << "Error: unknown quality tier '" << val
                  << "' (expected low|medium|high|ultra)\n";
        return 2;
      }
    }
    else if (arg == "--env-map" || arg == "--ibl-hdr")
    {
      const std::string val = needVal(arg.c_str());
      const std::string low = ToLower(val);
      if (low == "none" || low == "off")
      {
        opts.engineOpts.noDefaultIbl = true;
        opts.engineOpts.envMapPath.clear();
      }
      else if (low == "auto")
      {
        opts.engineOpts.noDefaultIbl = false;
        opts.engineOpts.envMapPath.clear();
      }
      else
      {
        opts.engineOpts.envMapPath = val;
      }
    }
    else if (arg == "--ibl-intensity")
    {
      opts.engineOpts.iblIntensityLux = std::stof(needVal("--ibl-intensity"));
      opts.engineOpts.hasIblIntensityOverride = true;
    }
    else if (arg == "--exposure-ev")
    {
      opts.engineOpts.exposureEv = std::stof(needVal("--exposure-ev"));
      opts.engineOpts.hasExposureOverride = true;
    }
    else if (arg == "--no-default-ibl")
    {
      opts.engineOpts.noDefaultIbl = true;
    }
    else if (arg == "--gi")
    {
      bool b = true;
      const std::string val = needVal("--gi");
      if (!ParseOnOff(val, b))
      {
        std::cerr << "Error: --gi expects on|off, got '" << val << "'\n";
        return 2;
      }
      opts.engineOpts.hasGiOverride = true;
      opts.engineOpts.giOverride = b;
    }
    else if (arg == "--bloom")
    {
      bool b = true;
      const std::string val = needVal("--bloom");
      if (!ParseOnOff(val, b))
      {
        std::cerr << "Error: --bloom expects on|off, got '" << val << "'\n";
        return 2;
      }
      opts.engineOpts.hasBloomOverride = true;
      opts.engineOpts.bloomOverride = b;
    }
    else if (arg == "--rect-light")
    {
      gz::ext_render::filament_server::CliRectLightSpec rl;
      const std::string val = needVal("--rect-light");
      if (!ParseRectLight(val, rl))
      {
        std::cerr << "Error: --rect-light expects 13 comma-separated floats\n";
        return 2;
      }
      opts.rectLights.push_back(rl);
    }
    else if (arg == "--width")
    {
      opts.width = static_cast<uint32_t>(std::stoul(needVal("--width")));
    }
    else if (arg == "--height")
    {
      opts.height = static_cast<uint32_t>(std::stoul(needVal("--height")));
    }
    else if (arg == "--target-fps" || arg == "--fps")
    {
      opts.targetFps = std::stod(needVal(arg.c_str()));
    }
    else if (arg == "--client-timeout")
    {
      opts.clientTimeoutSec = std::stod(needVal("--client-timeout"));
    }
    else if (arg == "--default-viewport" || arg == "--enable-default-viewport")
    {
      opts.enableDefaultViewport = true;
    }
    else if (arg == "--camera-pose")
    {
      const std::string first = needVal("--camera-pose");
      if (first.find(' ') != std::string::npos ||
          first.find(',') != std::string::npos)
      {
        if (!ParsePose6(first, opts.cameraPose))
        {
          std::cerr << "Error: invalid --camera-pose '" << first << "'\n";
          return 2;
        }
      }
      else if (i + 5 < argc)
      {
        opts.cameraPose.Set(
            std::stod(first), std::stod(argv[i + 1]), std::stod(argv[i + 2]),
            std::stod(argv[i + 3]), std::stod(argv[i + 4]),
            std::stod(argv[i + 5]));
        i += 5;
      }
      else
      {
        std::cerr << "Error: --camera-pose requires \"x y z r p y\" or 6 floats\n";
        return 2;
      }
      opts.hasCameraPose = true;
    }
    else if (arg == "--camera-hfov" || arg == "--hfov")
    {
      double v = std::stod(needVal(arg.c_str()));
      if (v > 3.15)
        v = GZ_DTOR(v);
      opts.cameraHfov = v;
    }
    else if (arg == "--screenshot" || arg == "--screenshot-path")
    {
      opts.screenshotPath = needVal(arg.c_str());
      if (opts.screenshotAfterFrames == 0)
        opts.screenshotAfterFrames = 5;
    }
    else if (arg == "--screenshot-after-frames")
    {
      opts.screenshotAfterFrames =
          static_cast<uint64_t>(std::stoull(needVal("--screenshot-after-frames")));
    }
    else if (arg == "--exit-after-screenshot")
    {
      opts.exitAfterScreenshot = true;
    }
    else if (arg == "--max-frames")
    {
      opts.maxFrames =
          static_cast<uint64_t>(std::stoull(needVal("--max-frames")));
    }
    else if (arg == "--materials-dir")
    {
      opts.engineOpts.materialsDir = needVal("--materials-dir");
    }
    else if (arg == "--verbose" || arg == "-v")
    {
      opts.verbose = true;
    }
    else if (arg == "--headless")
    {
      // Filament runs headlessly natively; accepted for CLI compatibility
    }
    else
    {
      std::cerr << "Warning: ignoring unknown option '" << arg << "'\n";
    }
  }

  // Fallback materials directory relative to executable location
  if (opts.engineOpts.materialsDir.empty() ||
      !fs::is_directory(opts.engineOpts.materialsDir))
  {
    std::error_code ec;
    const fs::path exeDir = fs::weakly_canonical(argv[0], ec).parent_path();
    const fs::path beside = exeDir / "filament_materials";
    if (fs::is_directory(beside, ec))
      opts.engineOpts.materialsDir = beside.string();
  }

  ::utils::Panic::setPanicHandler(
      [](void *, ::utils::Panic const &_p) {
        std::cerr << "[gz_remote_filament_server] Filament " << _p.getType()
                  << " panic: " << _p.what() << std::endl;
      },
      nullptr);

  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  try
  {
    gz::ext_render::filament_server::RemoteFilamentServer server(std::move(opts));
    if (!server.Init())
      return 1;

    const int rc = server.Run(gStopFlag);
    server.Shutdown();
    return rc;
  }
  catch (const std::exception &_e)
  {
    std::cerr << "[gz_remote_filament_server] Unhandled exception: "
              << _e.what() << std::endl;
    return 1;
  }
}
