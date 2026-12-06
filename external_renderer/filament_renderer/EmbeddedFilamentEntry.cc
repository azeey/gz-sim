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
#include <atomic>
#include <cctype>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#ifndef _WIN32
#include <dlfcn.h>
#endif

#include <utils/Panic.h>

#include <gz/rendering/remote/EmbeddedBackendApi.h>
#include <gz/rendering/remote/RemoteProtocol.hh>

#include "RemoteFilamentServer.hh"

namespace fs = std::filesystem;
namespace proto = gz::rendering::remote;
using namespace gz::ext_render::filament_server;

namespace
{

std::once_flag gPanicHandlerOnce;

void EnsureFilamentPanicHandlerInstalled()
{
  std::call_once(gPanicHandlerOnce, []() {
    ::utils::Panic::setPanicHandler(
        [](void *, ::utils::Panic const &_p) {
          std::cerr << "[gz_embedded_filament] Filament " << _p.getType()
                    << " panic: " << _p.what() << std::endl;
        },
        nullptr);
  });
}

std::string ToLowerStr(std::string _s)
{
  for (char &c : _s)
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return _s;
}

bool ParseQualityTier(const std::string &_s, proto::QualityTier &_out)
{
  const std::string l = ToLowerStr(_s);
  if (l == "low" || l == "fast" || l == "0")
  {
    _out = proto::QualityTier::Low;
    return true;
  }
  if (l == "medium" || l == "med" || l == "1")
  {
    _out = proto::QualityTier::Medium;
    return true;
  }
  if (l == "high" || l == "2")
  {
    _out = proto::QualityTier::High;
    return true;
  }
  if (l == "ultra" || l == "3")
  {
    _out = proto::QualityTier::Ultra;
    return true;
  }
  return false;
}

// Lightweight flat JSON object parser for embedded start() config_json.
struct JsonField
{
  enum class Type { Null, Bool, Num, Str };
  Type type = Type::Null;
  bool b = false;
  double num = 0.0;
  std::string str;
};

class SimpleConfigJsonParser
{
 public:
  SimpleConfigJsonParser(const char *_s, size_t _len) : p_(_s), end_(_s + _len)
  {
  }

  bool Parse(std::unordered_map<std::string, JsonField> &_out)
  {
    this->SkipWs();
    if (this->p_ >= this->end_ || *this->p_ != '{')
      return false;
    ++this->p_;
    this->SkipWs();
    if (this->p_ < this->end_ && *this->p_ == '}')
    {
      ++this->p_;
      return true;
    }
    while (this->p_ < this->end_)
    {
      this->SkipWs();
      std::string key;
      if (!this->ParseStr(key))
        return false;
      this->SkipWs();
      if (this->p_ >= this->end_ || *this->p_ != ':')
        return false;
      ++this->p_;
      this->SkipWs();
      JsonField val;
      if (!this->ParseValue(val))
        return false;
      _out[std::move(key)] = std::move(val);
      this->SkipWs();
      if (this->p_ < this->end_ && *this->p_ == ',')
      {
        ++this->p_;
        continue;
      }
      if (this->p_ < this->end_ && *this->p_ == '}')
      {
        ++this->p_;
        return true;
      }
      return false;
    }
    return false;
  }

 private:
  void SkipWs()
  {
    while (this->p_ < this->end_ &&
           (*this->p_ == ' ' || *this->p_ == '\t' || *this->p_ == '\r' ||
            *this->p_ == '\n'))
    {
      ++this->p_;
    }
  }

  bool ParseStr(std::string &_out)
  {
    if (this->p_ >= this->end_ || *this->p_ != '"')
      return false;
    ++this->p_;
    _out.clear();
    while (this->p_ < this->end_ && *this->p_ != '"')
    {
      if (*this->p_ == '\\' && this->p_ + 1 < this->end_)
      {
        ++this->p_;
        const char esc = *this->p_++;
        switch (esc)
        {
          case '"': _out.push_back('"'); break;
          case '\\': _out.push_back('\\'); break;
          case '/': _out.push_back('/'); break;
          case 'n': _out.push_back('\n'); break;
          case 'r': _out.push_back('\r'); break;
          case 't': _out.push_back('\t'); break;
          case 'u':
            if (this->end_ - this->p_ >= 4)
              this->p_ += 4;
            _out.push_back('?');
            break;
          default: _out.push_back(esc); break;
        }
      }
      else
      {
        _out.push_back(*this->p_++);
      }
    }
    if (this->p_ >= this->end_ || *this->p_ != '"')
      return false;
    ++this->p_;
    return true;
  }

  bool SkipCompound(char _open, char _close)
  {
    int depth = 0;
    while (this->p_ < this->end_)
    {
      const char c = *this->p_;
      if (c == '"')
      {
        std::string dummy;
        if (!this->ParseStr(dummy))
          return false;
        continue;
      }
      ++this->p_;
      if (c == _open)
        ++depth;
      else if (c == _close)
      {
        --depth;
        if (depth == 0)
          return true;
      }
    }
    return false;
  }

  bool ParseValue(JsonField &_out)
  {
    if (this->p_ >= this->end_)
      return false;
    const char c = *this->p_;
    if (c == '"')
    {
      _out.type = JsonField::Type::Str;
      return this->ParseStr(_out.str);
    }
    if (c == 't' && this->end_ - this->p_ >= 4 &&
        std::memcmp(this->p_, "true", 4) == 0)
    {
      this->p_ += 4;
      _out.type = JsonField::Type::Bool;
      _out.b = true;
      return true;
    }
    if (c == 'f' && this->end_ - this->p_ >= 5 &&
        std::memcmp(this->p_, "false", 5) == 0)
    {
      this->p_ += 5;
      _out.type = JsonField::Type::Bool;
      _out.b = false;
      return true;
    }
    if (c == 'n' && this->end_ - this->p_ >= 4 &&
        std::memcmp(this->p_, "null", 4) == 0)
    {
      this->p_ += 4;
      _out.type = JsonField::Type::Null;
      return true;
    }
    if (c == '{')
    {
      _out.type = JsonField::Type::Null;
      return this->SkipCompound('{', '}');
    }
    if (c == '[')
    {
      _out.type = JsonField::Type::Null;
      return this->SkipCompound('[', ']');
    }
    if (c == '-' || (c >= '0' && c <= '9'))
    {
      char *np = nullptr;
      _out.num = std::strtod(this->p_, &np);
      if (!np || np == this->p_)
        return false;
      this->p_ = np;
      _out.type = JsonField::Type::Num;
      return true;
    }
    return false;
  }

  const char *p_ = nullptr;
  const char *end_ = nullptr;
};

std::string ResolveMaterialsDir(const std::string &_requested)
{
  std::error_code ec;
  if (!_requested.empty() && fs::is_directory(_requested, ec))
    return _requested;

  if (const char *env = std::getenv("GZ_FILAMENT_MATERIALS_DIR");
      env && env[0] != '\0' && fs::is_directory(env, ec))
  {
    return env;
  }

#ifdef FILAMENT_MATERIALS_DIR
  if (fs::is_directory(FILAMENT_MATERIALS_DIR, ec))
    return FILAMENT_MATERIALS_DIR;
#endif

#ifndef _WIN32
  Dl_info info{};
  if (::dladdr(reinterpret_cast<const void *>(&ResolveMaterialsDir), &info) != 0 &&
      info.dli_fname && info.dli_fname[0] != '\0')
  {
    const fs::path libDir = fs::weakly_canonical(info.dli_fname, ec).parent_path();
    for (const fs::path &cand : {
             libDir / "filament_materials",
             libDir.parent_path() / "share" / "gz" / "filament_materials",
             libDir.parent_path() / "filament_materials"})
    {
      if (fs::is_directory(cand, ec))
        return cand.string();
    }
  }
#endif
  return _requested;
}

struct EmbeddedFilamentInstance
{
  std::atomic<bool> stopFlag{false};
  std::mutex serverPtrMtx;
  RemoteFilamentServer *liveServer = nullptr;

  std::mutex initMtx;
  std::condition_variable initCv;
  bool initDone = false;
  bool initOk = false;

  std::thread workerThread;
};

void *EmbeddedFilamentStart(
    const char *_configJson,
    const gz_inproc_api_t *_inprocApi)
{
  if (!_inprocApi ||
      _inprocApi->api_version != GZ_INPROC_API_VERSION ||
      _inprocApi->struct_size < sizeof(gz_inproc_api_t))
  {
    std::cerr << "[gz_embedded_filament] Invalid gz_inproc_api_t vtable"
              << std::endl;
    return nullptr;
  }

  EnsureFilamentPanicHandlerInstalled();

  FilamentServerOptions opts;
  opts.inprocApi = _inprocApi;
  opts.enableDefaultViewport = false;
  opts.clientTimeoutSec = 0.0;  // Embedded workers stay attached for engine lifetime

  if (_configJson && _configJson[0] != '\0')
  {
    std::unordered_map<std::string, JsonField> cfg;
    SimpleConfigJsonParser parser(_configJson, std::strlen(_configJson));
    if (parser.Parse(cfg))
    {
      auto getStr = [&](const char *_k, std::string &_dst) {
        if (auto it = cfg.find(_k);
            it != cfg.end() && it->second.type == JsonField::Type::Str &&
            !it->second.str.empty())
        {
          _dst = it->second.str;
        }
      };
      auto getBool = [&](const char *_k, bool &_dst) -> bool {
        if (auto it = cfg.find(_k);
            it != cfg.end() && it->second.type == JsonField::Type::Bool)
        {
          _dst = it->second.b;
          return true;
        }
        return false;
      };
      auto getNum = [&](const char *_k, double &_dst) -> bool {
        if (auto it = cfg.find(_k);
            it != cfg.end() && it->second.type == JsonField::Type::Num)
        {
          _dst = it->second.num;
          return true;
        }
        return false;
      };

      getStr("session", opts.session);
      getStr("endpoint", opts.endpoint);
      getStr("backend", opts.engineOpts.backend);
      getStr("env_map", opts.engineOpts.envMapPath);
      getStr("materials_dir", opts.engineOpts.materialsDir);

      std::string qualStr;
      getStr("quality", qualStr);
      if (!qualStr.empty())
        ParseQualityTier(qualStr, opts.engineOpts.quality);

      getBool("is_sensor_worker", opts.isSensorWorker);
      double widx = 0.0;
      if (getNum("worker_index", widx) && widx >= 0.0)
        opts.workerIndex = static_cast<uint32_t>(widx);

      double iblLux = 0.0;
      if (getNum("ibl_intensity", iblLux))
      {
        opts.engineOpts.hasIblIntensityOverride = true;
        opts.engineOpts.iblIntensityLux = static_cast<float>(iblLux);
      }

      double expEv = 0.0;
      if (getNum("exposure_ev", expEv))
      {
        opts.engineOpts.hasExposureOverride = true;
        opts.engineOpts.exposureEv = static_cast<float>(expEv);
      }

      bool giVal = true;
      if (getBool("gi", giVal))
      {
        opts.engineOpts.hasGiOverride = true;
        opts.engineOpts.giOverride = giVal;
      }

      bool bloomVal = true;
      if (getBool("bloom", bloomVal))
      {
        opts.engineOpts.hasBloomOverride = true;
        opts.engineOpts.bloomOverride = bloomVal;
      }

      getBool("no_default_ibl", opts.engineOpts.noDefaultIbl);

      double fpsVal = 0.0;
      if (getNum("target_fps", fpsVal) && fpsVal >= 0.0)
        opts.targetFps = fpsVal;

      bool verboseVal = false;
      if (getBool("verbose", verboseVal))
      {
        opts.verbose = verboseVal;
        opts.engineOpts.verbose = verboseVal;
      }
    }
    else
    {
      std::cerr << "[gz_embedded_filament] Warning: failed to parse config_json; "
                   "using defaults"
                << std::endl;
    }
  }

  opts.engineOpts.materialsDir = ResolveMaterialsDir(opts.engineOpts.materialsDir);
  opts.engineOpts.isSensorWorker = opts.isSensorWorker;

  auto *inst = new EmbeddedFilamentInstance();

  inst->workerThread = std::thread([inst, opts = std::move(opts)]() mutable {
    auto cleanupOnException = [inst](const char *_msg) {
      std::cerr << "[gz_embedded_filament] Worker thread exception: " << _msg
                << std::endl;
      {
        std::lock_guard<std::mutex> lk(inst->serverPtrMtx);
        inst->liveServer = nullptr;
      }
      {
        std::lock_guard<std::mutex> lk(inst->initMtx);
        if (!inst->initDone)
        {
          inst->initOk = false;
          inst->initDone = true;
          inst->initCv.notify_one();
        }
      }
    };
    try
    {
      auto server = std::make_unique<RemoteFilamentServer>(std::move(opts));
      const bool ok = server->Init();
      {
        if (ok)
        {
          std::lock_guard<std::mutex> lk(inst->serverPtrMtx);
          inst->liveServer = server.get();
        }
        std::lock_guard<std::mutex> lk(inst->initMtx);
        inst->initOk = ok;
        inst->initDone = true;
      }
      inst->initCv.notify_one();

      if (ok)
      {
        (void)server->Run(inst->stopFlag);
        {
          std::lock_guard<std::mutex> lk(inst->serverPtrMtx);
          inst->liveServer = nullptr;
        }
        server->Shutdown();
      }
      server.reset();
    }
    catch (const std::exception &_e)
    {
      cleanupOnException(_e.what());
    }
    catch (...)
    {
      cleanupOnException("unknown non-std exception");
    }
  });

  {
    std::unique_lock<std::mutex> lk(inst->initMtx);
    inst->initCv.wait(lk, [inst]() { return inst->initDone; });
  }

  if (!inst->initOk)
  {
    if (inst->workerThread.joinable())
      inst->workerThread.join();
    delete inst;
    return nullptr;
  }

  return static_cast<void *>(inst);
}

void EmbeddedFilamentStop(void *_handle)
{
  if (!_handle)
    return;
  auto *inst = static_cast<EmbeddedFilamentInstance *>(_handle);
  inst->stopFlag.store(true, std::memory_order_release);
  {
    std::lock_guard<std::mutex> lk(inst->serverPtrMtx);
    if (inst->liveServer)
      inst->liveServer->RequestStop();
  }
  if (inst->workerThread.joinable())
    inst->workerThread.join();
  delete inst;
}

const gz_embedded_renderer_v1_t kEmbeddedFilamentApi = {
    GZ_EMBEDDED_RENDERER_ABI_VERSION,
    sizeof(gz_embedded_renderer_v1_t),
    "filament",
    &EmbeddedFilamentStart,
    &EmbeddedFilamentStop,
};

}  // namespace

extern "C" GZ_RENDERING_REMOTE_C_API const gz_embedded_renderer_v1_t *
gz_embedded_renderer_get_api(void)
{
  return &kEmbeddedFilamentApi;
}
