#ifndef GZ_WASM_TRANSPORT_SHIM_HH_
#define GZ_WASM_TRANSPORT_SHIM_HH_

#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

namespace gz
{
namespace transport
{
namespace wasm
{

#ifdef __EMSCRIPTEN__
inline void EmPortPostJson(const char *_jsonStr)
{
  EM_ASM({
    var fn = (typeof globalThis !== 'undefined' && globalThis.__gzPostPortJson);
    if (typeof fn === 'function') {
      fn(UTF8ToString($0));
    }
  }, _jsonStr);
}

inline void EmPortPostRgbFrame(
    const char *_topicStr,
    const char *_msgTypeStr,
    uint32_t _width,
    uint32_t _height,
    const char *_pixelFmtStr,
    const uint8_t *_dataPtr,
    uint32_t _byteLen)
{
  EM_ASM({
    var fn = (typeof globalThis !== 'undefined' && globalThis.__gzPostRgbFrame);
    if (typeof fn === 'function') {
      var len = $6 >>> 0;
      var copy = new Uint8Array(len);
      copy.set(HEAPU8.subarray($5 >>> 0, ($5 >>> 0) + len));
      fn(UTF8ToString($0), UTF8ToString($1),
         $2 >>> 0, $3 >>> 0, UTF8ToString($4), copy);
    }
  }, _topicStr, _msgTypeStr, _width, _height, _pixelFmtStr, _dataPtr, _byteLen);
}

inline void EmPortPostDepthFrame(
    const char *_topicStr,
    const char *_msgTypeStr,
    uint32_t _width,
    uint32_t _height,
    float _minDepth,
    float _maxDepth,
    const float *_dataPtr,
    uint32_t _floatCount)
{
  EM_ASM({
    var fn = (typeof globalThis !== 'undefined' && globalThis.__gzPostDepthFrame);
    if (typeof fn === 'function') {
      var cnt = $7 >>> 0;
      var copy = new Float32Array(cnt);
      var start = ($6 >>> 0) >>> 2;
      copy.set(HEAPF32.subarray(start, start + cnt));
      fn(UTF8ToString($0), UTF8ToString($1),
         $2 >>> 0, $3 >>> 0, $4, $5, copy);
    }
  }, _topicStr, _msgTypeStr, _width, _height,
     static_cast<double>(_minDepth), static_cast<double>(_maxDepth),
     _dataPtr, _floatCount);
}

inline void EmPortPostLidarFrame(
    const char *_topicStr,
    const char *_msgTypeStr,
    uint32_t _width,
    uint32_t _height,
    float _hMin,
    float _hMax,
    float _vMin,
    float _vMax,
    float _rangeMin,
    float _rangeMax,
    const float *_rangesPtr,
    uint32_t _rangesCount,
    const float *_pointsPtr,
    uint32_t _pointsFloatCount)
{
  EM_ASM({
    var fn = (typeof globalThis !== 'undefined' && globalThis.__gzPostLidarFrame);
    if (typeof fn === 'function') {
      var rCnt = $11 >>> 0;
      var ranges = null;
      if ($10 && rCnt > 0) {
        ranges = new Float32Array(rCnt);
        var rs = ($10 >>> 0) >>> 2;
        ranges.set(HEAPF32.subarray(rs, rs + rCnt));
      }
      var pCnt = $13 >>> 0;
      var points = null;
      if ($12 && pCnt > 0) {
        points = new Float32Array(pCnt);
        var ps = ($12 >>> 0) >>> 2;
        points.set(HEAPF32.subarray(ps, ps + pCnt));
      }
      fn(UTF8ToString($0), UTF8ToString($1),
         $2 >>> 0, $3 >>> 0, $4, $5, $6, $7, $8, $9,
         ranges, points);
    }
  }, _topicStr, _msgTypeStr, _width, _height,
     static_cast<double>(_hMin), static_cast<double>(_hMax),
     static_cast<double>(_vMin), static_cast<double>(_vMax),
     static_cast<double>(_rangeMin), static_cast<double>(_rangeMax),
     _rangesPtr, _rangesCount, _pointsPtr, _pointsFloatCount);
}
#endif

/// \brief Lightweight in-memory + MessagePort gz-transport shim replacing
/// ZeroMQ/UDP discovery for serverless in-browser Gazebo.
class MessagePortNode
{
  public: using TopicCallback = std::function<void(const std::string &_jsonData)>;
  public: using ServiceCallback = std::function<std::string(const std::string &_jsonReq)>;

  public: void Reset()
  {
    this->advertisedTopics.clear();
    // Preserve portSubscriptions across hot load_world transitions so subscriptions
    // registered immediately before load_world are never dropped.
    this->localSubscribers.clear();
    this->services.clear();
  }

  public: void Advertise(const std::string &_topic, const std::string &_msgType)
  {
    this->advertisedTopics[_topic] = _msgType;
  }

  public: void SubscribeLocal(const std::string &_topic, TopicCallback _cb)
  {
    this->localSubscribers[_topic].push_back(std::move(_cb));
  }

  public: void AdvertiseService(const std::string &_service, ServiceCallback _cb)
  {
    this->services[_service] = std::move(_cb);
  }

  public: void OnPortSubscribe(const std::string &_topic)
  {
    this->portSubscriptions.insert(_topic);
  }

  public: void OnPortUnsubscribe(const std::string &_topic)
  {
    this->portSubscriptions.erase(_topic);
  }

  public: bool HasPortSubscriber(const std::string &_topic) const
  {
    return this->portSubscriptions.count(_topic) > 0;
  }

  public: void OnPortPublish(const std::string &_topic, const std::string &_jsonData)
  {
    auto it = this->localSubscribers.find(_topic);
    if (it != this->localSubscribers.end())
    {
      for (const auto &cb : it->second)
        cb(_jsonData);
    }
  }

  public: void OnPortServiceRequest(
      const std::string &_reqId,
      const std::string &_service,
      const std::string &_jsonData)
  {
    std::string replyJson = "{\"result\":false}";
    bool ok = false;
    auto it = this->services.find(_service);
    if (it != this->services.end())
    {
      replyJson = it->second(_jsonData);
      ok = true;
    }
    if (!_reqId.empty())
    {
      std::string msg = "{\"type\":\"rep\",\"req_id\":\"";
      msg += EscapeJson(_reqId);
      msg += "\",\"service\":\"";
      msg += EscapeJson(_service);
      msg += "\",\"ok\":";
      msg += (ok ? "true" : "false");
      msg += ",\"data\":";
      msg += (replyJson.empty() ? "null" : replyJson);
      msg += "}";
      this->PostRawJson(msg);
    }
  }

  public: void PostReady(
      const std::string &_worldName,
      const std::string &_pluginsJson = "[]",
      const std::string &_entitiesJson = "[]",
      const std::string &_warningsJson = "[]",
      const std::string &_cameraPoseJson = "null") const
  {
    std::string msg = "{\"type\":\"ready\",\"world\":\"";
    msg += EscapeJson(_worldName);
    msg += "\",\"topics\":[";
    bool first = true;
    for (const auto &kv : this->advertisedTopics)
    {
      if (!first) msg += ",";
      first = false;
      msg += "{\"topic\":\"";
      msg += EscapeJson(kv.first);
      msg += "\",\"msg_type\":\"";
      msg += EscapeJson(kv.second);
      msg += "\"}";
    }
    msg += "],\"plugins\":";
    msg += (_pluginsJson.empty() ? "[]" : _pluginsJson);
    msg += ",\"entities\":";
    msg += (_entitiesJson.empty() ? "[]" : _entitiesJson);
    msg += ",\"warnings\":";
    msg += (_warningsJson.empty() ? "[]" : _warningsJson);
    msg += ",\"camera_pose\":";
    msg += (_cameraPoseJson.empty() ? "null" : _cameraPoseJson);
    msg += "}";
    this->PostRawJson(msg);
  }

  public: void PostSceneInfo(const std::string &_worldName, const std::string &_sceneJson) const
  {
    std::string msg = "{\"type\":\"scene_info\",\"world\":\"";
    msg += EscapeJson(_worldName);
    msg += "\",\"scene\":";
    msg += _sceneJson;
    msg += "}";
    this->PostRawJson(msg);
  }

  public: void PublishJson(
      const std::string &_topic,
      const std::string &_msgType,
      const std::string &_jsonData,
      bool _alwaysEmit = false) const
  {
    if (!_alwaysEmit && !this->HasPortSubscriber(_topic))
      return;
    std::string msg = "{\"type\":\"pub\",\"topic\":\"";
    msg += EscapeJson(_topic);
    msg += "\",\"msg_type\":\"";
    msg += EscapeJson(_msgType);
    msg += "\",\"data\":";
    msg += _jsonData;
    msg += "}";
    this->PostRawJson(msg);
  }

  public: void PublishRgbFrame(
      const std::string &_topic,
      uint32_t _width,
      uint32_t _height,
      const std::string &_pixelFmt,
      const uint8_t *_data,
      uint32_t _byteLen,
      bool _alwaysEmit = true) const
  {
    if (!_data || _byteLen == 0u)
      return;
    if (!_alwaysEmit && !this->HasPortSubscriber(_topic))
      return;
#ifdef __EMSCRIPTEN__
    EmPortPostRgbFrame(
        _topic.c_str(), "gz.msgs.Image",
        _width, _height, _pixelFmt.c_str(), _data, _byteLen);
#endif
  }

  public: void PublishDepthFrame(
      const std::string &_topic,
      uint32_t _width,
      uint32_t _height,
      float _minDepth,
      float _maxDepth,
      const float *_data,
      uint32_t _floatCount,
      bool _alwaysEmit = true) const
  {
    if (!_data || _floatCount == 0u)
      return;
    if (!_alwaysEmit && !this->HasPortSubscriber(_topic))
      return;
#ifdef __EMSCRIPTEN__
    EmPortPostDepthFrame(
        _topic.c_str(), "gz.msgs.Image",
        _width, _height, _minDepth, _maxDepth, _data, _floatCount);
#endif
  }

  public: void PublishLidarFrame(
      const std::string &_topic,
      uint32_t _width,
      uint32_t _height,
      float _hMin,
      float _hMax,
      float _vMin,
      float _vMax,
      float _rangeMin,
      float _rangeMax,
      const float *_ranges,
      uint32_t _rangesCount,
      const float *_points,
      uint32_t _pointsFloatCount,
      bool _alwaysEmit = true) const
  {
    if ((!_ranges || _rangesCount == 0u) && (!_points || _pointsFloatCount == 0u))
      return;
    if (!_alwaysEmit && !this->HasPortSubscriber(_topic))
      return;
#ifdef __EMSCRIPTEN__
    EmPortPostLidarFrame(
        _topic.c_str(),
        (_points && _pointsFloatCount > 0u) ? "gz.msgs.PointCloudPacked" : "gz.msgs.LaserScan",
        _width, _height, _hMin, _hMax, _vMin, _vMax, _rangeMin, _rangeMax,
        _ranges, _rangesCount, _points, _pointsFloatCount);
#endif
  }

  public: void PostError(const std::string &_errorMsg) const
  {
    std::string msg = "{\"type\":\"error\",\"message\":\"";
    msg += EscapeJson(_errorMsg);
    msg += "\"}";
    this->PostRawJson(msg);
  }

  public: static void PostLog(
      const std::string &_level,
      const std::string &_message,
      const std::string &_source = "sim")
  {
    if (_message.empty())
      return;
    std::string msg = "{\"type\":\"log\",\"level\":\"";
    msg += EscapeJson(_level);
    msg += "\",\"source\":\"";
    msg += EscapeJson(_source);
    msg += "\",\"message\":\"";
    msg += EscapeJson(_message);
    msg += "\"}";
#ifdef __EMSCRIPTEN__
    EmPortPostJson(msg.c_str());
#else
    (void)msg;
#endif
  }

  public: static std::string EscapeJson(const std::string &_in)
  {
    std::string out;
    out.reserve(_in.size() + 8);
    for (char c : _in)
    {
      switch (c)
      {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default: out += c; break;
      }
    }
    return out;
  }

  private: void PostRawJson(const std::string &_json) const
  {
#ifdef __EMSCRIPTEN__
    EmPortPostJson(_json.c_str());
#else
    (void)_json;
#endif
  }

  private: std::unordered_map<std::string, std::string> advertisedTopics;
  private: std::unordered_set<std::string> portSubscriptions;
  private: std::unordered_map<std::string, std::vector<TopicCallback>> localSubscribers;
  private: std::unordered_map<std::string, ServiceCallback> services;
};

}  // namespace wasm
}  // namespace transport
}  // namespace gz

#endif
