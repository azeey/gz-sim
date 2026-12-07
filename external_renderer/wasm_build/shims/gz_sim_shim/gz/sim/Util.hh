#ifndef GZ_WASM_SIM_UTIL_HH_
#define GZ_WASM_SIM_UTIL_HH_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/time.pb.h>
#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Namespace.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Element.hh>

namespace gz
{
namespace sim
{

struct TopicNameOptions
{
  std::string sdfElementName;
  std::string topicNamespace;
  std::string defaultTopicPrefix;
  std::string defaultTopicSuffix;
};

inline namespace GZ_SIM_VERSION_NAMESPACE
{

inline std::string validTopic(const std::vector<std::string> &_topics)
{
  for (const auto &topic : _topics)
  {
    if (transport::TopicUtils::IsValidTopic(topic))
      return topic;
    std::string valid = transport::TopicUtils::AsValidTopic(topic);
    if (!valid.empty())
      return valid;
  }
  return "";
}

inline std::string scopedNamespace(
    const EntityComponentManager &_ecm, const Entity &_entity)
{
  std::vector<std::string> namespaces;
  Entity entity = _entity;
  bool isAbsolute = false;
  while (entity != kNullEntity)
  {
    const auto *ns = _ecm.Component<components::Namespace>(entity);
    if (ns && !ns->Data().empty())
    {
      std::string nsStr = ns->Data();
      isAbsolute = (nsStr.front() == '/');
      const auto begin = nsStr.find_first_not_of('/');
      if (begin != std::string::npos)
      {
        const auto end = nsStr.find_last_not_of('/');
        namespaces.push_back(nsStr.substr(begin, end - begin + 1));
      }
      if (isAbsolute)
        break;
    }
    const auto *parent = _ecm.Component<components::ParentEntity>(entity);
    if (!parent)
      break;
    entity = parent->Data();
  }

  if (namespaces.empty())
    return isAbsolute ? "/" : "";

  std::string result = isAbsolute ? "/" : "";
  for (auto it = namespaces.rbegin(); it != namespaces.rend(); ++it)
  {
    result += *it;
    result += "/";
  }
  if (!result.empty() && result.back() == '/')
    result.pop_back();
  return result;
}

inline std::string resolvedTopicName(
    const std::shared_ptr<const sdf::Element> &_sdf,
    const TopicNameOptions &_options)
{
  std::vector<std::string> topics;

  if (_sdf && _sdf->HasElement(_options.sdfElementName))
  {
    std::string customTopic = _sdf->Get<std::string>(_options.sdfElementName);
    if (!customTopic.empty())
    {
      if (customTopic.front() != '/')
      {
        std::string prefix = _options.topicNamespace;
        if (!prefix.empty() && prefix.back() != '/')
          prefix += "/";
        customTopic = prefix + customTopic;
      }
      topics.push_back(customTopic);
    }
  }

  std::string defaultTopic = _options.defaultTopicSuffix;
  if (!defaultTopic.empty())
  {
    if (defaultTopic.front() != '/')
    {
      std::string prefix = _options.topicNamespace.empty()
          ? _options.defaultTopicPrefix
          : _options.topicNamespace;
      if (!prefix.empty() && prefix.back() != '/')
        prefix += "/";
      defaultTopic = prefix + defaultTopic;
    }
    topics.push_back(defaultTopic);
  }

  return validTopic(topics);
}

template <typename OutT, typename InT>
OutT convert(const InT &_in);

template <>
inline msgs::Time convert<msgs::Time, std::chrono::steady_clock::duration>(
    const std::chrono::steady_clock::duration &_in)
{
  const auto totalNs =
      std::chrono::duration_cast<std::chrono::nanoseconds>(_in).count();
  const int64_t sec = totalNs / 1000000000LL;
  const int32_t nsec = static_cast<int32_t>(totalNs - sec * 1000000000LL);
  msgs::Time t;
  t.set_sec(sec);
  t.set_nsec(nsec);
  return t;
}

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
