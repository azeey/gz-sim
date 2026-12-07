#ifndef GZ_WASM_TRANSPORT_NODE_HH_
#define GZ_WASM_TRANSPORT_NODE_HH_

#include <algorithm>
#include <cstdint>
#include <functional>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/transport/TopicUtils.hh>

namespace gz
{
namespace transport
{

/// \brief Metadata record compatible with gz::transport::MessagePublisher.
class MessagePublisher
{
  public: MessagePublisher() = default;
  public: MessagePublisher(std::string _topic, std::string _msgType)
    : topic(std::move(_topic)), msgType(std::move(_msgType)) {}

  public: const std::string &Topic() const { return this->topic; }
  public: const std::string &MsgTypeName() const { return this->msgType; }

  private: std::string topic;
  private: std::string msgType;
};

namespace wasm
{

/// \brief Process-local typed gz-transport pub/sub broker for Wasm workers.
/// Routes strongly-typed protobuf messages synchronously between unmodified
/// Gazebo system plugins (e.g. DriveToPoseController -> DiffDrive) and the
/// WasmSimEngine MessagePort bridge.
class InProcessBroker
{
  public: struct SubRecord
  {
    uint64_t id{0};
    std::string topic;
    std::string msgType;
    std::type_index typeIdx{typeid(void)};
    std::function<void(const void *)> dispatch;
  };

  public: struct PubRecord
  {
    uint64_t id{0};
    std::string topic;
    std::string msgType;
  };

  public: static InProcessBroker &Instance()
  {
    static InProcessBroker broker;
    return broker;
  }

  public: static std::string CanonicalTopic(const std::string &_topic)
  {
    std::string valid = TopicUtils::AsValidTopic(_topic);
    return valid.empty() ? _topic : valid;
  }

  public: uint64_t AddPublisher(const std::string &_topic, const std::string &_msgType)
  {
    const std::string topic = CanonicalTopic(_topic);
    const uint64_t id = ++this->nextId;
    this->publishers[topic].push_back(PubRecord{id, topic, _msgType});
    return id;
  }

  public: void RemovePublisher(const std::string &_topic, uint64_t _id)
  {
    const std::string topic = CanonicalTopic(_topic);
    auto it = this->publishers.find(topic);
    if (it == this->publishers.end())
      return;
    auto &vec = it->second;
    vec.erase(
        std::remove_if(vec.begin(), vec.end(),
            [_id](const PubRecord &_r) { return _r.id == _id; }),
        vec.end());
    if (vec.empty())
      this->publishers.erase(it);
  }

  public: template <typename MsgT>
  uint64_t AddSubscriber(
      const std::string &_topic,
      std::function<void(const MsgT &)> _cb)
  {
    const std::string topic = CanonicalTopic(_topic);
    const uint64_t id = ++this->nextId;
    SubRecord rec;
    rec.id = id;
    rec.topic = topic;
    rec.msgType = MsgT::GetTypeName();
    rec.typeIdx = std::type_index(typeid(MsgT));
    rec.dispatch = [cb = std::move(_cb)](const void *_ptr)
    {
      cb(*static_cast<const MsgT *>(_ptr));
    };
    this->subscribers[topic].push_back(std::move(rec));
    return id;
  }

  public: void RemoveSubscriber(const std::string &_topic, uint64_t _id)
  {
    const std::string topic = CanonicalTopic(_topic);
    auto it = this->subscribers.find(topic);
    if (it == this->subscribers.end())
      return;
    auto &vec = it->second;
    vec.erase(
        std::remove_if(vec.begin(), vec.end(),
            [_id](const SubRecord &_r) { return _r.id == _id; }),
        vec.end());
    if (vec.empty())
      this->subscribers.erase(it);
  }

  public: template <typename MsgT>
  bool Publish(const std::string &_topic, const MsgT &_msg)
  {
    const std::string topic = CanonicalTopic(_topic);
    auto it = this->subscribers.find(topic);
    if (it == this->subscribers.end())
      return true;

    // Copy dispatch targets before invoking to remain safe under re-entrant updates.
    const std::type_index expectedType(typeid(MsgT));
    std::vector<std::function<void(const void *)>> targets;
    targets.reserve(it->second.size());
    for (const auto &sub : it->second)
    {
      if (sub.typeIdx == expectedType)
        targets.push_back(sub.dispatch);
    }
    for (const auto &fn : targets)
      fn(&_msg);
    return true;
  }

  public: bool HasSubscribers(const std::string &_topic) const
  {
    const std::string topic = CanonicalTopic(_topic);
    auto it = this->subscribers.find(topic);
    return it != this->subscribers.end() && !it->second.empty();
  }

  public: void TopicInfo(
      const std::string &_topic,
      std::vector<MessagePublisher> &_pubs,
      std::vector<MessagePublisher> &_subs) const
  {
    _pubs.clear();
    _subs.clear();
    const std::string topic = CanonicalTopic(_topic);

    auto pit = this->publishers.find(topic);
    if (pit != this->publishers.end())
    {
      for (const auto &p : pit->second)
        _pubs.emplace_back(p.topic, p.msgType);
    }

    auto sit = this->subscribers.find(topic);
    if (sit != this->subscribers.end())
    {
      for (const auto &s : sit->second)
        _subs.emplace_back(s.topic, s.msgType);
    }
  }

  public: std::vector<std::pair<std::string, std::string>> AllTopics() const
  {
    std::unordered_map<std::string, std::string> merged;
    for (const auto &kv : this->publishers)
    {
      if (!kv.second.empty())
        merged[kv.first] = kv.second.front().msgType;
    }
    for (const auto &kv : this->subscribers)
    {
      if (!kv.second.empty() && merged.find(kv.first) == merged.end())
        merged[kv.first] = kv.second.front().msgType;
    }
    std::vector<std::pair<std::string, std::string>> out;
    out.reserve(merged.size());
    for (const auto &kv : merged)
      out.emplace_back(kv.first, kv.second);
    return out;
  }

  public: std::vector<std::pair<std::string, std::string>> PublishedTopics() const
  {
    std::vector<std::pair<std::string, std::string>> out;
    for (const auto &kv : this->publishers)
    {
      if (!kv.second.empty())
        out.emplace_back(kv.first, kv.second.front().msgType);
    }
    return out;
  }

  public: std::vector<std::pair<std::string, std::string>> SubscribedTopics() const
  {
    std::vector<std::pair<std::string, std::string>> out;
    for (const auto &kv : this->subscribers)
    {
      if (!kv.second.empty())
        out.emplace_back(kv.first, kv.second.front().msgType);
    }
    return out;
  }

  private: uint64_t nextId{0};
  private: std::unordered_map<std::string, std::vector<PubRecord>> publishers;
  private: std::unordered_map<std::string, std::vector<SubRecord>> subscribers;
};

}  // namespace wasm

/// \brief Header-compatible gz::transport::Node shim backed by InProcessBroker.
class Node
{
  public: class Publisher
  {
    public: Publisher() = default;
    public: explicit Publisher(std::string _topic)
      : topic(std::move(_topic)) {}

    public: bool Valid() const { return !this->topic.empty(); }

    public: explicit operator bool() const { return this->Valid(); }

    public: bool HasConnections() const
    {
      if (this->topic.empty())
        return false;
      return wasm::InProcessBroker::Instance().HasSubscribers(this->topic);
    }

    public: template <typename MsgT>
    bool Publish(const MsgT &_msg) const
    {
      if (this->topic.empty())
        return false;
      return wasm::InProcessBroker::Instance().Publish<MsgT>(this->topic, _msg);
    }

    public: const std::string &Topic() const { return this->topic; }

    private: std::string topic;
  };

  public: Node() = default;

  public: ~Node()
  {
    this->Reset();
  }

  public: void Reset()
  {
    auto &broker = wasm::InProcessBroker::Instance();
    for (const auto &kv : this->ownedSubs)
      broker.RemoveSubscriber(kv.first, kv.second);
    this->ownedSubs.clear();

    for (const auto &kv : this->ownedPubs)
      broker.RemovePublisher(kv.first, kv.second);
    this->ownedPubs.clear();
  }

  public: template <typename MsgT>
  Publisher Advertise(const std::string &_topic)
  {
    const std::string topic = wasm::InProcessBroker::CanonicalTopic(_topic);
    const uint64_t id = wasm::InProcessBroker::Instance().AddPublisher(
        topic, MsgT::GetTypeName());
    this->ownedPubs.emplace_back(topic, id);
    return Publisher(topic);
  }

  public: template <typename MsgT, typename C>
  bool Subscribe(
      const std::string &_topic,
      void (C::*_cb)(const MsgT &),
      C *_obj)
  {
    if (!_obj || !_cb)
      return false;
    const std::string topic = wasm::InProcessBroker::CanonicalTopic(_topic);
    const uint64_t id = wasm::InProcessBroker::Instance().AddSubscriber<MsgT>(
        topic,
        [_cb, _obj](const MsgT &_msg)
        {
          (_obj->*_cb)(_msg);
        });
    this->ownedSubs.emplace_back(topic, id);
    return true;
  }

  public: template <typename MsgT>
  bool Subscribe(
      const std::string &_topic,
      std::function<void(const MsgT &)> _cb)
  {
    if (!_cb)
      return false;
    const std::string topic = wasm::InProcessBroker::CanonicalTopic(_topic);
    const uint64_t id = wasm::InProcessBroker::Instance().AddSubscriber<MsgT>(
        topic, std::move(_cb));
    this->ownedSubs.emplace_back(topic, id);
    return true;
  }

  public: bool TopicInfo(
      const std::string &_topic,
      std::vector<MessagePublisher> &_publishers,
      std::vector<MessagePublisher> &_subscribers) const
  {
    wasm::InProcessBroker::Instance().TopicInfo(_topic, _publishers, _subscribers);
    return !_publishers.empty() || !_subscribers.empty();
  }

  private: std::vector<std::pair<std::string, uint64_t>> ownedPubs;
  private: std::vector<std::pair<std::string, uint64_t>> ownedSubs;
};

}  // namespace transport
}  // namespace gz

#endif
