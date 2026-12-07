#ifndef GZ_WASM_TRANSPORT_TOPICUTILS_HH_
#define GZ_WASM_TRANSPORT_TOPICUTILS_HH_

#include <cctype>
#include <string>

namespace gz
{
namespace transport
{

class TopicUtils
{
  public: static bool IsValidTopic(const std::string &_topic)
  {
    if (_topic.empty())
      return false;
    for (char c : _topic)
    {
      if (std::isspace(static_cast<unsigned char>(c)) || c == '@')
        return false;
    }
    return true;
  }

  public: static std::string AsValidTopic(const std::string &_topic)
  {
    if (_topic.empty())
      return "";

    std::string out;
    out.reserve(_topic.size() + 1);
    bool prevSlash = false;
    for (char c : _topic)
    {
      if (std::isspace(static_cast<unsigned char>(c)))
        continue;
      if (c == '/')
      {
        if (!prevSlash)
          out.push_back('/');
        prevSlash = true;
      }
      else if (std::isalnum(static_cast<unsigned char>(c)) ||
               c == '_' || c == '-' || c == '.' || c == '~')
      {
        out.push_back(c);
        prevSlash = false;
      }
      else
      {
        out.push_back('_');
        prevSlash = false;
      }
    }

    if (out.empty())
      return "";
    if (out.front() != '/')
      out.insert(out.begin(), '/');
    while (out.size() > 1 && out.back() == '/')
      out.pop_back();
    return out;
  }
};

}  // namespace transport
}  // namespace gz

#endif
