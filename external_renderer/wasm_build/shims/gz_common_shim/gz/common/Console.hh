#ifndef GZ_COMMON_CONSOLE_HH_
#define GZ_COMMON_CONSOLE_HH_

#include <iostream>
#include <ostream>
#include <sstream>
#include <streambuf>
#include <string>

namespace gz
{
namespace common
{
inline namespace v7 {

using LogCallback = void (*)(const char *_level, const char *_message);

inline LogCallback &GlobalLogCallback()
{
  static LogCallback cb = nullptr;
  return cb;
}

inline void SetLogCallback(LogCallback _cb)
{
  GlobalLogCallback() = _cb;
}

class ConsoleStreamBuf : public std::streambuf
{
  public: ConsoleStreamBuf(
      std::ostream &_out, const char *_prefix, const char *_level)
    : out(_out), prefix(_prefix), level(_level) {}

  protected: int_type overflow(int_type _ch) override
  {
    if (_ch == traits_type::eof())
      return traits_type::not_eof(_ch);
    const char c = traits_type::to_char_type(_ch);
    if (c == '\r')
      return _ch;
    if (c == '\n')
    {
      this->FlushLine();
    }
    else if (this->line.size() < 2048)
    {
      this->line.push_back(c);
    }
    return _ch;
  }

  protected: int sync() override
  {
    if (!this->line.empty())
      this->FlushLine();
    this->out.flush();
    return 0;
  }

  private: void FlushLine()
  {
    if (this->line.empty())
      return;
    std::string msg = std::move(this->line);
    this->line.clear();

    this->out << this->prefix << msg << '\n';
    auto cb = GlobalLogCallback();
    if (cb)
    {
      static bool inCallback = false;
      if (!inCallback)
      {
        inCallback = true;
        cb(this->level, msg.c_str());
        inCallback = false;
      }
    }
  }

  private: std::ostream &out;
  private: const char *prefix;
  private: const char *level;
  private: std::string line;
};

class ConsoleStream : public std::ostream
{
  public: ConsoleStream(
      std::ostream &_out, const char *_prefix, const char *_level)
    : std::ostream(&this->buf), buf(_out, _prefix, _level) {}

  private: ConsoleStreamBuf buf;
};

inline ConsoleStream &ErrStream()
{
  static ConsoleStream s(std::cerr, "[gz-wasm Err] ", "error");
  return s;
}

inline ConsoleStream &WarnStream()
{
  static ConsoleStream s(std::cerr, "[gz-wasm Wrn] ", "warn");
  return s;
}

inline ConsoleStream &MsgStream()
{
  static ConsoleStream s(std::cout, "[gz-wasm Msg] ", "info");
  return s;
}

inline std::ostream &NullStream()
{
  static std::ostringstream s;
  s.str("");
  s.clear();
  return s;
}

}  // namespace v7
}  // namespace common
}  // namespace gz

#define gzerr (::gz::common::ErrStream())
#define gzwarn (::gz::common::WarnStream())
#define gzmsg (::gz::common::MsgStream())
#define gzdbg (::gz::common::NullStream())
#define gztrace (::gz::common::NullStream())

#endif
