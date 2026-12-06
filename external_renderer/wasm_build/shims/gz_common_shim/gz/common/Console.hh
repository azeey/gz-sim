#ifndef GZ_COMMON_CONSOLE_HH_
#define GZ_COMMON_CONSOLE_HH_

#include <iostream>
#include <ostream>
#include <sstream>

namespace gz
{
namespace common
{
inline namespace v7 {

class ConsoleStream
{
  public: explicit ConsoleStream(std::ostream &_out, const char *_prefix)
    : out(_out), prefix(_prefix) {}

  public: template <typename T>
  std::ostream &operator<<(const T &_val)
  {
    this->out << this->prefix << _val;
    return this->out;
  }

  private: std::ostream &out;
  private: const char *prefix;
};

inline ConsoleStream &ErrStream()
{
  static ConsoleStream s(std::cerr, "[gz-wasm Err] ");
  return s;
}

inline ConsoleStream &WarnStream()
{
  static ConsoleStream s(std::cerr, "[gz-wasm Wrn] ");
  return s;
}

inline ConsoleStream &MsgStream()
{
  static ConsoleStream s(std::cout, "[gz-wasm Msg] ");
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
