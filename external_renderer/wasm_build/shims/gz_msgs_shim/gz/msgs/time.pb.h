#ifndef GZ_WASM_MSGS_TIME_PB_H_
#define GZ_WASM_MSGS_TIME_PB_H_

#include <cstdint>
#include <string>

namespace gz
{
namespace msgs
{

class Time
{
  public: static std::string GetTypeName() { return "gz.msgs.Time"; }

  public: int64_t sec() const { return this->sec_; }
  public: void set_sec(int64_t _v) { this->sec_ = _v; }

  public: int32_t nsec() const { return this->nsec_; }
  public: void set_nsec(int32_t _v) { this->nsec_ = _v; }

  public: void CopyFrom(const Time &_other)
  {
    this->sec_ = _other.sec_;
    this->nsec_ = _other.nsec_;
  }

  private: int64_t sec_{0};
  private: int32_t nsec_{0};
};

}  // namespace msgs
}  // namespace gz

#endif
