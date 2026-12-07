#ifndef GZ_WASM_MSGS_BOOLEAN_PB_H_
#define GZ_WASM_MSGS_BOOLEAN_PB_H_

#include <string>

#include <gz/msgs/header.pb.h>

namespace gz
{
namespace msgs
{

class Boolean
{
  public: static std::string GetTypeName() { return "gz.msgs.Boolean"; }

  public: const Header &header() const { return this->header_; }
  public: Header *mutable_header() { return &this->header_; }

  public: bool data() const { return this->data_; }
  public: void set_data(bool _v) { this->data_ = _v; }

  public: void CopyFrom(const Boolean &_other)
  {
    this->header_.CopyFrom(_other.header_);
    this->data_ = _other.data_;
  }

  private: Header header_;
  private: bool data_{false};
};

}  // namespace msgs
}  // namespace gz

#endif
