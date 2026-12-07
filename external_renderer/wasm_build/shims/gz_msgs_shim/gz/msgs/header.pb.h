#ifndef GZ_WASM_MSGS_HEADER_PB_H_
#define GZ_WASM_MSGS_HEADER_PB_H_

#include <string>
#include <vector>

#include <gz/msgs/time.pb.h>

namespace gz
{
namespace msgs
{

class Header
{
  public: class Map
  {
    public: const std::string &key() const { return this->key_; }
    public: void set_key(const std::string &_k) { this->key_ = _k; }

    public: int value_size() const { return static_cast<int>(this->value_.size()); }
    public: const std::string &value(int _idx) const { return this->value_[static_cast<size_t>(_idx)]; }
    public: const std::vector<std::string> &value() const { return this->value_; }
    public: void add_value(const std::string &_v) { this->value_.push_back(_v); }

    private: std::string key_;
    private: std::vector<std::string> value_;
  };

  public: static std::string GetTypeName() { return "gz.msgs.Header"; }

  public: const Time &stamp() const { return this->stamp_; }
  public: Time *mutable_stamp() { return &this->stamp_; }

  public: int data_size() const { return static_cast<int>(this->data_.size()); }
  public: const Map &data(int _idx) const { return this->data_[static_cast<size_t>(_idx)]; }
  public: const std::vector<Map> &data() const { return this->data_; }
  public: Map *add_data()
  {
    this->data_.emplace_back();
    return &this->data_.back();
  }

  public: void CopyFrom(const Header &_other)
  {
    this->stamp_.CopyFrom(_other.stamp_);
    this->data_ = _other.data_;
  }

  private: Time stamp_;
  private: std::vector<Map> data_;
};

}  // namespace msgs
}  // namespace gz

#endif
