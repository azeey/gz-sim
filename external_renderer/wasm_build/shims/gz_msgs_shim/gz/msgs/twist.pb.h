#ifndef GZ_WASM_MSGS_TWIST_PB_H_
#define GZ_WASM_MSGS_TWIST_PB_H_

#include <string>

#include <gz/msgs/header.pb.h>
#include <gz/msgs/vector3d.pb.h>

namespace gz
{
namespace msgs
{

class Twist
{
  public: static std::string GetTypeName() { return "gz.msgs.Twist"; }

  public: const Header &header() const { return this->header_; }
  public: Header *mutable_header() { return &this->header_; }

  public: const Vector3d &linear() const { return this->linear_; }
  public: Vector3d *mutable_linear() { return &this->linear_; }

  public: const Vector3d &angular() const { return this->angular_; }
  public: Vector3d *mutable_angular() { return &this->angular_; }

  public: void CopyFrom(const Twist &_other)
  {
    this->header_.CopyFrom(_other.header_);
    this->linear_.CopyFrom(_other.linear_);
    this->angular_.CopyFrom(_other.angular_);
  }

  private: Header header_;
  private: Vector3d linear_;
  private: Vector3d angular_;
};

}  // namespace msgs
}  // namespace gz

#endif
