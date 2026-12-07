#ifndef GZ_WASM_MSGS_POSE_PB_H_
#define GZ_WASM_MSGS_POSE_PB_H_

#include <cstdint>
#include <string>

#include <gz/msgs/header.pb.h>
#include <gz/msgs/quaternion.pb.h>
#include <gz/msgs/vector3d.pb.h>

namespace gz
{
namespace msgs
{

class Pose
{
  public: static std::string GetTypeName() { return "gz.msgs.Pose"; }

  public: const Header &header() const { return this->header_; }
  public: Header *mutable_header() { return &this->header_; }

  public: const std::string &name() const { return this->name_; }
  public: void set_name(const std::string &_n) { this->name_ = _n; }

  public: uint32_t id() const { return this->id_; }
  public: void set_id(uint32_t _id) { this->id_ = _id; }

  public: const Vector3d &position() const { return this->position_; }
  public: Vector3d *mutable_position() { return &this->position_; }

  public: const Quaternion &orientation() const { return this->orientation_; }
  public: Quaternion *mutable_orientation() { return &this->orientation_; }

  public: void CopyFrom(const Pose &_other)
  {
    this->header_.CopyFrom(_other.header_);
    this->name_ = _other.name_;
    this->id_ = _other.id_;
    this->position_.CopyFrom(_other.position_);
    this->orientation_.CopyFrom(_other.orientation_);
  }

  private: Header header_;
  private: std::string name_;
  private: uint32_t id_{0};
  private: Vector3d position_;
  private: Quaternion orientation_;
};

}  // namespace msgs
}  // namespace gz

#endif
