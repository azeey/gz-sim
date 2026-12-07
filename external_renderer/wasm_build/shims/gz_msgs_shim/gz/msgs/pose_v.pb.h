#ifndef GZ_WASM_MSGS_POSE_V_PB_H_
#define GZ_WASM_MSGS_POSE_V_PB_H_

#include <string>
#include <vector>

#include <gz/msgs/header.pb.h>
#include <gz/msgs/pose.pb.h>

namespace gz
{
namespace msgs
{

class Pose_V
{
  public: static std::string GetTypeName() { return "gz.msgs.Pose_V"; }

  public: const Header &header() const { return this->header_; }
  public: Header *mutable_header() { return &this->header_; }

  public: int pose_size() const { return static_cast<int>(this->pose_.size()); }
  public: const Pose &pose(int _idx) const { return this->pose_[static_cast<size_t>(_idx)]; }
  public: Pose *mutable_pose(int _idx) { return &this->pose_[static_cast<size_t>(_idx)]; }
  public: const std::vector<Pose> &pose() const { return this->pose_; }
  public: Pose *add_pose()
  {
    this->pose_.emplace_back();
    return &this->pose_.back();
  }
  public: void clear_pose() { this->pose_.clear(); }

  public: void CopyFrom(const Pose_V &_other)
  {
    this->header_.CopyFrom(_other.header_);
    this->pose_ = _other.pose_;
  }

  private: Header header_;
  private: std::vector<Pose> pose_;
};

}  // namespace msgs
}  // namespace gz

#endif
