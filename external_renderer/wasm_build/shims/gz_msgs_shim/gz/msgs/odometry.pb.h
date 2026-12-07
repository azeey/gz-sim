#ifndef GZ_WASM_MSGS_ODOMETRY_PB_H_
#define GZ_WASM_MSGS_ODOMETRY_PB_H_

#include <string>

#include <gz/msgs/header.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/twist.pb.h>

namespace gz
{
namespace msgs
{

class Odometry
{
  public: static std::string GetTypeName() { return "gz.msgs.Odometry"; }

  public: const Header &header() const { return this->header_; }
  public: Header *mutable_header() { return &this->header_; }

  public: const Pose &pose() const { return this->pose_; }
  public: Pose *mutable_pose() { return &this->pose_; }

  public: const Twist &twist() const { return this->twist_; }
  public: Twist *mutable_twist() { return &this->twist_; }

  public: void CopyFrom(const Odometry &_other)
  {
    this->header_.CopyFrom(_other.header_);
    this->pose_.CopyFrom(_other.pose_);
    this->twist_.CopyFrom(_other.twist_);
  }

  private: Header header_;
  private: Pose pose_;
  private: Twist twist_;
};

}  // namespace msgs
}  // namespace gz

#endif
