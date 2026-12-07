#ifndef GZ_WASM_MSGS_VECTOR3D_PB_H_
#define GZ_WASM_MSGS_VECTOR3D_PB_H_

#include <string>

namespace gz
{
namespace msgs
{

class Vector3d
{
  public: static std::string GetTypeName() { return "gz.msgs.Vector3d"; }

  public: double x() const { return this->x_; }
  public: double y() const { return this->y_; }
  public: double z() const { return this->z_; }

  public: void set_x(double _v) { this->x_ = _v; }
  public: void set_y(double _v) { this->y_ = _v; }
  public: void set_z(double _v) { this->z_ = _v; }

  public: void CopyFrom(const Vector3d &_other)
  {
    this->x_ = _other.x_;
    this->y_ = _other.y_;
    this->z_ = _other.z_;
  }

  private: double x_{0.0};
  private: double y_{0.0};
  private: double z_{0.0};
};

}  // namespace msgs
}  // namespace gz

#endif
