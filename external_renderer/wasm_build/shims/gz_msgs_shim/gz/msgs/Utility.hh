#ifndef GZ_WASM_MSGS_UTILITY_HH_
#define GZ_WASM_MSGS_UTILITY_HH_

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

#include <gz/msgs/pose.pb.h>
#include <gz/msgs/quaternion.pb.h>
#include <gz/msgs/vector3d.pb.h>

namespace gz
{
namespace msgs
{

inline void Set(Vector3d *_pt, const math::Vector3d &_v)
{
  if (!_pt) return;
  _pt->set_x(_v.X());
  _pt->set_y(_v.Y());
  _pt->set_z(_v.Z());
}

inline void Set(Quaternion *_q, const math::Quaterniond &_v)
{
  if (!_q) return;
  _q->set_x(_v.X());
  _q->set_y(_v.Y());
  _q->set_z(_v.Z());
  _q->set_w(_v.W());
}

inline void Set(Pose *_p, const math::Pose3d &_v)
{
  if (!_p) return;
  Set(_p->mutable_position(), _v.Pos());
  Set(_p->mutable_orientation(), _v.Rot());
}

inline math::Vector3d Convert(const Vector3d &_v)
{
  return math::Vector3d(_v.x(), _v.y(), _v.z());
}

inline math::Quaterniond Convert(const Quaternion &_q)
{
  math::Quaterniond q(_q.w(), _q.x(), _q.y(), _q.z());
  q.Normalize();
  return q;
}

inline math::Pose3d Convert(const Pose &_p)
{
  return math::Pose3d(Convert(_p.position()), Convert(_p.orientation()));
}

inline Pose Convert(const math::Pose3d &_p)
{
  Pose out;
  Set(&out, _p);
  return out;
}

}  // namespace msgs
}  // namespace gz

#endif
