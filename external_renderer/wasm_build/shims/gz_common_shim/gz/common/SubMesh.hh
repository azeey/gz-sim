#ifndef GZ_COMMON_SUBMESH_HH_
#define GZ_COMMON_SUBMESH_HH_

#include <cstddef>
#include <string>
#include <vector>
#include <gz/math/Vector3.hh>

namespace gz
{
namespace common
{
inline namespace v7 {

class SubMesh
{
  public: std::string Name() const { return this->name; }
  public: void SetName(const std::string &_name) { this->name = _name; }
  public: std::size_t VertexCount() const { return this->vertices.size(); }
  public: std::size_t IndexCount() const { return this->indices.size(); }
  public: void AddVertex(const gz::math::Vector3d &_v) { this->vertices.push_back(_v); }
  public: void AddIndex(unsigned int _i) { this->indices.push_back(_i); }
  public: const gz::math::Vector3d &Vertex(std::size_t _i) const { return this->vertices[_i]; }
  public: unsigned int Index(std::size_t _i) const { return this->indices[_i]; }

  private: std::string name;
  private: std::vector<gz::math::Vector3d> vertices;
  private: std::vector<unsigned int> indices;
};

}  // namespace v7
}  // namespace common
}  // namespace gz

#endif
