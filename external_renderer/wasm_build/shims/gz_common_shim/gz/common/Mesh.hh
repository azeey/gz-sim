#ifndef GZ_COMMON_MESH_HH_
#define GZ_COMMON_MESH_HH_

#include <cstddef>
#include <string>
#include <vector>
#include <gz/common/SubMesh.hh>

namespace gz
{
namespace common
{
inline namespace v7 {

class Mesh
{
  public: std::string Name() const { return this->name; }
  public: void SetName(const std::string &_name) { this->name = _name; }

  public: std::size_t VertexCount() const { return this->vertices.size() / 3; }
  public: std::size_t IndexCount() const { return this->indices.size(); }

  public: void FillArrays(double **_vertices, int **_indices) const
  {
    if (_vertices)
    {
      if (this->vertices.empty())
      {
        *_vertices = nullptr;
      }
      else
      {
        *_vertices = new double[this->vertices.size()];
        for (std::size_t i = 0; i < this->vertices.size(); ++i)
          (*_vertices)[i] = this->vertices[i];
      }
    }
    if (_indices)
    {
      if (this->indices.empty())
      {
        *_indices = nullptr;
      }
      else
      {
        *_indices = new int[this->indices.size()];
        for (std::size_t i = 0; i < this->indices.size(); ++i)
          (*_indices)[i] = this->indices[i];
      }
    }
  }

  public: std::string name;
  public: std::vector<double> vertices;
  public: std::vector<int> indices;
};

}  // namespace v7
}  // namespace common
}  // namespace gz

#endif
