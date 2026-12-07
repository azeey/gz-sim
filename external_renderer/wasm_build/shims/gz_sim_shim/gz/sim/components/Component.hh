#ifndef GZ_WASM_SIM_COMPONENTS_COMPONENT_HH_
#define GZ_WASM_SIM_COMPONENTS_COMPONENT_HH_

#include <cstdint>
#include <memory>
#include <typeindex>

#include <gz/sim/config.hh>
#include <gz/sim/Types.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{
namespace components
{

struct NoData
{
  bool operator==(const NoData &) const { return true; }
  bool operator!=(const NoData &) const { return false; }
};

class BaseComponent
{
  public: virtual ~BaseComponent() = default;
  public: virtual std::unique_ptr<BaseComponent> Clone() const = 0;
  public: virtual std::type_index TypeIdx() const = 0;
};

template <typename DataT, typename TagT>
class Component : public BaseComponent
{
  public: using Type = DataT;

  public: Component() = default;
  public: explicit Component(const DataT &_data) : data(_data) {}
  public: explicit Component(DataT &&_data) : data(std::move(_data)) {}

  public: const DataT &Data() const { return this->data; }
  public: DataT &Data() { return this->data; }

  public: bool SetData(const DataT &_data)
  {
    this->data = _data;
    return true;
  }

  public: std::unique_ptr<BaseComponent> Clone() const override
  {
    return std::make_unique<Component<DataT, TagT>>(this->data);
  }

  public: std::type_index TypeIdx() const override
  {
    return std::type_index(typeid(Component<DataT, TagT>));
  }

  private: DataT data{};
};

}  // namespace components
}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
