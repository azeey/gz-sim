#ifndef GZ_REAL_BRIDGE_ABI_H_
#define GZ_REAL_BRIDGE_ABI_H_

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
  #ifdef GZ_REAL_BRIDGE_EXPORTS
    #define GZ_REAL_BRIDGE_API __declspec(dllexport)
  #else
    #define GZ_REAL_BRIDGE_API __declspec(dllimport)
  #endif
#elif defined(__GNUC__) || defined(__clang__)
  #define GZ_REAL_BRIDGE_API __attribute__((visibility("default")))
#else
  #define GZ_REAL_BRIDGE_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Entity ID shared across Rust (Bevy) and C++ (real gz::sim::Entity).
 * 0 = gz::sim::kNullEntity, valid entities >= 1. */
typedef uint64_t GzEntityId;

/* Opaque handle owning the real gz::sim::Server and BevyBridgeSystem. */
typedef struct RealBridgeHandle RealBridgeHandle;

typedef enum GzEntityKind {
  GZ_ENTITY_OTHER = 0,
  GZ_ENTITY_MODEL = 1,
  GZ_ENTITY_LINK = 2,
  GZ_ENTITY_JOINT = 3,
  GZ_ENTITY_COLLISION = 4,
  GZ_ENTITY_SENSOR = 5,
} GzEntityKind;

typedef enum GzSubscriptionKind {
  GZ_SUB_CONTACT = 1,
  GZ_SUB_JOINT_WRENCH = 2,
} GzSubscriptionKind;

/* code == 0 indicates OK; non-zero indicates an error.
 * When code != 0, error_msg points to an internal bridge-owned NUL-terminated
 * buffer valid until the next bridge call on this handle (or thread) and must
 * NEVER be freed by the caller. */
typedef struct GzStatus {
  int32_t code;
  const char* error_msg;
} GzStatus;

/* Discovered entity descriptor (32 bytes on 64-bit).
 * `name` is a bridge-owned NUL-terminated UTF-8 scoped name (e.g.
 * "contact_model::link::collision_sphere") valid until the next
 * gz_real_bridge_get_entities() / gz_real_bridge_run_once() / destroy call. */
typedef struct EntityDesc {
  uint64_t entity;
  uint64_t parent_entity;
  uint32_t entity_kind; /* GzEntityKind */
  uint32_t _pad;
  const char* name;
} EntityDesc;

/* Opt-in sensor subscription descriptor (16 bytes).
 * - GZ_SUB_CONTACT:      entity is the Collision entity carrying ContactSensorData
 * - GZ_SUB_JOINT_WRENCH: entity is the Joint entity carrying JointTransmittedWrench */
typedef struct SensorSubDesc {
  uint64_t entity;
  uint32_t kind; /* GzSubscriptionKind */
  uint32_t _pad;
} SensorSubDesc;

/* 64 bytes */
typedef struct PoseDelta {
  uint64_t entity;
  double x;
  double y;
  double z;
  double qw;
  double qx;
  double qy;
  double qz;
} PoseDelta;

/* 56 bytes */
typedef struct VelocityDelta {
  uint64_t entity;
  double vx;
  double vy;
  double vz;
  double wx;
  double wy;
  double wz;
} VelocityDelta;

/* 24 bytes; pos_off/vel_off index into the flat double value slab returned by
 * gz_real_bridge_pull_joints(). */
typedef struct JointSlabHeader {
  uint64_t entity;
  uint32_t pos_off;
  uint32_t pos_len;
  uint32_t vel_off;
  uint32_t vel_len;
} JointSlabHeader;

/* 32 bytes */
typedef struct JointCmdDelta {
  uint64_t entity;
  double force;
  double vel;
  uint8_t has_force;
  uint8_t has_vel;
  uint8_t _pad[6];
} JointCmdDelta;

/* 56 bytes */
typedef struct WrenchDelta {
  uint64_t entity;
  double fx;
  double fy;
  double fz;
  double tx;
  double ty;
  double tz;
} WrenchDelta;

/* 32 bytes; point_offset/point_count index into the flat ContactPoint array. */
typedef struct ContactHeader {
  uint64_t sensor_entity; /* Subscribed collision entity (ContactSensorData owner) */
  uint64_t col1_entity;
  uint64_t col2_entity;
  uint32_t point_offset;
  uint32_t point_count;
} ContactHeader;

/* 104 bytes */
typedef struct ContactPoint {
  double px;
  double py;
  double pz;
  double nx;
  double ny;
  double nz;
  double depth;
  double fx;
  double fy;
  double fz;
  double tx;
  double ty;
  double tz;
} ContactPoint;

/* 48 bytes */
typedef struct StepStats {
  double sim_time;
  double dt;
  uint64_t iterations;
  uint64_t cpp_extract_ns;
  uint64_t cpp_inject_ns;
  uint64_t run_once_ns;
} StepStats;

/* Create a real gz::sim::Server from sdf_path.
 * - render_engine: NULL or "" preserves SDF default; e.g. "remote" or "ogre2"
 *   rewrites <render_engine> in memory and sets ServerConfig::SetRenderEngineServer.
 * - strip_physics: 0 = Mode 1 (keep Physics), non-zero = Mode 2 (strip
 *   gz-sim-physics-system and suppress server.config auto-injection of Physics).
 * Immediately after creation, get_entities(), get_subscriptions(), and
 * pull_poses() expose the initial world snapshot from Configure(). */
GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_create(
    const char* sdf_path,
    const char* render_engine,
    uint8_t strip_physics,
    RealBridgeHandle** out_handle);

GZ_REAL_BRIDGE_API void gz_real_bridge_destroy(RealBridgeHandle* handle);

/* Query discovered entities and opt-in sensor subscriptions.
 * Subscriptions are refreshed after every run_once() so lazily-created opt-in
 * components (e.g. ForceTorque creating JointTransmittedWrench on Tick 1/2)
 * become visible automatically. */
GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_get_entities(
    RealBridgeHandle* handle,
    const EntityDesc** out_ptr,
    size_t* out_count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_get_subscriptions(
    RealBridgeHandle* handle,
    const SensorSubDesc** out_ptr,
    size_t* out_count);

/* Stage inputs to be applied inside BevyBridgeSystem::PreUpdate (priority -1000)
 * on the next gz_real_bridge_run_once() call.
 * - Staging arrays are copied into internal bridge buffers; caller may reuse
 *   its memory immediately after each call returns.
 * - In Mode 2 (strip_physics != 0), staging contacts clears ContactSensorData
 *   on all subscribed collision entities not present in `headers` so
 *   non-contact ticks publish nothing. */
GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_poses(
    RealBridgeHandle* handle,
    const PoseDelta* deltas,
    size_t count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_velocities(
    RealBridgeHandle* handle,
    const VelocityDelta* deltas,
    size_t count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_joint_cmds(
    RealBridgeHandle* handle,
    const JointCmdDelta* deltas,
    size_t count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_wrenches(
    RealBridgeHandle* handle,
    const WrenchDelta* deltas,
    size_t count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_contacts(
    RealBridgeHandle* handle,
    const ContactHeader* headers,
    size_t header_count,
    const ContactPoint* points,
    size_t point_count);

/* Execute a single unpaused simulation step (Server::RunOnce(false)). */
GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_run_once(
    RealBridgeHandle* handle,
    StepStats* out_stats);

/* Pull dirty outputs extracted during BevyBridgeSystem::PostUpdate.
 * Returned pointers reference bridge-owned scratch buffers valid until the
 * next gz_real_bridge_run_once() or gz_real_bridge_destroy() call. */
GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_poses(
    RealBridgeHandle* handle,
    const PoseDelta** out_ptr,
    size_t* out_count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_velocities(
    RealBridgeHandle* handle,
    const VelocityDelta** out_ptr,
    size_t* out_count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_joints(
    RealBridgeHandle* handle,
    const JointSlabHeader** out_headers,
    size_t* out_header_count,
    const double** out_values,
    size_t* out_value_count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_wrenches(
    RealBridgeHandle* handle,
    const WrenchDelta** out_ptr,
    size_t* out_count);

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_contacts(
    RealBridgeHandle* handle,
    const ContactHeader** out_headers,
    size_t* out_header_count,
    const ContactPoint** out_points,
    size_t* out_point_count);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif  /* GZ_REAL_BRIDGE_ABI_H_ */
