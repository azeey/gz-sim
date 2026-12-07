//! Shared library root for `gz_bevy_renderer` (native binary + `wasm32` WebGPU cdylib).

#[cfg(not(target_arch = "wasm32"))]
pub mod camera_control;
#[cfg(target_arch = "wasm32")]
pub mod camera_control {
    use std::f32::consts::FRAC_PI_2;
    use bevy::prelude::*;

    #[derive(Component)]
    pub struct MainViewportCamera;

    #[derive(Resource)]
    pub struct ViewportEnabled(pub bool);

    /// Orbit/pan/zoom camera controller in Bevy Y-up space (matching Gazebo Z-up
    /// via `Rx(-90 deg)`).
    #[derive(Resource, Clone)]
    pub struct OrbitCameraState {
        pub focus: Vec3,
        pub yaw: f32,
        pub pitch: f32,
        pub distance: f32,
        pub hfov_rad: f32,
        pub initial_focus: Vec3,
        pub initial_yaw: f32,
        pub initial_pitch: f32,
        pub initial_distance: f32,
        pub initial_hfov_rad: f32,
        pub user_interacted: bool,
        pub dirty: bool,
    }

    impl Default for OrbitCameraState {
        fn default() -> Self {
            let mut s = Self {
                focus: Vec3::ZERO,
                yaw: 0.75,
                pitch: 0.35,
                distance: 5.5,
                hfov_rad: 1.0472,
                initial_focus: Vec3::ZERO,
                initial_yaw: 0.75,
                initial_pitch: 0.35,
                initial_distance: 5.5,
                initial_hfov_rad: 1.0472,
                user_interacted: false,
                dirty: true,
            };
            s.save_initial();
            s
        }
    }

    impl OrbitCameraState {
        pub fn save_initial(&mut self) {
            self.initial_focus = self.focus;
            self.initial_yaw = self.yaw;
            self.initial_pitch = self.pitch;
            self.initial_distance = self.distance;
            self.initial_hfov_rad = self.hfov_rad;
        }

        pub fn reset(&mut self) {
            self.focus = self.initial_focus;
            self.yaw = self.initial_yaw;
            self.pitch = self.initial_pitch;
            self.distance = self.initial_distance;
            self.hfov_rad = self.initial_hfov_rad;
            self.dirty = true;
        }

        pub fn set_from_gz_pose(&mut self, p_gz: Vec3, q_gz: Quat, hfov_rad: Option<f32>) {
            let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
            let q = q_gz.normalize();
            let pos_bevy = r_gz_to_bevy * p_gz;
            let fwd_bevy = (r_gz_to_bevy * (q * Vec3::X)).normalize_or_zero();
            if fwd_bevy.length_squared() < 1e-6 {
                return;
            }
            let dist = if fwd_bevy.y < -0.05 && pos_bevy.y > 0.05 {
                (-pos_bevy.y / fwd_bevy.y).clamp(1.0, 25.0)
            } else {
                pos_bevy.length().clamp(1.5, 15.0)
            };
            self.focus = pos_bevy + fwd_bevy * dist;
            let offset = pos_bevy - self.focus;
            self.distance = offset.length().max(0.15);
            let dir = offset / self.distance;
            self.pitch = dir.y.clamp(-0.999, 0.999).asin();
            self.yaw = dir.x.atan2(dir.z);
            if let Some(hfov) = hfov_rad {
                let norm = if hfov > 3.2 { hfov.to_radians() } else { hfov };
                if norm > 0.05 && norm < 3.0 {
                    self.hfov_rad = norm;
                }
            }
            if !self.user_interacted {
                self.save_initial();
            }
            self.dirty = true;
        }

        pub fn apply_orbit_pan_zoom(&mut self, mode: u32, dx: f32, dy: f32) {
            self.user_interacted = true;
            match mode {
                0 => {
                    // Orbit: horizontal drag rotates yaw, vertical drag adjusts pitch
                    self.yaw -= dx * 0.0065;
                    self.pitch = (self.pitch + dy * 0.0065).clamp(-1.52, 1.52);
                }
                1 => {
                    // Pan in camera right/up plane scaled by orbit distance
                    let tf = self.compute_transform();
                    let scale = self.distance * 0.0018;
                    let right = tf.right().as_vec3();
                    let up = tf.up().as_vec3();
                    self.focus += (-right * dx + up * dy) * scale;
                }
                _ => {
                    // Zoom (dy > 0 zooms out, matching browser wheel deltaY)
                    let factor = (1.0 + dy * 0.0015).clamp(0.5, 2.0);
                    self.distance = (self.distance * factor).clamp(0.15, 250.0);
                }
            }
            self.dirty = true;
        }

        pub fn compute_transform(&self) -> Transform {
            let cos_p = self.pitch.cos();
            let offset = Vec3::new(
                self.distance * cos_p * self.yaw.sin(),
                self.distance * self.pitch.sin(),
                self.distance * cos_p * self.yaw.cos(),
            );
            Transform::from_translation(self.focus + offset).looking_at(self.focus, Vec3::Y)
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub mod embedded_ffi;
pub mod env_map;
pub mod gi_bake;
pub mod gi_bake_gpu;
pub mod mipmap;
pub mod protocol;
pub mod protocol_v2;
pub mod quality;
pub mod remote_v2;
pub mod sab_ring;

#[cfg(not(target_arch = "wasm32"))]
pub mod scene_sync;
#[cfg(target_arch = "wasm32")]
pub mod scene_sync {
    use std::f32::consts::FRAC_PI_2;
    use bevy::prelude::*;

    #[derive(Component)]
    pub struct GazeboWorldRoot;

    #[derive(Component)]
    pub struct SdfLightMeta {
        pub cast_shadows: bool,
    }

    #[derive(Resource, Default)]
    pub struct SceneSyncState {
        pub received_snapshot: bool,
        pub world_root: Option<Entity>,
        pub geometry_version: u64,
    }

    impl SceneSyncState {
        pub fn new_wasm() -> Self {
            Self {
                received_snapshot: false,
                world_root: None,
                geometry_version: 0,
            }
        }
    }

    pub fn spawn_world_root_system(mut commands: Commands, mut sync: ResMut<SceneSyncState>) {
        let root = commands
            .spawn((
                GazeboWorldRoot,
                Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2)),
                Visibility::default(),
            ))
            .id();
        sync.world_root = Some(root);
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub mod sensor_ring;
#[cfg(not(target_arch = "wasm32"))]
pub mod sensors;
#[cfg(not(target_arch = "wasm32"))]
pub mod shm_ring;
pub mod sun_shadows;
#[cfg(not(target_arch = "wasm32"))]
pub mod swapchain;
pub mod tonemap_lut;
#[cfg(target_arch = "wasm32")]
pub mod wasm_api;
pub mod web_transport;
#[cfg(not(target_arch = "wasm32"))]
pub mod zenoh_ffi;
