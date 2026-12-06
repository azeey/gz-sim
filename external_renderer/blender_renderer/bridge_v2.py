"""ctypes wrapper over libgz_blender_bridge Wire Protocol v2 C-ABI (`gz_blender_v2_*`)."""

from __future__ import annotations

import ctypes
from typing import Optional

import numpy as np

from bridge import _find_bridge_lib

RPC_HANDSHAKE = 1
RPC_SNAPSHOT = 2
RPC_SCENE_META = 3
RPC_RAY_PICK = 4
RPC_SENSOR_BATCH = 5
RPC_VIEWPORT_CONFIG = 6
RPC_ASSET_BLOB = 7
RPC_RENDERER_SETTINGS = 8


class NativeBridgeV2:
    """Thin ctypes wrapper for Zenoh Wire Protocol v2 queryables/subs & SHM viewport rings."""

    def __init__(self, session: str, endpoint: str) -> None:
        lib_path = _find_bridge_lib()
        self._lib = ctypes.CDLL(str(lib_path))
        self._setup_signatures()
        self._handle = self._lib.gz_blender_v2_create(
            session.encode("utf-8"),
            endpoint.encode("utf-8"),
        )
        if not self._handle:
            raise RuntimeError(
                f"gz_blender_v2_create failed (session={session}, endpoint={endpoint})"
            )

    def _setup_signatures(self) -> None:
        lib = self._lib
        lib.gz_blender_v2_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
        lib.gz_blender_v2_create.restype = ctypes.c_void_p

        lib.gz_blender_v2_destroy.argtypes = [ctypes.c_void_p]
        lib.gz_blender_v2_destroy.restype = None

        lib.gz_blender_v2_wait_events.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.gz_blender_v2_wait_events.restype = ctypes.c_bool

        lib.gz_blender_v2_has_sensor_batch.argtypes = [ctypes.c_void_p]
        lib.gz_blender_v2_has_sensor_batch.restype = ctypes.c_bool

        lib.gz_blender_v2_has_pending_work.argtypes = [ctypes.c_void_p]
        lib.gz_blender_v2_has_pending_work.restype = ctypes.c_bool

        lib.gz_blender_v2_pop_disconnect.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        lib.gz_blender_v2_pop_disconnect.restype = ctypes.c_bool

        lib.gz_blender_v2_pop_delta.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        lib.gz_blender_v2_pop_delta.restype = ctypes.c_bool

        lib.gz_blender_v2_pop_sensor_rpc.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        lib.gz_blender_v2_pop_sensor_rpc.restype = ctypes.c_bool

        lib.gz_blender_v2_pop_control_rpc.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        lib.gz_blender_v2_pop_control_rpc.restype = ctypes.c_bool

        lib.gz_blender_v2_rpc_reply.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint8,
        ]
        lib.gz_blender_v2_rpc_reply.restype = ctypes.c_bool

        lib.gz_blender_v2_viewport_configure.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
            ctypes.c_uint64,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.c_char_p,
            ctypes.c_uint32,
        ]
        lib.gz_blender_v2_viewport_configure.restype = ctypes.c_bool

        lib.gz_blender_v2_viewport_destroy.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
            ctypes.c_uint64,
        ]
        lib.gz_blender_v2_viewport_destroy.restype = ctypes.c_bool

        lib.gz_blender_v2_viewport_destroy_client.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
        ]
        lib.gz_blender_v2_viewport_destroy_client.restype = None

        lib.gz_blender_v2_viewport_publish_rgba.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
            ctypes.c_uint64,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_float,
        ]
        lib.gz_blender_v2_viewport_publish_rgba.restype = ctypes.c_bool

        lib.gz_blender_v2_viewport_publish_tga_file.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
            ctypes.c_uint64,
            ctypes.c_char_p,
            ctypes.c_float,
        ]
        lib.gz_blender_v2_viewport_publish_tga_file.restype = ctypes.c_bool

        lib.gz_blender_v2_read_tga_rgb.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_uint8,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        lib.gz_blender_v2_read_tga_rgb.restype = ctypes.c_bool

    def wait_events(self, timeout_ms: int) -> bool:
        return bool(self._lib.gz_blender_v2_wait_events(self._handle, max(0, int(timeout_ms))))

    def has_sensor_batch(self) -> bool:
        return bool(self._lib.gz_blender_v2_has_sensor_batch(self._handle))

    def has_pending_work(self) -> bool:
        return bool(self._lib.gz_blender_v2_has_pending_work(self._handle))

    def pop_disconnect(self) -> Optional[bytes]:
        ptr = ctypes.POINTER(ctypes.c_uint8)()
        length = ctypes.c_uint32(0)
        if not self._lib.gz_blender_v2_pop_disconnect(
            self._handle, ctypes.byref(ptr), ctypes.byref(length)
        ):
            return None
        return ctypes.string_at(ptr, length.value)

    def pop_delta(self) -> Optional[bytes]:
        ptr = ctypes.POINTER(ctypes.c_uint8)()
        length = ctypes.c_uint32(0)
        if not self._lib.gz_blender_v2_pop_delta(
            self._handle, ctypes.byref(ptr), ctypes.byref(length)
        ):
            return None
        return ctypes.string_at(ptr, length.value)

    def pop_sensor_rpc(self) -> Optional[tuple[int, bytes]]:
        req_id = ctypes.c_uint64(0)
        ptr = ctypes.POINTER(ctypes.c_uint8)()
        length = ctypes.c_uint32(0)
        if not self._lib.gz_blender_v2_pop_sensor_rpc(
            self._handle, ctypes.byref(req_id), ctypes.byref(ptr), ctypes.byref(length)
        ):
            return None
        return int(req_id.value), ctypes.string_at(ptr, length.value)

    def pop_control_rpc(self) -> Optional[tuple[int, int, bytes]]:
        req_id = ctypes.c_uint64(0)
        kind = ctypes.c_uint32(0)
        ptr = ctypes.POINTER(ctypes.c_uint8)()
        length = ctypes.c_uint32(0)
        if not self._lib.gz_blender_v2_pop_control_rpc(
            self._handle,
            ctypes.byref(req_id),
            ctypes.byref(kind),
            ctypes.byref(ptr),
            ctypes.byref(length),
        ):
            return None
        return int(req_id.value), int(kind.value), ctypes.string_at(ptr, length.value)

    def rpc_reply(self, req_id: int, payload: Optional[bytes], is_final: bool = True) -> bool:
        if payload:
            buf = ctypes.create_string_buffer(payload, len(payload))
            return bool(
                self._lib.gz_blender_v2_rpc_reply(
                    self._handle,
                    int(req_id),
                    ctypes.byref(buf),
                    len(payload),
                    1 if is_final else 0,
                )
            )
        return bool(
            self._lib.gz_blender_v2_rpc_reply(
                self._handle, int(req_id), None, 0, 1 if is_final else 0
            )
        )

    def viewport_configure(
        self,
        client_id: int,
        camera_id: int,
        width: int,
        height: int,
        pixel_format: int,
    ) -> Optional[tuple[int, int, int, int, str]]:
        """Returns (generation, width, height, pixel_format, shm_name) or None."""
        gen = ctypes.c_uint32(0)
        out_w = ctypes.c_uint32(0)
        out_h = ctypes.c_uint32(0)
        out_fmt = ctypes.c_uint32(0)
        name_buf = ctypes.create_string_buffer(128)
        ok = self._lib.gz_blender_v2_viewport_configure(
            self._handle,
            int(client_id),
            int(camera_id),
            int(width),
            int(height),
            int(pixel_format),
            ctypes.byref(gen),
            ctypes.byref(out_w),
            ctypes.byref(out_h),
            ctypes.byref(out_fmt),
            name_buf,
            len(name_buf),
        )
        if not ok:
            return None
        return (
            int(gen.value),
            int(out_w.value),
            int(out_h.value),
            int(out_fmt.value),
            name_buf.value.decode("utf-8", errors="replace"),
        )

    def viewport_destroy(self, client_id: int, camera_id: int) -> bool:
        return bool(
            self._lib.gz_blender_v2_viewport_destroy(
                self._handle, int(client_id), int(camera_id)
            )
        )

    def viewport_destroy_client(self, client_id: int) -> None:
        self._lib.gz_blender_v2_viewport_destroy_client(self._handle, int(client_id))

    def viewport_publish_rgba(
        self,
        client_id: int,
        camera_id: int,
        rgba: np.ndarray,
        render_ms: float,
    ) -> bool:
        arr = np.ascontiguousarray(rgba, dtype=np.uint8)
        h, w = int(arr.shape[0]), int(arr.shape[1])
        return bool(
            self._lib.gz_blender_v2_viewport_publish_rgba(
                self._handle,
                int(client_id),
                int(camera_id),
                arr.ctypes.data,
                w,
                h,
                float(render_ms),
            )
        )

    def viewport_publish_tga_file(
        self,
        client_id: int,
        camera_id: int,
        tga_path: str,
        render_ms: float,
    ) -> bool:
        return bool(
            self._lib.gz_blender_v2_viewport_publish_tga_file(
                self._handle,
                int(client_id),
                int(camera_id),
                tga_path.encode("utf-8"),
                float(render_ms),
            )
        )

    def read_tga_rgb(self, tga_path: str, want_rgba: bool = False) -> Optional[tuple[int, int, bytes]]:
        # Allocate scratch big enough for up to 4096x4096 RGBA
        # Estimate from file size for minimal allocation
        import os

        try:
            fsize = os.path.getsize(tga_path)
        except OSError:
            return None
        cap = max(4096, fsize * 2)
        out_arr = np.empty(cap, dtype=np.uint8)
        out_w = ctypes.c_uint32(0)
        out_h = ctypes.c_uint32(0)
        out_bytes = ctypes.c_uint32(0)
        ok = self._lib.gz_blender_v2_read_tga_rgb(
            self._handle,
            tga_path.encode("utf-8"),
            1 if want_rgba else 0,
            out_arr.ctypes.data,
            cap,
            ctypes.byref(out_w),
            ctypes.byref(out_h),
            ctypes.byref(out_bytes),
        )
        if not ok:
            return None
        return int(out_w.value), int(out_h.value), out_arr[: int(out_bytes.value)].tobytes()

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._lib.gz_blender_v2_destroy(self._handle)
            self._handle = None
