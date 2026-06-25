from __future__ import annotations

from typing import Any

import moderngl
import numpy as np

from .config import COLORS, RenderConfig
from .renderer import Mesh
from .shadows import ShadowRenderInfo
from .spatial import world_point_to_visual, world_to_visual_linear_matrix


def _enum_name(value: Any) -> str:
    name = getattr(value, "name", None)
    if name:
        return str(name)
    text = str(value)
    return text.rsplit(".", 1)[-1]


def _required_attr(source: Any, name: str, owner: str) -> Any:
    if not hasattr(source, name):
        raise RuntimeError(f"World renderer requires C++ {owner}.{name}.")
    return getattr(source, name)


def _world_geometry_scale(config: RenderConfig) -> float:
    world_scale = float(_required_attr(config, "world_scale", "render config"))
    if not np.isfinite(world_scale) or world_scale <= 0.0:
        raise RuntimeError("World renderer requires a positive finite render config world_scale.")
    return world_scale


def _lander_material_id(material: str) -> int:
    if material == "lander_window":
        return 3
    if material in {"lander_gold", "lander_foil"}:
        return 5
    if material in {"lander_body", "lander_white", "lander_metal", "lander_trim", "lander_dark"}:
        return 4
    return 0


def _required_vec3(value: Any, name: str, *, dtype=np.float32) -> np.ndarray:
    vector = np.asarray(value, dtype=dtype)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise RuntimeError(f"World renderer requires finite C++ vector {name}.")
    return vector


def _quat_matrix(quaternion: Any, name: str) -> np.ndarray:
    q = np.asarray(quaternion, dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise RuntimeError(f"World renderer requires finite C++ quaternion {name}.")

    length = float(np.linalg.norm(q))
    if length <= 1.0e-12:
        raise RuntimeError(f"World renderer requires non-zero C++ quaternion {name}.")
    w, x, y, z = q / length

    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def _local_transform_matrix(transform: Any) -> np.ndarray:
    if transform is None:
        raise RuntimeError("World geometry primitive is missing its C++ transform.")

    matrix = np.eye(4, dtype=np.float32)
    rotation = _quat_matrix(
        _required_attr(transform, "orientation", "primitive transform"),
        "primitive.transform.orientation",
    )
    scale = _required_vec3(_required_attr(transform, "scale", "primitive transform"), "primitive.transform.scale")
    matrix[:3, :3] = rotation @ np.diag(scale)
    position = _required_vec3(
        _required_attr(transform, "position", "primitive transform"),
        "primitive.transform.position",
    )
    matrix[:3, 3] = position
    return matrix


class WorldObjectRenderer:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.ctx = ctx
        self.config = config
        self.primitive_bounds_cache: dict[tuple[object, ...], np.ndarray] = {}
        self.rocket_bounds_cache: dict[tuple[object, ...], np.ndarray] = {}
        self.combined_mesh_cache: dict[tuple[object, ...], list[tuple[str, Mesh]]] = {}
        self.combined_depth_mesh_cache: dict[tuple[object, ...], Mesh] = {}
        self._combined_mesh_cache_limit = 24
        self._combined_depth_mesh_cache_limit = 12

    def render_landers(
        self,
        world_snapshot: Any,
        view_projection: np.ndarray,
        camera_position: np.ndarray,
        light_direction: np.ndarray | tuple[float, float, float] | None = None,
        *,
        camera_relative_view_projection: np.ndarray | None = None,
        shadow: ShadowRenderInfo | None = None,
    ) -> bool:
        if world_snapshot is None:
            raise RuntimeError("WorldObjectRenderer requires a C++ world snapshot.")
        objects = _required_attr(world_snapshot, "objects", "world snapshot")
        camera = np.asarray(camera_position, dtype=np.float32)
        if camera.shape != (3,) or not np.isfinite(camera).all():
            raise RuntimeError("WorldObjectRenderer requires a finite camera position.")
        use_camera_relative = camera_relative_view_projection is not None
        if camera_relative_view_projection is None:
            relative_view_projection = np.asarray(view_projection, dtype=np.float32)
        else:
            relative_view_projection = np.asarray(camera_relative_view_projection, dtype=np.float32)
        model_camera = camera if use_camera_relative else None
        shader_camera = np.zeros(3, dtype=np.float32) if use_camera_relative else camera

        rendered = False
        for object_index, obj in enumerate(objects):
            if not bool(_required_attr(obj, "active", "world object")):
                continue
            if _enum_name(_required_attr(obj, "kind", "world object")) != "Rocket":
                continue

            geometry = _required_attr(obj, "geometry", "rocket world object")
            if not geometry:
                raise RuntimeError("Rocket world object has no renderable geometry.")

            object_model = self._object_model(obj, model_camera)
            shadow_object_model = self._object_model(obj, None) if shadow is not None else None
            for material, mesh in self._meshes_for_render_geometry(object_index, geometry):
                self._render_combined_mesh(
                    material,
                    mesh,
                    object_model,
                    relative_view_projection,
                    shader_camera,
                    light_direction,
                    shadow=shadow,
                    shadow_object_model=shadow_object_model,
                )
            rendered = True

        return rendered

    def _meshes_for_render_geometry(self, object_index: int, geometry: Any) -> list[tuple[str, Mesh]]:
        key = self._rocket_bounds_cache_key(geometry)
        cached = self.combined_mesh_cache.get(key)
        if cached is not None:
            return cached

        return self._combined_meshes_for_geometry(geometry)

    def render_landers_depth(
        self,
        world_snapshot: Any,
        light_view_projection: np.ndarray,
        depth_program: moderngl.Program,
    ) -> bool:
        if world_snapshot is None:
            raise RuntimeError("WorldObjectRenderer depth pass requires a C++ world snapshot.")

        objects = _required_attr(world_snapshot, "objects", "world snapshot")
        rendered = False
        for obj in objects:
            if not bool(_required_attr(obj, "active", "world object")):
                continue
            if _enum_name(_required_attr(obj, "kind", "world object")) != "Rocket":
                continue

            geometry = _required_attr(obj, "geometry", "rocket world object")
            if not geometry:
                raise RuntimeError("Rocket world object has no renderable geometry for shadow mapping.")

            object_model = self._object_model(obj, None)
            mesh = self._combined_depth_mesh_for_geometry(geometry)
            mesh.render_depth(object_model, light_view_projection, depth_program)
            rendered = True

        return rendered

    def shadow_caster_points(self, world_snapshot: Any) -> np.ndarray:
        if world_snapshot is None:
            raise RuntimeError("WorldObjectRenderer shadow focus requires a C++ world snapshot.")

        objects = _required_attr(world_snapshot, "objects", "world snapshot")
        point_sets: list[np.ndarray] = []
        for obj in objects:
            if not bool(_required_attr(obj, "active", "world object")):
                continue
            if _enum_name(_required_attr(obj, "kind", "world object")) != "Rocket":
                continue

            geometry = _required_attr(obj, "geometry", "rocket world object")
            if not geometry:
                raise RuntimeError("Rocket world object has no C++ geometry for shadow focus.")

            object_model = self._object_model(obj, None).astype(np.float64)
            bounds_points = self._rocket_local_bounds_points(geometry).astype(np.float64)
            homogeneous = np.ones((len(bounds_points), 4), dtype=np.float64)
            homogeneous[:, 0:3] = bounds_points
            transformed = (object_model @ homogeneous.T).T[:, 0:3]
            point_sets.append(transformed.astype(np.float32))

        if not point_sets:
            raise RuntimeError("Shadow mapping requires active C++ rocket geometry caster points.")

        points = np.vstack(point_sets).astype(np.float32)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) == 0 or not np.isfinite(points).all():
            raise RuntimeError("Shadow mapping received invalid C++ rocket geometry caster points.")
        return points

    def _object_model(self, obj: Any, camera_position: np.ndarray | None = None) -> np.ndarray:
        transform = _required_attr(obj, "transform", "rocket world object")
        if transform is None:
            raise RuntimeError("Rocket world object is missing its C++ transform.")
        model = np.eye(4, dtype=np.float32)
        rotation = _quat_matrix(
            _required_attr(transform, "orientation", "rocket transform"),
            "rocket.transform.orientation",
        )
        scale = _required_vec3(_required_attr(transform, "scale", "rocket transform"), "rocket.transform.scale")
        model[:3, :3] = world_to_visual_linear_matrix(self.config) @ rotation @ np.diag(scale)
        model[:3, :3] *= _world_geometry_scale(self.config)
        position = world_point_to_visual(
            _required_vec3(
                _required_attr(transform, "position", "rocket transform"),
                "rocket.transform.position",
                dtype=np.float64,
            ),
            self.config,
        )
        if camera_position is not None:
            position = position - np.asarray(camera_position, dtype=np.float32)
        model[:3, 3] = position
        return model

    def _render_combined_mesh(
        self,
        material: str,
        mesh: Mesh,
        object_model: np.ndarray,
        view_projection: np.ndarray,
        camera_position: np.ndarray,
        light_direction: np.ndarray | tuple[float, float, float] | None,
        *,
        shadow: ShadowRenderInfo | None = None,
        shadow_object_model: np.ndarray | None = None,
    ) -> None:
        if material not in COLORS:
            raise RuntimeError(f"Unknown world geometry material: {material}")

        light_mvp = None
        if shadow is not None:
            if shadow_object_model is None:
                raise RuntimeError("World renderer shadow pass requires the absolute rocket transform.")
            light_mvp = shadow.light_view_projection @ shadow_object_model

        self.ctx.depth_func = "<="
        try:
            mesh.render(
                object_model,
                view_projection,
                COLORS[material],
                camera_position,
                material_id=_lander_material_id(material),
                light_direction=light_direction,
                light_mvp=light_mvp,
                shadow_map=shadow.texture if shadow is not None else None,
                shadows_enabled=shadow is not None,
                shadow_bias=shadow.bias if shadow is not None else 0.0,
                shadow_strength=shadow.strength if shadow is not None else 0.0,
            )
        finally:
            self.ctx.depth_func = "<"

    def _combined_meshes_for_geometry(self, geometry: Any) -> list[tuple[str, Mesh]]:
        if self.ctx is None:
            raise RuntimeError("World renderer requires an OpenGL context to build combined lander meshes.")

        key = self._rocket_bounds_cache_key(geometry)
        cached = self.combined_mesh_cache.get(key)
        if cached is not None:
            return cached

        by_material: dict[str, list[tuple[np.ndarray, np.ndarray]]] = {}
        for primitive in geometry:
            material = str(_required_attr(primitive, "material", "geometry primitive"))
            vertices, indices = self._transformed_primitive_mesh(primitive)
            by_material.setdefault(material, []).append((vertices, indices))

        combined: list[tuple[str, Mesh]] = []
        for material, parts in by_material.items():
            vertices, indices = self._combine_mesh_parts(parts)
            combined.append((material, Mesh(self.ctx, vertices.reshape(-1), indices)))

        self._remember_combined_meshes(key, combined)
        return combined

    def _combined_depth_mesh_for_geometry(self, geometry: Any) -> Mesh:
        if self.ctx is None:
            raise RuntimeError("World renderer requires an OpenGL context to build combined shadow meshes.")

        key = self._rocket_bounds_cache_key(geometry)
        cached = self.combined_depth_mesh_cache.get(key)
        if cached is not None:
            return cached

        parts = [self._transformed_primitive_mesh(primitive) for primitive in geometry]
        vertices, indices = self._combine_mesh_parts(parts)
        mesh = Mesh(self.ctx, vertices.reshape(-1), indices)
        self._remember_combined_depth_mesh(key, mesh)
        return mesh

    def _remember_combined_meshes(self, key: tuple[object, ...], meshes: list[tuple[str, Mesh]]) -> None:
        self.combined_mesh_cache[key] = meshes
        while len(self.combined_mesh_cache) > self._combined_mesh_cache_limit:
            old_key = next(iter(self.combined_mesh_cache))
            if old_key == key:
                break
            self._release_combined_meshes(self.combined_mesh_cache.pop(old_key))

    def _remember_combined_depth_mesh(self, key: tuple[object, ...], mesh: Mesh) -> None:
        self.combined_depth_mesh_cache[key] = mesh
        while len(self.combined_depth_mesh_cache) > self._combined_depth_mesh_cache_limit:
            old_key = next(iter(self.combined_depth_mesh_cache))
            if old_key == key:
                break
            self._release_mesh(self.combined_depth_mesh_cache.pop(old_key))

    def _release_combined_meshes(self, meshes: list[tuple[str, Mesh]]) -> None:
        for _, mesh in meshes:
            self._release_mesh(mesh)

    def _release_mesh(self, mesh: Mesh) -> None:
        for vao in getattr(mesh, "_depth_vaos", {}).values():
            vao.release()
        mesh.vao.release()
        mesh.vbo.release()
        mesh.ibo.release()

    def _transformed_primitive_mesh(self, primitive: Any) -> tuple[np.ndarray, np.ndarray]:
        vertices, indices = self._primitive_mesh_arrays(primitive)
        local_model = _local_transform_matrix(_required_attr(primitive, "transform", "geometry primitive"))
        positions = vertices[:, 0:3]
        normals = vertices[:, 3:6]

        homogeneous = np.ones((len(positions), 4), dtype=np.float32)
        homogeneous[:, 0:3] = positions
        transformed_positions = (local_model @ homogeneous.T).T[:, 0:3]

        normal_matrix = np.linalg.inv(local_model[:3, :3]).T.astype(np.float32)
        transformed_normals = (normal_matrix @ normals.T).T
        normal_lengths = np.linalg.norm(transformed_normals, axis=1)
        valid = normal_lengths > 1.0e-9
        transformed_normals[valid] /= normal_lengths[valid, None]
        transformed_normals[~valid] = np.array([0.0, 1.0, 0.0], dtype=np.float32)

        transformed = np.empty_like(vertices)
        transformed[:, 0:3] = transformed_positions
        transformed[:, 3:6] = transformed_normals
        if not np.isfinite(transformed).all():
            raise RuntimeError("World renderer built non-finite combined C++ geometry.")
        return transformed.astype(np.float32), indices

    def _combine_mesh_parts(self, parts: list[tuple[np.ndarray, np.ndarray]]) -> tuple[np.ndarray, np.ndarray]:
        if not parts:
            raise RuntimeError("World renderer requires at least one C++ mesh part to combine.")

        vertices: list[np.ndarray] = []
        indices: list[np.ndarray] = []
        vertex_offset = 0
        for part_vertices, part_indices in parts:
            vertices.append(part_vertices)
            indices.append(part_indices.astype(np.uint32) + np.uint32(vertex_offset))
            vertex_offset += len(part_vertices)

        return np.vstack(vertices).astype(np.float32), np.concatenate(indices).astype(np.uint32)

    def _primitive_bounds_points(self, primitive: Any) -> np.ndarray:
        key = self._primitive_cache_key(primitive)
        cached = self.primitive_bounds_cache.get(key)
        if cached is not None:
            return cached

        vertices, _ = self._primitive_mesh_arrays(primitive)
        bounds_points = self._bounds_points(vertices[:, 0:3])
        if not np.isfinite(bounds_points).all():
            raise RuntimeError("World renderer received non-finite C++ primitive mesh bounds.")
        self.primitive_bounds_cache[key] = bounds_points
        return bounds_points

    def _rocket_local_bounds_points(self, geometry: Any) -> np.ndarray:
        key = self._rocket_bounds_cache_key(geometry)
        cached = self.rocket_bounds_cache.get(key)
        if cached is not None:
            return cached

        point_sets: list[np.ndarray] = []
        for primitive in geometry:
            bounds_points = self._primitive_bounds_points(primitive).astype(np.float64)
            local_model = _local_transform_matrix(
                _required_attr(primitive, "transform", "geometry primitive")
            ).astype(np.float64)
            homogeneous = np.ones((len(bounds_points), 4), dtype=np.float64)
            homogeneous[:, 0:3] = bounds_points
            transformed = (local_model @ homogeneous.T).T[:, 0:3]
            point_sets.append(transformed.astype(np.float32))

        if not point_sets:
            raise RuntimeError("World renderer requires C++ rocket geometry bounds.")

        bounds_points = self._bounds_points(np.vstack(point_sets))
        self.rocket_bounds_cache[key] = bounds_points
        return bounds_points

    def _bounds_points(self, positions: np.ndarray) -> np.ndarray:
        values = np.asarray(positions, dtype=np.float32)
        if values.ndim != 2 or values.shape[1] != 3 or len(values) == 0 or not np.isfinite(values).all():
            raise RuntimeError("World renderer requires finite C++ geometry bounds source points.")

        minimum = values.min(axis=0)
        maximum = values.max(axis=0)
        return np.array(
            [
                [minimum[0], minimum[1], minimum[2]],
                [minimum[0], minimum[1], maximum[2]],
                [minimum[0], maximum[1], minimum[2]],
                [minimum[0], maximum[1], maximum[2]],
                [maximum[0], minimum[1], minimum[2]],
                [maximum[0], minimum[1], maximum[2]],
                [maximum[0], maximum[1], minimum[2]],
                [maximum[0], maximum[1], maximum[2]],
            ],
            dtype=np.float32,
        )

    def _rocket_bounds_cache_key(self, geometry: Any) -> tuple[object, ...]:
        return tuple(
            (
                self._primitive_cache_key(primitive),
                self._transform_cache_key(_required_attr(primitive, "transform", "geometry primitive")),
            )
            for primitive in geometry
        )

    def _transform_cache_key(self, transform: Any) -> tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
        position = tuple(
            round(float(value), 3)
            for value in _required_vec3(
                _required_attr(transform, "position", "primitive transform"),
                "primitive.transform.position",
                dtype=np.float64,
            )
        )
        scale = tuple(
            round(float(value), 4)
            for value in _required_vec3(
                _required_attr(transform, "scale", "primitive transform"),
                "primitive.transform.scale",
                dtype=np.float64,
            )
        )
        orientation_values = np.asarray(
            _required_attr(transform, "orientation", "primitive transform"),
            dtype=np.float64,
        )
        if orientation_values.shape != (4,) or not np.isfinite(orientation_values).all():
            raise RuntimeError("World renderer requires finite C++ primitive.transform.orientation.")
        orientation = tuple(round(float(value), 5) for value in orientation_values)
        return position, orientation, scale

    def _primitive_cache_key(self, primitive: Any) -> tuple[object, ...]:
        dimensions = tuple(float(value) for value in _required_attr(primitive, "dimensions", "geometry primitive"))
        if len(dimensions) != 4 or not np.isfinite(dimensions).all():
            raise RuntimeError("World renderer requires finite C++ primitive dimensions for mesh cache identity.")
        return (
            str(_required_attr(primitive, "name", "geometry primitive")),
            _enum_name(_required_attr(primitive, "type", "geometry primitive")),
            str(_required_attr(primitive, "material", "geometry primitive")),
            dimensions,
            int(_required_attr(primitive, "segments", "geometry primitive")),
        )

    def _primitive_mesh_arrays(self, primitive: Any) -> tuple[np.ndarray, np.ndarray]:
        vertices = np.asarray(_required_attr(primitive, "mesh_vertices", "geometry primitive"), dtype=np.float32)
        indices = np.asarray(_required_attr(primitive, "mesh_indices", "geometry primitive"), dtype=np.uint32)
        if vertices.ndim != 2 or vertices.shape[1] != 6 or len(vertices) == 0:
            raise RuntimeError("World renderer requires C++ primitive mesh_vertices as an Nx6 array.")
        if indices.ndim != 1 or len(indices) == 0 or len(indices) % 3 != 0:
            raise RuntimeError("World renderer requires C++ primitive mesh_indices as triangle indices.")
        if not np.isfinite(vertices).all():
            raise RuntimeError("World renderer received non-finite C++ primitive mesh vertices.")
        if int(indices.max()) >= len(vertices):
            raise RuntimeError("World renderer received an out-of-range C++ primitive mesh index.")
        return vertices, indices
