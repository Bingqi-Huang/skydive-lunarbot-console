#!/usr/bin/env python3
"""Build a self-contained, articulated glTF 2.0 binary (lunarbot.glb) + joint metadata JSON
for the Three.js Digital Twin viewport in skydive-lunarbot-console.

Reads:
  - lunarbot_assets/scripts/robot_spec.json  (canonical CAD-exact links & joints)
  - skydive-lunarbot-console/assets/mjcf/meshes/  (CAD + multi-material PiperX OBJs)
  - skydive-lunarbot-console/assets/mjcf/textures/ (Tsinghua livery PNGs)

Writes:
  - skydive-lunarbot-console/web/public/models/lunarbot.glb
  - skydive-lunarbot-console/web/public/models/lunarbot_joints.json

Node convention (ROS Z-up, meters):
  - Every non-fixed joint `j` emits:
      joint_origin_<j>  (static translation=xyz, rotation=quat_xyzw(rpy))
        └── joint_<j>   (dynamic: Three.js sets quaternion/position along joint axis)
              └── <child_link_meshes & child joints>
  - Every fixed joint emits:
      fixed_<j>         (static translation=xyz, rotation=quat_xyzw(rpy))
        └── <child_link_meshes & child joints>
"""

from __future__ import annotations

import json
import math
import struct
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = Path(__file__).resolve().parent.parent
SPEC_PATH = REPO_ROOT.parent / "lunarbot_assets" / "scripts" / "robot_spec.json"
MESH_ROOT = REPO_ROOT / "assets" / "mjcf" / "meshes"
TEX_ROOT = REPO_ROOT / "assets" / "mjcf" / "textures"
OUT_DIR = REPO_ROOT / "web" / "public" / "models"


def srgb_to_linear(c: float) -> float:
    c = max(0.0, min(1.0, float(c)))
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def quat_xyzw_from_rpy(rpy: list[float]) -> list[float]:
    q = R.from_euler("xyz", rpy).as_quat()  # [x, y, z, w]
    return [float(x) for x in q]


def parse_mtl(mtl_path: Path) -> dict[str, dict[str, Any]]:
    mats: dict[str, dict[str, Any]] = {}
    if not mtl_path.exists():
        return mats
    cur: str | None = None
    for raw in mtl_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        key = parts[0]
        if key == "newmtl" and len(parts) >= 2:
            cur = parts[1]
            mats[cur] = {"kd": [0.75, 0.77, 0.80], "map_kd": None}
        elif cur is not None:
            if key == "Kd" and len(parts) >= 4:
                mats[cur]["kd"] = [float(parts[1]), float(parts[2]), float(parts[3])]
            elif key == "map_Kd" and len(parts) >= 2:
                mats[cur]["map_kd"] = parts[1]
    return mats


def parse_obj_by_material(obj_path: Path) -> tuple[np.ndarray, np.ndarray, dict[str, tuple[np.ndarray, np.ndarray | None]], dict[str, dict[str, Any]]]:
    """Parse OBJ into positions (N,3), uvs (M,2), and per-material triangle vertex/uv index arrays."""
    verts: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    mtl_file: Path | None = None
    cur_mat = "default"
    mat_v_idx: dict[str, list[tuple[int, int, int]]] = defaultdict(list)
    mat_vt_idx: dict[str, list[tuple[int, int, int]]] = defaultdict(list)
    mat_has_vt: dict[str, bool] = defaultdict(bool)

    for raw in obj_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("v "):
            p = line.split()
            verts.append((float(p[1]), float(p[2]), float(p[3])))
        elif line.startswith("vt "):
            p = line.split()
            uvs.append((float(p[1]), float(p[2])))
        elif line.startswith("mtllib "):
            mtl_file = obj_path.parent / line.split(None, 1)[1].strip()
        elif line.startswith("usemtl "):
            cur_mat = line.split(None, 1)[1].strip()
        elif line.startswith("f "):
            tokens = line.split()[1:]
            if len(tokens) < 3:
                continue
            v_ids: list[int] = []
            vt_ids: list[int] = []
            all_vt = True
            for tok in tokens:
                segs = tok.split("/")
                vi = int(segs[0])
                v_ids.append(vi - 1 if vi > 0 else len(verts) + vi)
                if len(segs) >= 2 and segs[1]:
                    vti = int(segs[1])
                    vt_ids.append(vti - 1 if vti > 0 else len(uvs) + vti)
                else:
                    all_vt = False
                    vt_ids.append(-1)
            for k in range(1, len(v_ids) - 1):
                mat_v_idx[cur_mat].append((v_ids[0], v_ids[k], v_ids[k + 1]))
                if all_vt:
                    mat_vt_idx[cur_mat].append((vt_ids[0], vt_ids[k], vt_ids[k + 1]))
                    mat_has_vt[cur_mat] = True

    v_arr = np.asarray(verts, dtype=np.float32) if verts else np.zeros((0, 3), dtype=np.float32)
    uv_arr = np.asarray(uvs, dtype=np.float32) if uvs else np.zeros((0, 2), dtype=np.float32)
    mats = parse_mtl(mtl_file) if mtl_file else {}

    groups: dict[str, tuple[np.ndarray, np.ndarray | None]] = {}
    for mname, tri_v in mat_v_idx.items():
        fv = np.asarray(tri_v, dtype=np.int32)
        fvt = np.asarray(mat_vt_idx[mname], dtype=np.int32) if mat_has_vt[mname] and len(mat_vt_idx[mname]) == len(tri_v) else None
        groups[mname] = (fv, fvt)
    return v_arr, uv_arr, groups, mats


def compute_vertex_normals(pos: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Compute area-weighted smooth vertex normals."""
    v0 = pos[faces[:, 0]]
    v1 = pos[faces[:, 1]]
    v2 = pos[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    norms = np.zeros_like(pos, dtype=np.float64)
    np.add.at(norms, faces[:, 0], fn)
    np.add.at(norms, faces[:, 1], fn)
    np.add.at(norms, faces[:, 2], fn)
    lens = np.linalg.norm(norms, axis=1, keepdims=True)
    lens = np.where(lens < 1e-12, 1.0, lens)
    return (norms / lens).astype(np.float32)


class GLBBuilder:
    def __init__(self) -> None:
        self.bin_buf = bytearray()
        self.buffer_views: list[dict[str, Any]] = []
        self.accessors: list[dict[str, Any]] = []
        self.images: list[dict[str, Any]] = []
        self.textures: list[dict[str, Any]] = []
        self.samplers: list[dict[str, Any]] = [{"magFilter": 9729, "minFilter": 9987, "wrapS": 33071, "wrapT": 33071}]
        self.materials: list[dict[str, Any]] = []
        self.meshes: list[dict[str, Any]] = []
        self.nodes: list[dict[str, Any]] = []

        self._mat_cache: dict[Any, int] = {}
        self._tex_cache: dict[str, int] = {}
        self._mesh_cache: dict[tuple[str, str | None, tuple[float, ...]], int] = {}

    def _pad4(self) -> None:
        rem = len(self.bin_buf) % 4
        if rem:
            self.bin_buf.extend(b"\x00" * (4 - rem))

    def add_buffer_view(self, data: bytes, target: int | None = None) -> int:
        self._pad4()
        offset = len(self.bin_buf)
        self.bin_buf.extend(data)
        bv: dict[str, Any] = {"buffer": 0, "byteOffset": offset, "byteLength": len(data)}
        if target is not None:
            bv["target"] = target
        idx = len(self.buffer_views)
        self.buffer_views.append(bv)
        return idx

    def add_accessor(
        self,
        arr: np.ndarray,
        comp_type: int,
        acc_type: str,
        target: int,
        with_minmax: bool = False,
    ) -> int:
        bv_idx = self.add_buffer_view(arr.tobytes(), target=target)
        acc: dict[str, Any] = {
            "bufferView": bv_idx,
            "componentType": comp_type,
            "count": int(len(arr)),
            "type": acc_type,
        }
        if with_minmax and len(arr) > 0:
            acc["min"] = [float(x) for x in arr.min(axis=0).tolist()]
            acc["max"] = [float(x) for x in arr.max(axis=0).tolist()]
        idx = len(self.accessors)
        self.accessors.append(acc)
        return idx

    def get_texture(self, tex_filename: str) -> int:
        if tex_filename in self._tex_cache:
            return self._tex_cache[tex_filename]
        raw = (TEX_ROOT / tex_filename).read_bytes()
        bv_idx = self.add_buffer_view(raw)
        img_idx = len(self.images)
        self.images.append({"bufferView": bv_idx, "mimeType": "image/png", "name": tex_filename})
        tex_idx = len(self.textures)
        self.textures.append({"sampler": 0, "source": img_idx})
        self._tex_cache[tex_filename] = tex_idx
        return tex_idx

    def get_material(
        self,
        rgba_srgb: tuple[float, float, float, float],
        texture_file: str | None = None,
        metallic: float = 0.12,
        roughness: float = 0.55,
    ) -> int:
        key = (
            tuple(round(c, 3) for c in rgba_srgb),
            texture_file,
            round(metallic, 2),
            round(roughness, 2),
        )
        if key in self._mat_cache:
            return self._mat_cache[key]
        pbr: dict[str, Any] = {
            "metallicFactor": metallic,
            "roughnessFactor": roughness,
        }
        if texture_file:
            pbr["baseColorFactor"] = [1.0, 1.0, 1.0, 1.0]
            pbr["baseColorTexture"] = {"index": self.get_texture(texture_file)}
        else:
            pbr["baseColorFactor"] = [
                round(srgb_to_linear(rgba_srgb[0]), 5),
                round(srgb_to_linear(rgba_srgb[1]), 5),
                round(srgb_to_linear(rgba_srgb[2]), 5),
                round(float(rgba_srgb[3]), 4),
            ]
        mat: dict[str, Any] = {"pbrMetallicRoughness": pbr, "doubleSided": True}
        idx = len(self.materials)
        self.materials.append(mat)
        self._mat_cache[key] = idx
        return idx

    def load_obj_mesh(self, rel_obj: str, fallback_rgba: list[float], panel_texture: str | None = None) -> int:
        key = (rel_obj, panel_texture, tuple(round(x, 3) for x in fallback_rgba))
        if key in self._mesh_cache:
            return self._mesh_cache[key]

        obj_path = MESH_ROOT / rel_obj
        v_all, uv_all, groups, mats = parse_obj_by_material(obj_path)
        primitives: list[dict[str, Any]] = []

        is_rubber = "wheel" in rel_obj
        is_metal = "piperx" in rel_obj or "lift" in rel_obj or "camera_pillar" in rel_obj

        for mname, (fv, fvt) in groups.items():
            if len(fv) == 0:
                continue

            use_tex = panel_texture if (panel_texture and mname == "panel_livery") else None

            if use_tex and fvt is not None and len(uv_all) > 0:
                # Pair unique (vi, vti) vertices so UVs stay exact
                pairs = np.stack([fv.ravel(), fvt.ravel()], axis=1)
                uniq, inv = np.unique(pairs, axis=0, return_inverse=True)
                pos = v_all[uniq[:, 0]].astype(np.float32)
                uv = uv_all[uniq[:, 1]].astype(np.float32).copy()
                # glTF UV V=0 is top; OBJ V=0 is bottom
                uv[:, 1] = 1.0 - uv[:, 1]
                faces = inv.reshape(-1, 3).astype(np.int32)
                norms = compute_vertex_normals(pos, faces)
                mat_idx = self.get_material((1.0, 1.0, 1.0, 1.0), texture_file=use_tex, metallic=0.05, roughness=0.45)
            else:
                uniq_v, inv = np.unique(fv.ravel(), return_inverse=True)
                pos = v_all[uniq_v].astype(np.float32)
                faces = inv.reshape(-1, 3).astype(np.int32)
                norms = compute_vertex_normals(pos, faces)
                uv = None
                if mname in mats:
                    kd = mats[mname]["kd"]
                    rgba = (kd[0], kd[1], kd[2], 1.0)
                else:
                    rgba = (fallback_rgba[0], fallback_rgba[1], fallback_rgba[2], fallback_rgba[3])
                metallic = 0.04 if is_rubber else (0.35 if is_metal else 0.14)
                roughness = 0.85 if is_rubber else (0.42 if is_metal else 0.55)
                mat_idx = self.get_material(rgba, metallic=metallic, roughness=roughness)

            pos_acc = self.add_accessor(pos, 5126, "VEC3", 34962, with_minmax=True)
            norm_acc = self.add_accessor(norms, 5126, "VEC3", 34962)
            attrs: dict[str, int] = {"POSITION": pos_acc, "NORMAL": norm_acc}
            if uv is not None:
                attrs["TEXCOORD_0"] = self.add_accessor(uv, 5126, "VEC2", 34962)

            idx_flat = faces.ravel()
            if len(pos) < 65535:
                idx_acc = self.add_accessor(idx_flat.astype(np.uint16), 5123, "SCALAR", 34963)
            else:
                idx_acc = self.add_accessor(idx_flat.astype(np.uint32), 5125, "SCALAR", 34963)

            primitives.append({"attributes": attrs, "indices": idx_acc, "material": mat_idx})

        mesh_idx = len(self.meshes)
        self.meshes.append({"name": rel_obj, "primitives": primitives})
        self._mesh_cache[key] = mesh_idx
        return mesh_idx

    def add_node(self, node: dict[str, Any]) -> int:
        idx = len(self.nodes)
        self.nodes.append(node)
        return idx

    def write_glb(self, out_path: Path, root_nodes: list[int]) -> None:
        self._pad4()
        gltf = {
            "asset": {"version": "2.0", "generator": "skydive-lunarbot-console/scripts/build_web_glb.py"},
            "scene": 0,
            "scenes": [{"name": "LunarBot", "nodes": root_nodes}],
            "nodes": self.nodes,
            "meshes": self.meshes,
            "materials": self.materials,
            "textures": self.textures,
            "images": self.images,
            "samplers": self.samplers,
            "accessors": self.accessors,
            "bufferViews": self.buffer_views,
            "buffers": [{"byteLength": len(self.bin_buf)}],
        }
        # Strip empty optional arrays per glTF 2.0 spec
        for opt_key in ("textures", "images", "samplers"):
            if not gltf[opt_key]:
                del gltf[opt_key]

        json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
        rem = len(json_bytes) % 4
        if rem:
            json_bytes += b" " * (4 - rem)

        total_len = 12 + 8 + len(json_bytes) + 8 + len(self.bin_buf)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open("wb") as fh:
            fh.write(struct.pack("<III", 0x46546C67, 2, total_len))
            fh.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
            fh.write(json_bytes)
            fh.write(struct.pack("<II", len(self.bin_buf), 0x004E4942))
            fh.write(self.bin_buf)


def fix_panel_mtl_paths() -> None:
    """Fix panel .mtl map_Kd paths inside skydive-lunarbot-console/assets/mjcf/meshes/panels/."""
    panel_dir = MESH_ROOT / "panels"
    for mtl in panel_dir.glob("*.mtl"):
        txt = mtl.read_text(encoding="utf-8")
        new_txt = txt.replace("../../../usd/textures/", "../../textures/")
        if new_txt != txt:
            mtl.write_text(new_txt, encoding="utf-8")


def main() -> None:
    fix_panel_mtl_paths()
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    children_of: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for jt in spec["joints"]:
        children_of[jt["parent"]].append(jt)

    builder = GLBBuilder()
    joints_meta: dict[str, dict[str, Any]] = {}

    def emit_link_visuals(link_name: str) -> list[int]:
        ldef = spec["links"][link_name]
        vis_nodes: list[int] = []
        for vis in ldef.get("visuals", []):
            mesh_idx = builder.load_obj_mesh(vis["mesh_mjcf"], vis["rgba"], panel_texture=vis.get("texture"))
            node: dict[str, Any] = {
                "name": f"vis_{link_name}__{vis['name']}",
                "mesh": mesh_idx,
                "extras": {"link": link_name},
            }
            if any(abs(v) > 1e-7 for v in vis["xyz"]):
                node["translation"] = [float(v) for v in vis["xyz"]]
            if any(abs(v) > 1e-7 for v in vis["rpy"]):
                node["rotation"] = quat_xyzw_from_rpy(vis["rpy"])
            vis_nodes.append(builder.add_node(node))
        return vis_nodes

    def build_subtree(link_name: str, node_name: str, xyz: list[float] | None = None, rpy: list[float] | None = None) -> int:
        child_ids = emit_link_visuals(link_name)
        for jt in children_of.get(link_name, []):
            jname = jt["name"]
            if jt["type"] == "fixed":
                # Skip empty leaf optical frames to keep GLB scene graph lean
                c_link = jt["child"]
                if not spec["links"][c_link].get("visuals") and not children_of.get(c_link):
                    continue
                cid = build_subtree(c_link, f"link_{c_link}", jt["xyz"], jt["rpy"])
                child_ids.append(cid)
            else:
                # Moving joint: static origin node -> dynamic joint node
                dyn_node_name = f"joint_{jname}"
                dyn_id = build_subtree(jt["child"], dyn_node_name, None, None)
                orig_node: dict[str, Any] = {
                    "name": f"joint_origin_{jname}",
                    "children": [dyn_id],
                }
                if any(abs(v) > 1e-7 for v in jt["xyz"]):
                    orig_node["translation"] = [float(v) for v in jt["xyz"]]
                if any(abs(v) > 1e-7 for v in jt["rpy"]):
                    orig_node["rotation"] = quat_xyzw_from_rpy(jt["rpy"])
                orig_id = builder.add_node(orig_node)
                child_ids.append(orig_id)
                joints_meta[jname] = {
                    "nodeName": dyn_node_name,
                    "linkName": jt["child"],
                    "type": jt["type"],
                    "axis": [float(x) for x in jt["axis"]],
                    "lower": float(jt.get("lower", -math.pi)),
                    "upper": float(jt.get("upper", math.pi)),
                }

        node: dict[str, Any] = {"name": node_name, "extras": {"link": link_name}}
        if xyz and any(abs(v) > 1e-7 for v in xyz):
            node["translation"] = [float(v) for v in xyz]
        if rpy and any(abs(v) > 1e-7 for v in rpy):
            node["rotation"] = quat_xyzw_from_rpy(rpy)
        if child_ids:
            node["children"] = child_ids
        return builder.add_node(node)

    root_id = build_subtree("base_footprint", "base_footprint")
    glb_path = OUT_DIR / "lunarbot.glb"
    meta_path = OUT_DIR / "lunarbot_joints.json"
    builder.write_glb(glb_path, [root_id])
    meta_path.write_text(json.dumps({"joints": joints_meta}, indent=2), encoding="utf-8")

    print(
        f"WROTE {glb_path} ({glb_path.stat().st_size / (1024*1024):.2f} MB) | "
        f"nodes={len(builder.nodes)}, meshes={len(builder.meshes)}, materials={len(builder.materials)}, "
        f"textures={len(builder.textures)}, moving_joints={len(joints_meta)}"
    )


if __name__ == "__main__":
    main()
