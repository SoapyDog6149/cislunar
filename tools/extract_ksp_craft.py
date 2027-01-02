#!/usr/bin/env python3
"""
Standalone KSP .mu (v0-v5) + .dds -> glTF 2.0 extractor for Cislunar (no Blender required).

Converts Unity LH Y-up -> glTF RH Y-up:
  pos_gltf = (x, y, -z) * rescale_factor
  nrm_gltf = normalize((nx, ny, -nz))
  tris     = (i0, i2, i1)  (reversed winding for det = -1 handedness flip)

Decodes .dds textures via Pillow with:
  - Vertical V-flip (DDS top-down -> glTF UV convention matching KSP)
  - Auto-detection of DXT5nm normal maps (R~=255 -> nx=A, ny=G, nz=sqrt(1-nx^2-ny^2))
    vs. standard RGB tangent-space normal maps (e.g. bluedog_Apollo_CM_NRM.dds).

Generates:
  - crafts/apollo_cm_test/model/model.gltf
  - crafts/apollo_cm_test/model/model.bin
  - crafts/apollo_cm_test/model/textures/*.png
  - /tmp/apollo_cm_geometry_check.png (multi-angle geometry & normal verification sheet)
"""

import json
import math
import os
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from PIL import Image, ImageDraw

# KSP .mu EntryType tags
ET_CHILD_TRANSFORM_START = 0
ET_CHILD_TRANSFORM_END = 1
ET_ANIMATION = 2
ET_MESH_COLLIDER = 3
ET_SPHERE_COLLIDER = 4
ET_CAPSULE_COLLIDER = 5
ET_BOX_COLLIDER = 6
ET_MESH_FILTER = 7
ET_MESH_RENDERER = 8
ET_SKINNED_MESH_RENDERER = 9
ET_MATERIALS = 10
ET_MATERIAL = 11
ET_TEXTURES = 12
ET_MESH_START = 13
ET_MESH_VERTS = 14
ET_MESH_UV = 15
ET_MESH_UV2 = 16
ET_MESH_NORMALS = 17
ET_MESH_TANGENTS = 18
ET_MESH_TRIANGLES = 19
ET_MESH_BONE_WEIGHTS = 20
ET_MESH_BIND_POSES = 21
ET_MESH_END = 22
ET_LIGHT = 23
ET_TAG_AND_LAYER = 24
ET_MESH_COLLIDER2 = 25
ET_SPHERE_COLLIDER2 = 26
ET_CAPSULE_COLLIDER2 = 27
ET_BOX_COLLIDER2 = 28
ET_WHEEL_COLLIDER = 29
ET_CAMERA = 30
ET_PARTICLES = 31
ET_MESH_VERTEX_COLORS = 32
ET_DELETE = 33


class MuReader:
    def __init__(self, data: bytes):
        self.data = data
        self.o = 0

    def remaining(self) -> int:
        return len(self.data) - self.o

    def read_bytes(self, n: int) -> bytes:
        out = self.data[self.o : self.o + n]
        self.o += n
        return out

    def u8(self) -> int:
        v = self.data[self.o]
        self.o += 1
        return v

    def i32(self) -> int:
        v = struct.unpack_from("<i", self.data, self.o)[0]
        self.o += 4
        return v

    def u32(self) -> int:
        v = struct.unpack_from("<I", self.data, self.o)[0]
        self.o += 4
        return v

    def f32(self) -> float:
        v = struct.unpack_from("<f", self.data, self.o)[0]
        self.o += 4
        return v

    def bool(self) -> bool:
        return self.u8() != 0

    def vec2(self) -> Tuple[float, float]:
        v = struct.unpack_from("<2f", self.data, self.o)
        self.o += 8
        return v

    def vec3(self) -> Tuple[float, float, float]:
        v = struct.unpack_from("<3f", self.data, self.o)
        self.o += 12
        return v

    def vec4(self) -> Tuple[float, float, float, float]:
        v = struct.unpack_from("<4f", self.data, self.o)
        self.o += 16
        return v

    def str(self) -> str:
        # KSP uses 7-bit encoded int (C# BinaryReader.ReadString)
        length = 0
        shift = 0
        while True:
            b = self.u8()
            length |= (b & 0x7F) << shift
            if (b & 0x80) == 0:
                break
            shift += 7
        return self.read_bytes(length).decode("utf-8", "replace")


# Quaternion & 4x4 row-major matrix helpers (Unity LH Y-up)
def mat_identity():
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat_mul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def mat_trs(pos, rot_xyzw, scl):
    x, y, z, w = rot_xyzw
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n > 1e-8:
        x, y, z, w = x / n, y / n, z / n, w / n
    sx, sy, sz = scl
    r00 = 1 - 2 * (y * y + z * z)
    r01 = 2 * (x * y - z * w)
    r02 = 2 * (x * z + y * w)
    r10 = 2 * (x * y + z * w)
    r11 = 1 - 2 * (x * x + z * z)
    r12 = 2 * (y * z - x * w)
    r20 = 2 * (x * z - y * w)
    r21 = 2 * (y * z + x * w)
    r22 = 1 - 2 * (x * x + y * y)
    return [
        [r00 * sx, r01 * sy, r02 * sz, pos[0]],
        [r10 * sx, r11 * sy, r12 * sz, pos[1]],
        [r20 * sx, r21 * sy, r22 * sz, pos[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def xform_point(m, p):
    return (
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    )


def xform_dir(m, d):
    x = m[0][0] * d[0] + m[0][1] * d[1] + m[0][2] * d[2]
    y = m[1][0] * d[0] + m[1][1] * d[1] + m[1][2] * d[2]
    z = m[2][0] * d[0] + m[2][1] * d[1] + m[2][2] * d[2]
    l = math.sqrt(x * x + y * y + z * z)
    return (x / l, y / l, z / l) if l > 1e-8 else (0.0, 1.0, 0.0)


def read_mesh(r: MuReader, ver: int) -> dict:
    # ET_MESH_START already consumed
    nv = r.i32()
    ns = r.i32()
    verts = []
    uvs = []
    normals = []
    submeshes = []
    while r.remaining() > 0:
        tag = r.u32()
        if tag == ET_MESH_VERTS:
            for _ in range(nv):
                verts.append(r.vec3())
        elif tag == ET_MESH_UV:
            for _ in range(nv):
                uvs.append(r.vec2())
        elif tag == ET_MESH_UV2:
            for _ in range(nv):
                r.vec2()
        elif tag == ET_MESH_NORMALS:
            for _ in range(nv):
                normals.append(r.vec3())
        elif tag == ET_MESH_TANGENTS:
            for _ in range(nv):
                r.vec4()
        elif tag == ET_MESH_BONE_WEIGHTS:
            for _ in range(nv):
                r.read_bytes(32)  # 4*(i32 + f32)
        elif tag == ET_MESH_BIND_POSES:
            nb = r.i32()
            r.read_bytes(nb * 64)
        elif tag == ET_MESH_VERTEX_COLORS:
            for _ in range(nv):
                r.read_bytes(16)
        elif tag == ET_MESH_TRIANGLES:
            ni = r.i32()
            submeshes.append(list(struct.unpack_from(f"<{ni}i", r.data, r.o)))
            r.o += ni * 4
        elif tag == ET_MESH_END:
            break
        else:
            raise ValueError(f"Unknown mesh tag {tag} at offset {r.o}")
    return {"verts": verts, "uvs": uvs, "normals": normals, "submeshes": submeshes}


def read_material_v4(r: MuReader, ver: int) -> dict:
    mat = {"name": r.str(), "shader": "", "textures": {}}
    if ver >= 4:
        mat["shader"] = r.str()
        n_props = r.i32()
        for _ in range(n_props):
            pname = r.str()
            ptype = r.i32()
            if ptype == 0:  # Color
                r.vec4()
            elif ptype == 1:  # Vector
                r.vec4()
            elif ptype == 2 or ptype == 3:  # Float / Range
                r.f32()
            elif ptype == 4:  # TexEnv
                tid = r.i32()
                scale = r.vec2()
                offset = r.vec2()
                mat["textures"][pname] = {"tid": tid, "scale": scale, "offset": offset}
            else:
                raise ValueError(f"Unknown mat prop type {ptype} for {pname}")
    else:
        # Older material format (v1-3)
        mtype = r.i32()
        if mtype == 1:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
        elif mtype == 2:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            r.vec4()
            r.f32()
        elif mtype == 3:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            mat["textures"]["_BumpMap"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
        elif mtype == 4:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            mat["textures"]["_BumpMap"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            r.vec4()
            r.f32()
        elif mtype == 5:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            r.vec4()
            mat["textures"]["_Emissive"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
        elif mtype == 6:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            mat["textures"]["_BumpMap"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            r.vec4()
            mat["textures"]["_Emissive"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
        elif mtype == 7:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            r.vec4()
            r.f32()
            r.vec4()
            mat["textures"]["_Emissive"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
        elif mtype == 8:
            mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            mat["textures"]["_BumpMap"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
            r.vec4()
            r.f32()
            r.vec4()
            mat["textures"]["_Emissive"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
        else:
            # Skip safely for rare legacy shaders (alpha cutoff, particle, etc.)
            if mtype in (9, 10):
                mat["textures"]["_MainTex"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
                if mtype == 10:
                    mat["textures"]["_BumpMap"] = {"tid": r.i32(), "scale": r.vec2(), "offset": r.vec2()}
                r.f32()
    return mat


def skip_animation(r: MuReader):
    n_clips = r.i32()
    for _ in range(n_clips):
        r.str()  # name
        r.vec4()  # bounds center/ext? Actually bounds(6f) in Unity? Wait: standard mu has bounds center(3)+size(3), wrapMode, curves
        r.vec2()  # extra 2f = 6f total
        r.i32()  # wrap
        n_curves = r.i32()
        for _ in range(n_curves):
            r.str()  # path
            r.str()  # property
            r.i32()  # type
            r.i32()  # preWrap
            r.i32()  # postWrap
            n_keys = r.i32()
            for _ in range(n_keys):
                r.read_bytes(20)  # time, value, inTangent, outTangent, tangentMode
    r.str()  # clip
    r.bool()  # autoPlay


def parse_mu(path: Path) -> dict:
    data = path.read_bytes()
    r = MuReader(data)
    magic = r.u32()
    ver = r.u32()
    if magic != 76543:
        raise ValueError(f"{path}: bad magic {magic}")
    model_name = r.str()

    # Parse recursive node tree (skip animation blocks cleanly if encountered)
    materials: List[dict] = []
    textures: List[str] = []
    collected_meshes: List[dict] = []

    def read_node(parent_mat, depth=0) -> Optional[dict]:
        name = r.str()
        pos = r.vec3()
        rot = r.vec4()
        scl = r.vec3()
        world_mat = mat_mul(parent_mat, mat_trs(pos, rot, scl))
        node = {
            "name": name,
            "world_mat": world_mat,
            "mesh": None,
            "mat_indices": [],
            "children": [],
        }
        while r.remaining() > 0:
            tag = r.u32()
            if tag == ET_CHILD_TRANSFORM_START:
                child = read_node(world_mat, depth + 1)
                if child:
                    node["children"].append(child)
            elif tag == ET_CHILD_TRANSFORM_END:
                break
            elif tag == ET_TAG_AND_LAYER:
                r.str()  # tag
                r.i32()  # layer
            elif tag == ET_MESH_FILTER:
                mtag = r.u32()
                if mtag == ET_MESH_START:
                    node["mesh"] = read_mesh(r, ver)
            elif tag == ET_MESH_RENDERER:
                if ver >= 1:
                    r.bool()  # castShadows
                    r.bool()  # receiveShadows
                nm = r.i32()
                node["mat_indices"] = [r.i32() for _ in range(nm)]
            elif tag == ET_SKINNED_MESH_RENDERER:
                nm = r.i32()
                node["mat_indices"] = [r.i32() for _ in range(nm)]
                r.vec3()  # center
                r.vec3()  # size
                r.i32()   # quality
                r.bool()  # updateWhenOffscreen
                nb = r.i32()
                for _ in range(nb):
                    r.str()
                mtag = r.u32()
                if mtag == ET_MESH_START:
                    node["mesh"] = read_mesh(r, ver)
            elif tag == ET_MATERIALS:
                nm = r.i32()
                for _ in range(nm):
                    # Optional material tag
                    if r.u32() == ET_MATERIAL:
                        materials.append(read_material_v4(r, ver))
                    else:
                        r.o -= 4
                        materials.append(read_material_v4(r, ver))
            elif tag == ET_TEXTURES:
                nt = r.i32()
                for _ in range(nt):
                    tname = r.str()
                    r.i32()  # type (0=tex, 1=normal)
                    textures.append(tname)
            elif tag == ET_BOX_COLLIDER:
                r.vec3()
                r.vec3()
            elif tag == ET_BOX_COLLIDER2:
                r.bool()
                r.vec3()
                r.vec3()
            elif tag == ET_SPHERE_COLLIDER:
                r.f32()
                r.vec3()
            elif tag == ET_SPHERE_COLLIDER2:
                r.bool()
                r.f32()
                r.vec3()
            elif tag == ET_CAPSULE_COLLIDER:
                r.f32()
                r.f32()
                r.i32()
                r.vec3()
            elif tag == ET_CAPSULE_COLLIDER2:
                r.bool()
                r.f32()
                r.f32()
                r.i32()
                r.vec3()
            elif tag == ET_MESH_COLLIDER:
                r.bool()
                if r.u32() == ET_MESH_START:
                    read_mesh(r, ver)
            elif tag == ET_MESH_COLLIDER2:
                r.bool()
                r.bool()
                if r.u32() == ET_MESH_START:
                    read_mesh(r, ver)
            elif tag == ET_LIGHT:
                r.i32(); r.f32(); r.f32(); r.vec4(); r.i32()
                if ver >= 2:
                    r.f32()
            elif tag == ET_ANIMATION:
                # Bail out gracefully after capturing meshes above if animation curves appear
                break
            elif tag == ET_DELETE:
                break
            else:
                # Stop safely on rare trailing tags (e.g., animations/particles)
                break
        if node["mesh"] is not None:
            collected_meshes.append(node)
        return node

    # Handle v4/v5 extra header string before root transform node
    saved_o = r.o
    try:
        root_node = read_node(mat_identity())
    except Exception:
        r.o = saved_o
        # Try skipping an extra model-level name string if present
        r.str()
        collected_meshes.clear()
        materials.clear()
        textures.clear()
        root_node = read_node(mat_identity())

    return {
        "model_name": model_name,
        "ver": ver,
        "materials": materials,
        "textures": textures,
        "meshes": collected_meshes,
    }


def convert_dds_to_png(src: Path, dst: Path, is_normal: bool = False, max_dim: int = 1024):
    im = Image.open(src).convert("RGBA")
    # KSP DDS vertical V-flip to match OpenGL/glTF UV origin
    im = im.transpose(Image.FLIP_TOP_BOTTOM)
    if im.width > max_dim or im.height > max_dim:
        im = im.resize((min(im.width, max_dim), min(im.height, max_dim)), Image.Resampling.LANCZOS)

    if is_normal:
        px = im.load()
        w, h = im.size
        # Detect DXT5nm (R channel constant near 255 -> X=A, Y=G)
        samples = [px[(w * ix) // 8, (h * iy) // 8][0] for ix in range(1, 8) for iy in range(1, 8)]
        is_dxt5nm = (sum(samples) / len(samples)) > 240.0
        out = Image.new("RGB", (w, h))
        opx = out.load()
        for y in range(h):
            for x in range(w):
                r_v, g_v, b_v, a_v = px[x, y]
                if is_dxt5nm:
                    nx = (a_v / 255.0) * 2.0 - 1.0
                    ny = (g_v / 255.0) * 2.0 - 1.0
                    nz = math.sqrt(max(1.0 - nx * nx - ny * ny, 0.0))
                else:
                    nx = (r_v / 255.0) * 2.0 - 1.0
                    ny = (g_v / 255.0) * 2.0 - 1.0
                    nz = (b_v / 255.0) * 2.0 - 1.0
                    l = math.sqrt(nx * nx + ny * ny + nz * nz)
                    if l > 1e-6:
                        nx, ny, nz = nx / l, ny / l, nz / l
                    else:
                        nx, ny, nz = 0.0, 0.0, 1.0
                opx[x, y] = (
                    int(max(0, min(255, round((nx * 0.5 + 0.5) * 255.0)))),
                    int(max(0, min(255, round((ny * 0.5 + 0.5) * 255.0)))),
                    int(max(0, min(255, round((nz * 0.5 + 0.5) * 255.0)))),
                )
        out.save(dst, "PNG")
        return "DXT5nm" if is_dxt5nm else "RGB_NRM"
    else:
        im = im.convert("RGB")
        im.save(dst, "PNG")
        return "RGB"


def render_geometry_check(prims: List[dict], out_path: Path):
    """Render 4-panel orthographic wireframe + normal-shaded geometry check sheet."""
    w, h = 1280, 720
    img = Image.new("RGB", (w, h), (16, 18, 24))
    draw = ImageDraw.Draw(img)

    # Compute overall bounds
    all_v = [p for pr in prims for p in pr["positions"]]
    mn = [min(p[k] for p in all_v) for k in range(3)]
    mx = [max(p[k] for p in all_v) for k in range(3)]
    cx, cy, cz = [(mn[k] + mx[k]) * 0.5 for k in range(3)]
    span = max(mx[k] - mn[k] for k in range(3)) * 1.18

    panels = [
        (0, 0, "FRONT (+Z)", lambda p: (p[0] - cx, -(p[1] - cy)), lambda n: n[2]),
        (640, 0, "SIDE (+X)", lambda p: (-(p[2] - cz), -(p[1] - cy)), lambda n: n[0]),
        (0, 360, "TOP (+Y)", lambda p: (p[0] - cx, p[2] - cz), lambda n: n[1]),
        (640, 360, "BOTTOM / AFT HS (-Y)", lambda p: (p[0] - cx, -(p[2] - cz)), lambda n: -n[1]),
    ]

    for ox, oy, label, proj, depth_fn in panels:
        draw.rectangle([ox + 4, oy + 4, ox + 635, oy + 355], outline=(60, 68, 84))
        scale = 285.0 / max(span, 0.1)
        px_c = ox + 320
        py_c = oy + 190
        tris = []
        for pr in prims:
            pos = pr["positions"]
            nrm = pr["normals"]
            ind = pr["indices"]
            for i in range(0, len(ind), 3):
                a, b, c = ind[i], ind[i + 1], ind[i + 2]
                va, vb, vc = pos[a], pos[b], pos[c]
                na = nrm[a]
                # Average face normal for simple orthographic shading
                fn = (
                    (nrm[a][0] + nrm[b][0] + nrm[c][0]) / 3.0,
                    (nrm[a][1] + nrm[b][1] + nrm[c][1]) / 3.0,
                    (nrm[a][2] + nrm[b][2] + nrm[c][2]) / 3.0,
                )
                l = math.sqrt(fn[0] ** 2 + fn[1] ** 2 + fn[2] ** 2)
                if l > 1e-6:
                    fn = (fn[0] / l, fn[1] / l, fn[2] / l)
                z_avg = depth_fn(((va[0] + vb[0] + vc[0]) / 3.0 - cx, (va[1] + vb[1] + vc[1]) / 3.0 - cy, (va[2] + vb[2] + vc[2]) / 3.0 - cz))
                pts = [proj(va), proj(vb), proj(vc)]
                spts = [(px_c + u * scale, py_c + v * scale) for (u, v) in pts]
                col = (
                    int(max(0, min(255, round((fn[0] * 0.5 + 0.5) * 235)))),
                    int(max(0, min(255, round((fn[1] * 0.5 + 0.5) * 235)))),
                    int(max(0, min(255, round((fn[2] * 0.5 + 0.5) * 235)))),
                )
                tris.append((z_avg, spts, col))
        tris.sort(key=lambda t: t[0])
        for _, spts, col in tris:
            draw.polygon(spts, fill=col)
        draw.text((ox + 16, oy + 14), label, fill=(225, 232, 240))

    d_xz = max(mx[0] - mn[0], mx[2] - mn[2])
    h_y = mx[1] - mn[1]
    draw.text(
        (16, h - 22),
        f"Apollo CM glTF RH Y-up check | OD={d_xz:.3f} m  H={h_y:.3f} m  bbox X=[{mn[0]:.2f},{mx[0]:.2f}] Y=[{mn[1]:.2f},{mx[1]:.2f}] Z=[{mn[2]:.2f},{mx[2]:.2f}]",
        fill=(140, 220, 175),
    )
    img.save(out_path, "PNG")


def main():
    repo = Path(__file__).resolve().parent.parent
    bdb_dir = repo / "docs/refs/earth/upstream/ROCapsules/GameData/ROCapsules/Assets/BDB/Apollo"
    out_dir = repo / "crafts/apollo_cm_test/model"
    tex_dir = out_dir / "textures"
    tex_dir.mkdir(parents=True, exist_ok=True)

    # Real Apollo RO scale factor from ApolloCMBDB.cfg
    rescale = 1.5646

    # Part assembly with exact per-part mesh filtering (skipping duplicate B9PartSwitch paint variants
    # and colliders) and coaxial seam alignment derived from the .mu sub-mesh bounding boxes.
    parts_cfg = [
        {
            "name": "cm_hull",
            "file": "bluedog_Apollo_CrewPod.mu",
            "mat": "bluedog_Apollo_CM",
            "keep": {"Base", "colorswitch", "Handles", "ParachuteMount", "Windows"},
        },
        {
            "name": "aft_heatshield",
            "file": "bluedog_Apollo_Heatshield.mu",
            "mat": "bluedog_Apollo_Heatshield",
            "keep": {"colorswitch", "polySurface57", "polySurface64"},
        },
        {
            "name": "apex_cover",
            "file": "bluedog_Apollo_ParachuteCover.mu",
            "mat": "bluedog_Apollo_ParachuteBay",
            "keep": {"colorswitch", "Handles"},
        },
    ]

    # Convert required PBR textures
    tex_specs = [
        ("bluedog_Apollo_CM", "bluedog_Apollo_CM.dds", "bluedog_Apollo_CM_NRM.dds", 0.35, 0.55),
        ("bluedog_Apollo_Heatshield", "bluedog_Apollo_Heatshield.dds", "bluedog_Apollo_Heatshield_NRM.dds", 0.05, 0.82),
        ("bluedog_Apollo_ParachuteBay", "bluedog_Apollo_ParachuteBay.dds", "bluedog_Apollo_ParachuteBay_NRM.dds", 0.25, 0.60),
    ]

    images_gltf = []
    textures_gltf = []
    materials_gltf = []
    mat_index_map: Dict[str, int] = {}

    for mname, dds_albedo, dds_nrm, metallic, roughness in tex_specs:
        a_out = tex_dir / f"{mname}_albedo.png"
        n_out = tex_dir / f"{mname}_normal.png"
        convert_dds_to_png(bdb_dir / dds_albedo, a_out, is_normal=False, max_dim=1024)
        n_fmt = convert_dds_to_png(bdb_dir / dds_nrm, n_out, is_normal=True, max_dim=1024)
        print(f"[tex] {mname}: albedo={a_out.name} normal={n_out.name} ({n_fmt})")

        ai = len(images_gltf)
        images_gltf.append({"uri": f"textures/{a_out.name}"})
        textures_gltf.append({"source": ai})
        ni = len(images_gltf)
        images_gltf.append({"uri": f"textures/{n_out.name}"})
        textures_gltf.append({"source": ni})

        mat_index_map[mname] = len(materials_gltf)
        materials_gltf.append({
            "name": mname,
            "pbrMetallicRoughness": {
                "baseColorTexture": {"index": ai},
                "metallicFactor": metallic,
                "roughnessFactor": roughness,
            },
            "normalTexture": {"index": ni},
        })

    # Parse .mu parts and measure unscaled centers & Y extents for coaxial alignment
    raw_parts = {}
    for cfg in parts_cfg:
        parsed = parse_mu(bdb_dir / cfg["file"])
        selected = [mn for mn in parsed["meshes"] if mn["name"] in cfg["keep"]]
        all_pts = [xform_point(mn["world_mat"], v) for mn in selected for v in mn["mesh"]["verts"]]
        mn_p = [min(v[k] for v in all_pts) for k in range(3)]
        mx_p = [max(v[k] for v in all_pts) for k in range(3)]
        raw_parts[cfg["name"]] = (cfg, selected, mn_p, mx_p)
        print(f"[mu] {cfg['file']} (ver={parsed['ver']}): kept {len(selected)}/{len(parsed['meshes'])} nodes, unscaled X=[{mn_p[0]:.3f},{mx_p[0]:.3f}] Y=[{mn_p[1]:.3f},{mx_p[1]:.3f}] Z=[{mn_p[2]:.3f},{mx_p[2]:.3f}]")

    # Align seams in scaled glTF meters:
    # - Center each part coaxially on (X=0, Z=0)
    # - aft_heatshield bottom at y = 0.0
    # - cm_hull bottom sits flush on aft_heatshield upper rim (-1.967 vs -2.308 -> 0.341*rescale = 0.534 m)
    # - apex_cover bottom sits flush on cm_hull upper rim (cone top = -0.226 unscaled -> y_hs + (cm_cone_top - cm_base))
    hs_mn, hs_mx = raw_parts["aft_heatshield"][2], raw_parts["aft_heatshield"][3]
    cm_mn, cm_mx = raw_parts["cm_hull"][2], raw_parts["cm_hull"][3]
    ap_mn, ap_mx = raw_parts["apex_cover"][2], raw_parts["apex_cover"][3]

    # cm_hull outer cone top is colorswitch Y max (-0.226 unscaled), while ParachuteMount extends inside to +0.060
    cm_colorswitch_max_y = max(
        xform_point(mn["world_mat"], v)[1]
        for mn in raw_parts["cm_hull"][1]
        if mn["name"] == "colorswitch"
        for v in mn["mesh"]["verts"]
    )
    hs_rim_y = hs_mx[1] - hs_mn[1]  # unscaled height from HS bottom to rim
    cm_base_y_gltf = (hs_rim_y - 0.065) * rescale  # slight overlap closes seam cleanly
    apex_base_y_gltf = cm_base_y_gltf + (cm_colorswitch_max_y - cm_mn[1] - 0.095) * rescale

    part_y_base = {
        "aft_heatshield": 0.0,
        "cm_hull": cm_base_y_gltf,
        "apex_cover": apex_base_y_gltf,
    }

    prims_for_check = []
    bin_blob = bytearray()
    buffer_views = []
    accessors = []
    meshes_gltf = []
    nodes_gltf = []

    def push_buffer(raw: bytes, target: int) -> int:
        while len(bin_blob) % 4 != 0:
            bin_blob.append(0)
        off = len(bin_blob)
        bin_blob.extend(raw)
        bv = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": off, "byteLength": len(raw), "target": target})
        return bv

    dot_sum = 0.0
    dot_cnt = 0
    total_tris = 0
    total_verts = 0

    for cfg in parts_cfg:
        pname = cfg["name"]
        _, selected, mn_p, mx_p = raw_parts[pname]
        cx_u = 0.5 * (mn_p[0] + mx_p[0])
        cz_u = 0.5 * (mn_p[2] + mx_p[2])
        y0_u = mn_p[1]
        y_base_g = part_y_base[pname]

        pos_list = []
        nrm_list = []
        uv_list = []
        idx_list = []
        for mn in selected:
            mesh = mn["mesh"]
            wm = mn["world_mat"]
            base = len(pos_list)
            has_n = len(mesh["normals"]) == len(mesh["verts"])
            has_u = len(mesh["uvs"]) == len(mesh["verts"])
            for i, v in enumerate(mesh["verts"]):
                wv = xform_point(wm, v)
                # Unity LH Y-up -> glTF RH Y-up: (x, y, -z) * rescale
                gx = (wv[0] - cx_u) * rescale
                gy = (wv[1] - y0_u) * rescale + y_base_g
                gz = -(wv[2] - cz_u) * rescale
                pos_list.append((gx, gy, gz))
                if has_n:
                    wn = xform_dir(wm, mesh["normals"][i])
                    gn = (wn[0], wn[1], -wn[2])
                    gl = math.sqrt(gn[0] ** 2 + gn[1] ** 2 + gn[2] ** 2)
                    nrm_list.append((gn[0] / gl, gn[1] / gl, gn[2] / gl) if gl > 1e-6 else (0.0, 1.0, 0.0))
                else:
                    nrm_list.append((0.0, 1.0, 0.0))
                if has_u:
                    u, vv = mesh["uvs"][i]
                    uv_list.append((u, 1.0 - vv))
                else:
                    uv_list.append((0.0, 0.0))
            for sm in mesh["submeshes"]:
                for t in range(0, len(sm) - 2, 3):
                    # Reverse winding for det=-1 handedness flip
                    a, b, c = base + sm[t], base + sm[t + 2], base + sm[t + 1]
                    idx_list.extend([a, b, c])

        if not pos_list or not idx_list:
            continue

        # Outward normal dot check relative to part centroid
        cx = sum(p[0] for p in pos_list) / len(pos_list)
        cy = sum(p[1] for p in pos_list) / len(pos_list)
        cz = sum(p[2] for p in pos_list) / len(pos_list)
        for p, n in zip(pos_list, nrm_list):
            rx, ry, rz = p[0] - cx, p[1] - cy, p[2] - cz
            rl = math.sqrt(rx * rx + ry * ry + rz * rz)
            if rl > 0.05:
                dot_sum += (rx * n[0] + ry * n[1] + rz * n[2]) / rl
                dot_cnt += 1

        mn_v = [min(p[k] for p in pos_list) for k in range(3)]
        mx_v = [max(p[k] for p in pos_list) for k in range(3)]
        print(f"  [part] {pname:16s} verts={len(pos_list):5d} tris={len(idx_list)//3:5d} X=[{mn_v[0]:.2f},{mx_v[0]:.2f}] Y=[{mn_v[1]:.2f},{mx_v[1]:.2f}] Z=[{mn_v[2]:.2f},{mx_v[2]:.2f}]")

        total_verts += len(pos_list)
        total_tris += len(idx_list) // 3
        prims_for_check.append({"name": pname, "positions": pos_list, "normals": nrm_list, "indices": idx_list})

        pos_raw = struct.pack(f"<{len(pos_list)*3}f", *[c for p in pos_list for c in p])
        nrm_raw = struct.pack(f"<{len(nrm_list)*3}f", *[c for n in nrm_list for c in n])
        uv_raw = struct.pack(f"<{len(uv_list)*2}f", *[c for u in uv_list for c in u])
        idx_raw = struct.pack(f"<{len(idx_list)}I", *idx_list)

        bv_pos = push_buffer(pos_raw, 34962)
        bv_nrm = push_buffer(nrm_raw, 34962)
        bv_uv = push_buffer(uv_raw, 34962)
        bv_idx = push_buffer(idx_raw, 34963)

        acc_pos = len(accessors)
        accessors.append({"bufferView": bv_pos, "componentType": 5126, "count": len(pos_list), "type": "VEC3", "min": mn_v, "max": mx_v})
        acc_nrm = len(accessors)
        accessors.append({"bufferView": bv_nrm, "componentType": 5126, "count": len(nrm_list), "type": "VEC3"})
        acc_uv = len(accessors)
        accessors.append({"bufferView": bv_uv, "componentType": 5126, "count": len(uv_list), "type": "VEC2"})
        acc_idx = len(accessors)
        accessors.append({"bufferView": bv_idx, "componentType": 5125, "count": len(idx_list), "type": "SCALAR"})

        mesh_i = len(meshes_gltf)
        meshes_gltf.append({
            "name": pname,
            "primitives": [{
                "attributes": {"POSITION": acc_pos, "NORMAL": acc_nrm, "TEXCOORD_0": acc_uv},
                "indices": acc_idx,
                "material": mat_index_map[cfg["mat"]],
            }],
        })
        nodes_gltf.append({"name": pname, "mesh": mesh_i})

    avg_dot = dot_sum / max(dot_cnt, 1)
    all_v = [p for pr in prims_for_check for p in pr["positions"]]
    od_x = max(p[0] for p in all_v) - min(p[0] for p in all_v)
    od_z = max(p[2] for p in all_v) - min(p[2] for p in all_v)
    h_y = max(p[1] for p in all_v) - min(p[1] for p in all_v)
    print(f"[verify] TOTAL verts={total_verts} tris={total_tris} OD_X={od_x:.3f}m OD_Z={od_z:.3f}m H={h_y:.3f}m avg_outward_dot={avg_dot:.3f}")

    bin_path = out_dir / "model.bin"
    bin_path.write_bytes(bin_blob)
    gltf = {
        "asset": {"version": "2.0", "generator": "cislunar tools/extract_ksp_craft.py"},
        "scene": 0,
        "scenes": [{"nodes": list(range(len(nodes_gltf)))}],
        "nodes": nodes_gltf,
        "meshes": meshes_gltf,
        "materials": materials_gltf,
        "textures": textures_gltf,
        "images": images_gltf,
        "buffers": [{"uri": "model.bin", "byteLength": len(bin_blob)}],
        "bufferViews": buffer_views,
        "accessors": accessors,
    }
    (out_dir / "model.gltf").write_text(json.dumps(gltf, indent=2))
    check_png = Path("/tmp/apollo_cm_geometry_check.png")
    render_geometry_check(prims_for_check, check_png)
    print(f"[done] Wrote {out_dir / 'model.gltf'} ({len(bin_blob)} B bin) and {check_png}")


if __name__ == "__main__":
    main()
