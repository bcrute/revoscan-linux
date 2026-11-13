"""The dense fit's solve rounds on the GPU: OpenGL 4.3 compute shaders in double precision.

:mod:`scanner3d.dense_fit` is the reference and is what runs wherever there
is no GPU. This module does the per-point work of the same rounds (carrying
the points, asking the target's cameras whether they could have seen them,
finding each its partner, the residuals, and the sums a round is solved
from) in shaders, for every start of a search at once. The trimming
thresholds and the six-by-six solve stay on the CPU, in the reference's own
functions. The sums are taken in another order than numpy takes them, so an
answer is the reference's to rounding and not to the last bit.

One :class:`GpuFit` owns one OpenGL context and is used from the thread that
made it. Nothing here chooses to use it: see :func:`scanner3d.dense_fit.fit_on`.
"""

from __future__ import annotations

import math
from collections import OrderedDict
from collections.abc import Sequence
from typing import Any

import numpy as np

from scanner3d import dense_fit as d

#: Cells of the search grid are at least this wide, however fine the gate:
#: narrower ones are more cells to send than they save points to look through.
CELL_MM = 2.0
#: Targets whose grids are kept on the GPU, most recently used last.
KEPT_TARGETS = 16
_VIEW = 20  # doubles a view takes in its buffer
_SUMS = 40  # doubles a start's sums take
_ASKED = 20  # doubles a start's thresholds and settings take

_SEES = """
uniform int view_count; uniform double hidden; uniform double margin;
// a / b to the last bit or nearly: the driver's own double division is not.
double over(double a, double b) { double q = a / b; return q + (a - q * b) / b; }
bool sees(dvec3 p) {
    if (view_count == 0) return true;
    for (int v = 0; v < view_count; ++v) {
        int b = v * 20;
        dvec3 q = dvec3(
            views[b]*p.x + views[b+1]*p.y + views[b+2]*p.z + views[b+9],
            views[b+3]*p.x + views[b+4]*p.y + views[b+5]*p.z + views[b+10],
            views[b+6]*p.x + views[b+7]*p.y + views[b+8]*p.z + views[b+11]);
        if (!(q.z > 0.0LF)) continue;
        double col = over(q.x * views[b+12], q.z) + views[b+14];
        double row = over(q.y * views[b+13], q.z) + views[b+15];
        double width = views[b+16]; double height = views[b+17];
        if (!(col >= margin && col <= width - 1.0LF - margin
              && row >= margin && row <= height - 1.0LF - margin)) continue;
        if (views[b+18] == 0.0LF) return true;
        int at = int(views[b+19]) + int(roundEven(row)) * int(width) + int(roundEven(col));
        if (q.z <= views[at] + hidden) return true;
    }
    return false;
}
dvec3 carried(uint r, dvec3 s) {
    uint m = r * 12u;
    return dvec3(
        motions[m]*s.x + motions[m+1u]*s.y + motions[m+2u]*s.z + motions[m+9u],
        motions[m+3u]*s.x + motions[m+4u]*s.y + motions[m+5u]*s.z + motions[m+10u],
        motions[m+6u]*s.x + motions[m+7u]*s.y + motions[m+8u]*s.z + motions[m+11u]);
}
dvec3 turned(uint r, dvec3 s) {
    uint m = r * 12u;
    return dvec3(
        motions[m]*s.x + motions[m+1u]*s.y + motions[m+2u]*s.z,
        motions[m+3u]*s.x + motions[m+4u]*s.y + motions[m+5u]*s.z,
        motions[m+6u]*s.x + motions[m+7u]*s.y + motions[m+8u]*s.z);
}
"""

# Each surface point of each start: where it is carried, whether a camera of the
# target could have seen it, its nearest target point within the gate, and how
# far it lies from that point along the point's normal.
_POINTS = (
    """#version 430
layout(local_size_x=64) in;
layout(std430,binding=0) readonly buffer Motions { double motions[]; };
layout(std430,binding=1) readonly buffer Source { double source[]; };
layout(std430,binding=2) readonly buffer Target { double target[]; };
layout(std430,binding=3) readonly buffer Normals { double normals[]; };
layout(std430,binding=4) readonly buffer Start { uint start[]; };
layout(std430,binding=5) readonly buffer Views { double views[]; };
layout(std430,binding=6) writeonly buffer Placed { double placed[]; };
layout(std430,binding=7) writeonly buffer Found { int found[]; };
uniform uint starts; uniform uint count; uniform ivec3 dims; uniform dvec3 origin;
uniform double cell; uniform double gate;
"""
    + _SEES
    + """
void main() {
    uint i = gl_GlobalInvocationID.x;
    if (i >= starts * count) return;
    uint r = i / count; uint n = i % count;
    dvec3 p = carried(r, dvec3(source[3u*n], source[3u*n+1u], source[3u*n+2u]));
    ivec3 lo = max(ivec3(floor((p - gate - origin) / cell)), ivec3(0));
    ivec3 hi = min(ivec3(floor((p + gate - origin) / cell)), dims - 1);
    double best = gate * gate; int at = -1;
    for (int z = lo.z; z <= hi.z; ++z) for (int y = lo.y; y <= hi.y; ++y)
    for (int x = lo.x; x <= hi.x; ++x) {
        uint id = uint(x + dims.x * (y + dims.y * z));
        for (uint k = start[id]; k < start[id+1u]; ++k) {
            dvec3 away = dvec3(target[3u*k], target[3u*k+1u], target[3u*k+2u]) - p;
            double apart = away.x*away.x + away.y*away.y + away.z*away.z;
            if (apart < best) { best = apart; at = int(k); }
        }
    }
    double along = 0.0LF;
    if (at >= 0) {
        uint k = uint(at);
        dvec3 off = p - dvec3(target[3u*k], target[3u*k+1u], target[3u*k+2u]);
        along = off.x*normals[3u*k] + off.y*normals[3u*k+1u] + off.z*normals[3u*k+2u];
    }
    placed[4u*i] = p.x; placed[4u*i+1u] = p.y; placed[4u*i+2u] = p.z; placed[4u*i+3u] = along;
    found[2u*i] = at; found[2u*i+1u] = sees(p) ? 1 : 0;
}"""
)

# Each edge point of each start: where it is carried, whether it could have been
# seen, and its partner among the target's edge points: the nearest within the
# gate that drops the same way, when that one is among the `neighbours` nearest
# of all (the reference's rule), or the nearest of all when drops are not known.
_EDGES = (
    """#version 430
layout(local_size_x=64) in;
layout(std430,binding=0) readonly buffer Motions { double motions[]; };
layout(std430,binding=1) readonly buffer Source { double source[]; };
layout(std430,binding=2) readonly buffer Target { double target[]; };
layout(std430,binding=3) readonly buffer Drops { double drops[]; };
layout(std430,binding=4) readonly buffer Start { uint start[]; };
layout(std430,binding=5) readonly buffer Views { double views[]; };
layout(std430,binding=6) writeonly buffer Placed { double placed[]; };
layout(std430,binding=7) writeonly buffer Found { int found[]; };
uniform uint starts; uniform uint count; uniform ivec3 dims; uniform dvec3 origin;
uniform double cell; uniform double gate; uniform double agrees; uniform int neighbours;
uniform int dropping;
"""
    + _SEES
    + """
void main() {
    uint i = gl_GlobalInvocationID.x;
    if (i >= starts * count) return;
    uint r = i / count; uint n = i % count;
    dvec3 p = carried(r, dvec3(source[6u*n], source[6u*n+1u], source[6u*n+2u]));
    dvec3 drop = turned(r, dvec3(source[6u*n+3u], source[6u*n+4u], source[6u*n+5u]));
    ivec3 lo = max(ivec3(floor((p - gate - origin) / cell)), ivec3(0));
    ivec3 hi = min(ivec3(floor((p + gate - origin) / cell)), dims - 1);
    double best = gate * gate; int at = -1;
    for (int z = lo.z; z <= hi.z; ++z) for (int y = lo.y; y <= hi.y; ++y)
    for (int x = lo.x; x <= hi.x; ++x) {
        uint id = uint(x + dims.x * (y + dims.y * z));
        for (uint k = start[id]; k < start[id+1u]; ++k) {
            dvec3 away = dvec3(target[3u*k], target[3u*k+1u], target[3u*k+2u]) - p;
            double apart = away.x*away.x + away.y*away.y + away.z*away.z;
            if (apart < best) {
                double same = drop.x*drops[3u*k] + drop.y*drops[3u*k+1u] + drop.z*drops[3u*k+2u];
                if (dropping == 0 || same > agrees) { best = apart; at = int(k); }
            }
        }
    }
    if (at >= 0 && dropping != 0) {
        int closer = 0;
        for (int z = lo.z; z <= hi.z; ++z) for (int y = lo.y; y <= hi.y; ++y)
        for (int x = lo.x; x <= hi.x; ++x) {
            uint id = uint(x + dims.x * (y + dims.y * z));
            for (uint k = start[id]; k < start[id+1u]; ++k) {
                dvec3 away = dvec3(target[3u*k], target[3u*k+1u], target[3u*k+2u]) - p;
                if (away.x*away.x + away.y*away.y + away.z*away.z < best) ++closer;
            }
        }
        if (closer >= neighbours) at = -1;
    }
    dvec3 off = dvec3(0.0LF);
    if (at >= 0) {
        uint k = uint(at);
        off = p - dvec3(target[3u*k], target[3u*k+1u], target[3u*k+2u]);
    }
    placed[6u*i] = p.x; placed[6u*i+1u] = p.y; placed[6u*i+2u] = p.z;
    placed[6u*i+3u] = off.x; placed[6u*i+4u] = off.y; placed[6u*i+5u] = off.z;
    found[2u*i] = at; found[2u*i+1u] = sees(p) ? 1 : 0;
}"""
)

# One start's round: the centre and radius of the surface points kept, and the
# normal matrix and pull of their rows and of the edge points' rows. `asked` is,
# for each start: the largest residual kept, whether the edges are in at all
# (below zero: not), what the edges are asked (nine), whether a centre and radius
# are given, and them. Which edge points are kept is told point by point
# (`edge_kept`) and not as a largest distance: the reference keeps those no
# further than a quantile of their distances, the quantile is often one of the
# distances itself, and a distance taken again here differs from it in its last
# bit often enough to drop that point (found 2026-11-12: six fits of 89 ended
# up to 0.001 mm off for it).
# A start is one work group of 64: each of the 64 sums every 64th point, and the
# 64 partial sums are added together, three times over (the centre, the radius,
# then the rows, each needing the one before).
_SUMS_SHADER = """#version 430
layout(local_size_x=64) in;
layout(std430,binding=0) readonly buffer Placed { double placed[]; };
layout(std430,binding=1) readonly buffer Found { int found[]; };
layout(std430,binding=2) readonly buffer Normals { double normals[]; };
layout(std430,binding=3) readonly buffer EdgePlaced { double edge_placed[]; };
layout(std430,binding=4) readonly buffer EdgeKept { int edge_kept[]; };
layout(std430,binding=5) readonly buffer Asked { double asked[]; };
layout(std430,binding=6) writeonly buffer Sums { double sums[]; };
uniform uint count; uniform uint lines; uniform double edge_weight;
shared double part[64 * 28];
// a / b to the last bit or nearly: the driver's own double division is not.
double over(double a, double b) { double q = a / b; return q + (a - q * b) / b; }
void main() {
    uint r = gl_WorkGroupID.x; uint lane = gl_LocalInvocationIndex;
    uint b = r * 20u; uint mine = lane * 28u;
    double kept = asked[b]; bool with_edges = asked[b+1u] >= 0.0LF;
    double rows = 0.0LF; dvec3 total = dvec3(0.0LF);
    for (uint n = lane; n < count; n += 64u) {
        uint i = r * count + n;
        if (found[2u*i] < 0 || found[2u*i+1u] == 0 || abs(placed[4u*i+3u]) > kept) continue;
        rows += 1.0LF;
        total += dvec3(placed[4u*i], placed[4u*i+1u], placed[4u*i+2u]);
    }
    part[mine] = rows; part[mine+1u] = total.x; part[mine+2u] = total.y; part[mine+3u] = total.z;
    memoryBarrierShared(); barrier();
    rows = 0.0LF; total = dvec3(0.0LF);
    for (uint l = 0u; l < 64u; ++l) {
        rows += part[l*28u];
        total += dvec3(part[l*28u+1u], part[l*28u+2u], part[l*28u+3u]);
    }
    barrier();
    dvec3 centre = dvec3(asked[b+12u], asked[b+13u], asked[b+14u]);
    double radius = asked[b+15u];
    bool given = asked[b+11u] != 0.0LF;
    if (!given && rows > 0.0LF)
        centre = dvec3(over(total.x, rows), over(total.y, rows), over(total.z, rows));
    double spread = 0.0LF;
    for (uint n = lane; n < count; n += 64u) {
        uint i = r * count + n;
        if (found[2u*i] < 0 || found[2u*i+1u] == 0 || abs(placed[4u*i+3u]) > kept) continue;
        dvec3 arm = dvec3(placed[4u*i], placed[4u*i+1u], placed[4u*i+2u]) - centre;
        spread += arm.x*arm.x + arm.y*arm.y + arm.z*arm.z;
    }
    part[mine] = spread;
    memoryBarrierShared(); barrier();
    spread = 0.0LF;
    for (uint l = 0u; l < 64u; ++l) spread += part[l*28u];
    barrier();
    if (!given && rows > 0.0LF) {
        double mean = over(spread, rows);
        double root = sqrt(mean);
        if (root > 0.0LF) root = root + over(mean - root * root, 2.0LF * root);
        radius = max(1.0LF, root);
    }
    double a[27];
    for (int u = 0; u < 27; ++u) a[u] = 0.0LF;
    double j[6];
    for (uint n = lane; n < count; n += 64u) {
        uint i = r * count + n;
        if (found[2u*i] < 0 || found[2u*i+1u] == 0 || abs(placed[4u*i+3u]) > kept) continue;
        uint k = uint(found[2u*i]);
        dvec3 arm = dvec3(placed[4u*i], placed[4u*i+1u], placed[4u*i+2u]) - centre;
        dvec3 normal = dvec3(normals[3u*k], normals[3u*k+1u], normals[3u*k+2u]);
        dvec3 lever = cross(arm, normal);
        j[0] = over(lever.x, radius); j[1] = over(lever.y, radius); j[2] = over(lever.z, radius);
        j[3] = normal.x; j[4] = normal.y; j[5] = normal.z;
        int at = 0;
        for (int u = 0; u < 6; ++u) for (int v = u; v < 6; ++v) a[at++] += j[u] * j[v];
        for (int u = 0; u < 6; ++u) a[21 + u] += j[u] * placed[4u*i+3u];
    }
    double edge_rows = 0.0LF;
    if (with_edges) {
        for (uint n = lane; n < lines; n += 64u) {
            uint i = r * lines + n;
            if (edge_kept[i] == 0) continue;
            dvec3 apart = dvec3(edge_placed[6u*i+3u], edge_placed[6u*i+4u], edge_placed[6u*i+5u]);
            edge_rows += 1.0LF;
            dvec3 l = dvec3(edge_placed[6u*i], edge_placed[6u*i+1u], edge_placed[6u*i+2u]) - centre;
            l = dvec3(over(l.x, radius), over(l.y, radius), over(l.z, radius));
            for (int row = 0; row < 3; ++row) {
                uint f = b + 2u + 3u * uint(row);
                double f0 = asked[f]; double f1 = asked[f+1u]; double f2 = asked[f+2u];
                j[0] = f2 * l.y - f1 * l.z;
                j[1] = f0 * l.z - f2 * l.x;
                j[2] = f1 * l.x - f0 * l.y;
                j[3] = f0; j[4] = f1; j[5] = f2;
                double pull = apart.x * asked[b + 2u + uint(row)]
                            + apart.y * asked[b + 5u + uint(row)]
                            + apart.z * asked[b + 8u + uint(row)];
                int at = 0;
                for (int u = 0; u < 6; ++u) for (int v = u; v < 6; ++v)
                    a[at++] += edge_weight * j[u] * j[v];
                for (int u = 0; u < 6; ++u) a[21 + u] += edge_weight * j[u] * pull;
            }
        }
    }
    for (int u = 0; u < 27; ++u) part[mine + uint(u)] = a[u];
    part[mine + 27u] = edge_rows;
    memoryBarrierShared(); barrier();
    if (lane != 0u) return;
    uint o = r * 40u;
    for (uint u = 0u; u < 28u; ++u) {
        double all = 0.0LF;
        for (uint l = 0u; l < 64u; ++l) all += part[l*28u + u];
        sums[o + (u < 27u ? u : 32u)] = all;
    }
    sums[o+27u] = centre.x; sums[o+28u] = centre.y; sums[o+29u] = centre.z;
    sums[o+30u] = radius; sums[o+31u] = rows;
}"""

_UPPER = np.triu_indices(6)


def quantile(values: np.ndarray, share: float) -> float:
    """``np.quantile(values, share)`` for one row, by selection and not by a sort.

    The same two neighbours and the same interpolation between them as
    numpy's default method, so the same number to the bit.
    """
    position = (len(values) - 1) * share
    below = math.floor(position)
    above = min(below + 1, len(values) - 1)
    chosen = np.partition(values, (below, above))
    low, high = float(chosen[below]), float(chosen[above])
    weight = position - below
    step = high - low
    return high - step * (1.0 - weight) if weight >= 0.5 else low + step * weight


class _Kept:
    """One target's buffers on the GPU."""

    def __init__(self, target: d.DenseTarget) -> None:
        self.target = target
        self.grids: dict[tuple[str, float], dict[str, Any]] = {}
        self.views: tuple[int, int] | None = None  # buffer, how many views
        self.buffers: list[int] = []


class GpuFit:
    """The dense fit's rounds on one OpenGL context; see the module's notes."""

    def __init__(self) -> None:
        # PyOpenGL is the optional ``gpu`` extra and ships no types.
        from OpenGL import GL  # type: ignore[import-not-found, import-untyped, unused-ignore]
        from OpenGL.GL.shaders import (  # type: ignore[import-not-found, import-untyped, unused-ignore]
            compileProgram,
            compileShader,
        )
        from PySide6.QtGui import (
            QGuiApplication,
            QOffscreenSurface,
            QOpenGLContext,
            QSurfaceFormat,
        )

        self.gl = GL
        self.app = QGuiApplication.instance() or QGuiApplication([])
        wanted = QSurfaceFormat()
        wanted.setVersion(4, 3)
        wanted.setProfile(QSurfaceFormat.OpenGLContextProfile.CoreProfile)
        self.context = QOpenGLContext()
        self.context.setFormat(wanted)
        if not self.context.create():
            raise RuntimeError("OpenGL 4.3 context creation failed")
        self.surface = QOffscreenSurface()
        self.surface.setFormat(self.context.format())
        self.surface.create()
        if not self.context.makeCurrent(self.surface):
            raise RuntimeError("cannot activate the GPU context")
        self.renderer = GL.glGetString(GL.GL_RENDERER).decode()
        if any(name in self.renderer.lower() for name in ("llvmpipe", "softpipe", "swrast")):
            raise RuntimeError(f"refusing a software renderer: {self.renderer}")
        self.programs = {
            name: compileProgram(compileShader(text, GL.GL_COMPUTE_SHADER))
            for name, text in (("points", _POINTS), ("edges", _EDGES), ("sums", _SUMS_SHADER))
        }
        self.places: dict[str, dict[str, int]] = {name: {} for name in self.programs}
        names = ["motions", "source", "edge_source", "placed", "found", "edge_placed"]
        names += ["edge_found", "edge_kept", "asked", "sums", "none"]
        self.scratch = dict(zip(names, (int(b) for b in GL.glGenBuffers(len(names))), strict=True))
        self._fill(self.scratch["none"], np.zeros(4))
        #: The array each source buffer was filled from, held so that it is not
        #: mistaken for another made later at the same address.
        self.sent: dict[str, np.ndarray] = {}
        self.kept: OrderedDict[int, _Kept] = OrderedDict()

    # -- plumbing ---------------------------------------------------------

    def _fill(self, buffer: int, data: np.ndarray) -> None:
        gl = self.gl
        gl.glBindBuffer(gl.GL_SHADER_STORAGE_BUFFER, buffer)
        gl.glBufferData(gl.GL_SHADER_STORAGE_BUFFER, data.nbytes, data, gl.GL_DYNAMIC_DRAW)

    def _room(self, buffer: int, size: int) -> None:
        gl = self.gl
        gl.glBindBuffer(gl.GL_SHADER_STORAGE_BUFFER, buffer)
        gl.glBufferData(gl.GL_SHADER_STORAGE_BUFFER, size, None, gl.GL_DYNAMIC_READ)

    def _read(self, buffer: int, size: int, kind: Any) -> np.ndarray:
        gl = self.gl
        gl.glBindBuffer(gl.GL_SHADER_STORAGE_BUFFER, buffer)
        raw = gl.glGetBufferSubData(gl.GL_SHADER_STORAGE_BUFFER, 0, size)
        return np.frombuffer(raw, dtype=kind)

    def _bind(self, buffers: Sequence[int]) -> None:
        gl = self.gl
        for binding, buffer in enumerate(buffers):
            gl.glBindBufferBase(gl.GL_SHADER_STORAGE_BUFFER, binding, buffer)

    def _at(self, program: str, name: str) -> int:
        places = self.places[program]
        if name not in places:
            places[name] = self.gl.glGetUniformLocation(self.programs[program], name)
        return places[name]

    def _hold(self, target: d.DenseTarget) -> _Kept:
        kept = self.kept.get(id(target))
        if kept is not None and kept.target is target:
            self.kept.move_to_end(id(target))
            return kept
        kept = _Kept(target)
        self.kept[id(target)] = kept
        while len(self.kept) > KEPT_TARGETS:
            _, old = self.kept.popitem(last=False)
            if old.buffers:
                self.gl.glDeleteBuffers(len(old.buffers), old.buffers)
        return kept

    def _buffer(self, kept: _Kept, data: np.ndarray) -> int:
        buffer = int(self.gl.glGenBuffers(1))
        kept.buffers.append(buffer)
        self._fill(buffer, np.ascontiguousarray(data))
        return buffer

    def _grid(self, kept: _Kept, kind: str, gate: float) -> dict[str, Any]:
        """The target's surface or edge points sorted into cells, sent once for each gate."""
        cell = max(gate, CELL_MM)
        grid = kept.grids.get((kind, cell))
        if grid is not None:
            return grid
        target = kept.target
        points = target.points if kind == "surface" else target.edges
        origin = points.min(axis=0) - cell
        cells = np.floor((points - origin) / cell).astype(np.int64)
        dims = cells.max(axis=0) + 2
        key = cells[:, 0] + dims[0] * (cells[:, 1] + dims[1] * cells[:, 2])
        order = np.argsort(key, kind="stable")
        start = np.zeros(int(dims.prod()) + 1, dtype=np.uint32)
        np.cumsum(np.bincount(key, minlength=int(dims.prod())), out=start[1:])
        if kind == "surface":
            beside = target.normals[order]
        elif target.edge_drops is not None:
            beside = target.edge_drops[order]
        else:
            beside = np.zeros((1, 3))
        grid = {
            "cell": cell,
            "origin": origin,
            "dims": dims,
            "order": order,
            "beside_here": np.ascontiguousarray(beside),
            "points": self._buffer(kept, points[order]),
            "beside": self._buffer(kept, beside),
            "start": self._buffer(kept, start),
        }
        kept.grids[(kind, cell)] = grid
        return grid

    def _views(self, kept: _Kept) -> tuple[int, int]:
        """The target's cameras: each its motion, pinhole and image, then how far each saw."""
        if kept.views is not None:
            return kept.views
        target = kept.target
        cameras: list[tuple[d.Motion, d.View]] = (
            [(d.Motion.identity(), target.view)] if target.view is not None else list(target.views)
        )
        if not cameras:
            kept.views = (self.scratch["none"], 0)
            return kept.views
        head = np.zeros((len(cameras), _VIEW))
        seen: list[np.ndarray] = []
        offset = head.size
        for at, (into, view) in enumerate(cameras):
            head[at, :9] = into.rotation.reshape(-1)
            head[at, 9:12] = into.translation
            head[at, 12:18] = (view.fx, view.fy, view.cx, view.cy, view.width, view.height)
            if view.far is not None:
                far = np.ascontiguousarray(view.far, dtype=np.float64).reshape(-1)
                head[at, 18], head[at, 19] = 1.0, offset
                seen.append(far)
                offset += far.size
        kept.views = (self._buffer(kept, np.concatenate([head.reshape(-1), *seen])), len(cameras))
        return kept.views

    def _send(self, name: str, data: np.ndarray) -> int:
        """A source array into its scratch buffer, unless it is the array already there."""
        buffer = self.scratch[name]
        if self.sent.get(name) is not data:
            self._fill(buffer, np.ascontiguousarray(data, dtype=np.float64))
            self.sent[name] = data
        return buffer

    def _motions(self, rotation: np.ndarray, translation: np.ndarray) -> None:
        packed = np.concatenate([rotation.reshape(len(rotation), 9), translation], axis=1)
        self._fill(self.scratch["motions"], np.ascontiguousarray(packed))

    def _search(
        self,
        program: str,
        kept: _Kept,
        grid: dict[str, Any],
        source: int,
        outputs: tuple[int, int],
        starts: int,
        count: int,
        width: int,
        gate: float,
        dropping: bool = False,
    ) -> None:
        gl = self.gl
        views, view_count = self._views(kept)
        self._room(outputs[0], starts * count * width * 8)
        self._room(outputs[1], starts * count * 2 * 4)
        self._bind(
            (
                self.scratch["motions"],
                source,
                grid["points"],
                grid["beside"],
                grid["start"],
                views,
                *outputs,
            )
        )
        gl.glUseProgram(self.programs[program])
        gl.glUniform1ui(self._at(program, "starts"), starts)
        gl.glUniform1ui(self._at(program, "count"), count)
        gl.glUniform3i(self._at(program, "dims"), *(int(v) for v in grid["dims"]))
        gl.glUniform3d(self._at(program, "origin"), *(float(v) for v in grid["origin"]))
        gl.glUniform1d(self._at(program, "cell"), grid["cell"])
        gl.glUniform1d(self._at(program, "gate"), gate)
        gl.glUniform1i(self._at(program, "view_count"), view_count)
        gl.glUniform1d(self._at(program, "hidden"), d.HIDDEN_MM)
        gl.glUniform1d(self._at(program, "margin"), d.VIEW_MARGIN_PX)
        if program == "edges":
            gl.glUniform1i(self._at(program, "dropping"), int(dropping))
            gl.glUniform1d(self._at(program, "agrees"), d.DROP_AGREES)
            gl.glUniform1i(
                self._at(program, "neighbours"), min(d.EDGE_NEIGHBOURS, len(kept.target.edges))
            )
        gl.glDispatchCompute((starts * count + 63) // 64, 1, 1)
        gl.glMemoryBarrier(gl.GL_SHADER_STORAGE_BARRIER_BIT | gl.GL_BUFFER_UPDATE_BARRIER_BIT)

    # -- what a round is made of ------------------------------------------

    def place(
        self,
        source: np.ndarray,
        target: d.DenseTarget,
        rotation: np.ndarray,
        translation: np.ndarray,
        gate: float,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Every start's surface points on the target: (moved and along, partner, seen, grid order).

        ``partner`` is an index into the target's points, -1 where none lies
        within ``gate``; it is given whether or not the point could be seen.
        """
        kept = self._hold(target)
        grid = self._grid(kept, "surface", gate)
        starts, count = len(rotation), len(source)
        self._motions(rotation, translation)
        outputs = (self.scratch["placed"], self.scratch["found"])
        self._search(
            "points", kept, grid, self._send("source", source), outputs, starts, count, 4, gate
        )
        placed = self._read(outputs[0], starts * count * 32, np.float64).reshape(starts, count, 4)
        found = self._read(outputs[1], starts * count * 8, np.int32).reshape(starts, count, 2)
        return placed, found[..., 0], found[..., 1] != 0, grid["order"]

    def place_edges(
        self,
        edges: np.ndarray,
        target: d.DenseTarget,
        rotation: np.ndarray,
        translation: np.ndarray,
        gate: float,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Every start's edge points: (placed and apart, partner, seen, grid order)."""
        kept = self._hold(target)
        grid = self._grid(kept, "edge", gate)
        starts, count = len(rotation), len(edges)
        dropping = edges.shape[1] >= 6 and target.edge_drops is not None
        if edges.shape[1] < 6:
            edges = np.hstack([edges, np.zeros((len(edges), 3))])
        self._motions(rotation, translation)
        outputs = (self.scratch["edge_placed"], self.scratch["edge_found"])
        sent = self._send("edge_source", edges)
        self._search("edges", kept, grid, sent, outputs, starts, count, 6, gate, dropping)
        placed = self._read(outputs[0], starts * count * 48, np.float64).reshape(starts, count, 6)
        found = self._read(outputs[1], starts * count * 8, np.int32).reshape(starts, count, 2)
        return placed, found[..., 0], found[..., 1] != 0, grid["order"]

    def _sum(
        self,
        kept: _Kept,
        grid: dict[str, Any],
        asked: np.ndarray,
        count: int,
        edge_kept: np.ndarray | None,
    ) -> np.ndarray:
        """The sums shader over what :meth:`place` and :meth:`place_edges` last left.

        ``edge_kept`` says of each start's edge points which are in the sums
        (None: the edges are not asked anything this round).
        """
        gl = self.gl
        starts = len(asked)
        lines = 0 if edge_kept is None else edge_kept.shape[1]
        self._fill(self.scratch["asked"], np.ascontiguousarray(asked))
        if edge_kept is not None:
            self._fill(self.scratch["edge_kept"], np.ascontiguousarray(edge_kept, dtype=np.int32))
        self._room(self.scratch["sums"], starts * _SUMS * 8)
        self._bind(
            (
                self.scratch["placed"],
                self.scratch["found"],
                grid["beside"],
                self.scratch["edge_placed"] if lines else self.scratch["none"],
                self.scratch["edge_kept"] if lines else self.scratch["none"],
                self.scratch["asked"],
                self.scratch["sums"],
            )
        )
        gl.glUseProgram(self.programs["sums"])
        gl.glUniform1ui(self._at("sums", "count"), count)
        gl.glUniform1ui(self._at("sums", "lines"), lines)
        gl.glUniform1d(self._at("sums", "edge_weight"), d.EDGE_WEIGHT)
        gl.glDispatchCompute(starts, 1, 1)
        gl.glMemoryBarrier(gl.GL_SHADER_STORAGE_BARRIER_BIT | gl.GL_BUFFER_UPDATE_BARRIER_BIT)
        return self._read(self.scratch["sums"], starts * _SUMS * 8, np.float64).reshape(
            starts, _SUMS
        )

    # -- the reference's functions, for several starts at once -------------

    def solve(
        self,
        source: np.ndarray,
        edges: np.ndarray,
        target: d.DenseTarget,
        starts: Sequence[d.Motion],
        *,
        gate: float,
        rounds: int,
        keep: float = d.KEEP_FRACTION,
        free: np.ndarray | None = None,
        about: tuple[np.ndarray, float] | None = None,
        frozen: np.ndarray | None = None,
    ) -> list[d._Solved | None]:
        """:func:`scanner3d.dense_fit._solve` from each of ``starts``; None where it has none."""
        count = len(starts)
        rotation = np.stack([start.rotation for start in starts])
        translation = np.stack([start.translation for start in starts])
        running = np.ones(count, dtype=bool)
        failed = np.zeros(count, dtype=bool)
        ended: list[d._Solved | None] = [None] * count
        kept = self._hold(target)
        grid = self._grid(kept, "surface", gate)
        with_edges = target.edge_tree is not None and len(edges) > 0
        for _ in range(rounds):
            act = np.flatnonzero(running)
            if len(act) == 0:
                break
            placed, partner, seen, _ = self.place(
                source, target, rotation[act], translation[act], gate
            )
            found = seen & (partner >= 0)
            fine = (seen.sum(axis=1) >= d.MIN_MATCHED) & (found.sum(axis=1) >= d.MIN_MATCHED)
            size = np.abs(placed[..., 3])
            asked = np.zeros((len(act), _ASKED))
            asked[:, 0] = -1.0
            asked[:, 1] = -1.0
            wanted = np.zeros((len(act), 3, 3))
            for k in range(len(act)):
                if not fine[k]:
                    continue
                asked[k, 0] = quantile(size[k][found[k]], keep) if keep < 1.0 else math.inf
                wanted[k] = (
                    d._free(grid["beside_here"][partner[k][found[k]]]) if free is None else free
                )
            asked[:, 2:11] = wanted.reshape(len(act), 9)
            if about is not None:
                asked[:, 11] = 1.0
                asked[:, 12:15] = about[0]
                asked[:, 15] = about[1]
            edge_kept: np.ndarray | None = None
            if with_edges and wanted.any():
                at, edge_partner, edge_seen, _ = self.place_edges(
                    edges, target, rotation[act], translation[act], gate
                )
                paired = edge_seen & (edge_partner >= 0)
                far = np.linalg.norm(at[..., 3:], axis=2)
                edge_kept = np.zeros(paired.shape, dtype=np.int32)
                for k in range(len(act)):
                    if fine[k] and wanted[k].any() and paired[k].any():
                        asked[k, 1] = 1.0
                        size = far[k][paired[k]]
                        # The reference's own test, on the very numbers the
                        # quantile was taken of.
                        edge_kept[k, paired[k]] = size <= quantile(size, keep) if keep < 1.0 else 1
            sums = self._sum(kept, grid, asked, len(source), edge_kept)
            matrix = np.zeros((len(act), 6, 6))
            matrix[:, _UPPER[0], _UPPER[1]] = sums[:, :21]
            matrix[:, _UPPER[1], _UPPER[0]] = sums[:, :21]
            pull_rows = sums[:, 21:27]
            if frozen is not None:
                through = np.eye(6) - frozen @ frozen.T
                matrix = through @ matrix @ through
                pull_rows = pull_rows @ through
            for k, r in enumerate(act):
                if not fine[k]:
                    failed[r], running[r] = True, False
                    continue
                spoken, directions = np.linalg.eigh(matrix[k])
                usable = spoken > 1e-9 * max(float(spoken[-1]), 1e-300)
                pull = directions.T @ pull_rows[k]
                step = -directions[:, usable] @ (pull[usable] / spoken[usable])
                if not np.all(np.isfinite(step)):
                    failed[r], running[r] = True, False
                    continue
                centre, radius = sums[k, 27:30].copy(), float(sums[k, 30])
                motion = d._carried(step, centre, radius).compose(
                    d.Motion(rotation[r], translation[r])
                )
                rotation[r], translation[r] = motion.rotation, motion.translation
                ended[r] = d._Solved(motion, spoken / sums[k, 31], directions, centre, radius)
                if float(np.linalg.norm(step)) < d.CONVERGED:
                    running[r] = False
        return [None if failed[r] else ended[r] for r in range(count)]

    def costs(
        self,
        source: np.ndarray,
        edges: np.ndarray,
        target: d.DenseTarget,
        motions: Sequence[d.Motion],
        free: np.ndarray | None = None,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        """:func:`scanner3d.dense_fit.point_costs` under each of ``motions``."""
        rotation = np.stack([motion.rotation for motion in motions])
        translation = np.stack([motion.translation for motion in motions])
        placed, partner, counted, order = self.place(
            source, target, rotation, translation, d.COARSE_GATE_MM
        )
        found = partner >= 0
        cost = np.where(found, np.minimum(np.abs(placed[..., 3]), d.COST_CAP_MM), d.COST_CAP_MM)
        if target.edge_tree is None or len(edges) == 0:
            return [(cost[k], counted[k]) for k in range(len(motions))]
        at, edge_partner, edge_seen, _ = self.place_edges(
            edges, target, rotation, translation, d.COARSE_GATE_MM
        )
        answers = []
        for k in range(len(motions)):
            asked = free
            if asked is None:
                asked = d._free(target.normals[order[partner[k][found[k] & counted[k]]]])
            paired = edge_partner[k] >= 0
            edge_cost = np.full(len(edges), d.COST_CAP_MM)
            apart = at[k][paired, 3:] @ asked
            edge_cost[paired] = np.minimum(np.linalg.norm(apart, axis=1), d.COST_CAP_MM)
            heard = edge_seen[k] if asked.any() else np.zeros(len(edges), dtype=bool)
            answers.append(
                (np.concatenate([cost[k], edge_cost]), np.concatenate([counted[k], heard]))
            )
        return answers

    def matched(
        self, source: np.ndarray, target: d.DenseTarget, motion: d.Motion, gate: float
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Under one motion: which points could be seen, each one's partner (-1 for none
        within ``gate``; an index into the target's points), and how far along its normal."""
        placed, partner, seen, order = self.place(
            source, target, motion.rotation[None], motion.translation[None], gate
        )
        index = np.where(partner[0] >= 0, order[np.maximum(partner[0], 0)], -1)
        return seen[0], index, placed[0, :, 3]
