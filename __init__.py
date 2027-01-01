# SPDX-FileCopyrightText: 2026 Cyril Grégoire
# SPDX-License-Identifier: GPL-3.0-or-later
#
# Hole Filler is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# Hole Filler is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with Hole Filler. If not, see <https://www.gnu.org/licenses/>.

"""Hole Filler — fill mesh boundaries using Blender's native BMesh operation."""

import bpy
import bpy.utils.previews
from pathlib import Path
import bmesh
from math import ceil, pi, radians, sqrt, sin
from bpy.props import FloatProperty, IntProperty, EnumProperty, BoolProperty
from bpy.types import Operator, Panel


from mathutils import Vector, Matrix
from mathutils.geometry import delaunay_2d_cdt, normal


_previews = {}
_brand = None


def boundary_rings(edges):
    # Ignore branching boundaries: their intended contours are ambiguous.
    links = {}
    for e in edges:
        for v in e.verts:
            links.setdefault(v, []).append(e)
    pending = set(edges)
    while pending:
        first = pending.pop()
        group = [first]
        for e in group:
            for v in e.verts:
                for other in links[v]:
                    if other in pending:
                        pending.remove(other)
                        group.append(other)
        if any(len(links[v]) != 2 for e in group for v in e.verts):
            continue
        # Traverse opposite to the existing face for outward-facing caps.
        first = min(group, key=lambda edge: edge.index)
        v = (first.verts[0] if first.is_wire else
             first.link_loops[0].link_loop_next.vert)
        ordered = []
        e = first
        pts = []
        for _ in group:
            ordered.append(e)
            pts.append(v.co.copy())
            v = e.other_vert(v)
            a, b = links[v]
            e = b if e == a else a
        axis = normal(pts)
        scale = max((p - pts[0]).length for p in pts)
        tol = max(scale * 1e-5, max(abs(x) for p in pts for x in p) * 3e-7)
        planar = axis.length > .9 and all(
            abs((p - pts[0]).dot(axis)) <= tol for p in pts)
        yield ordered, pts, axis, tol, planar


def contains(outer, inner):
    _, pts, axis, tol, planar = outer
    if not planar or not inner[4] or abs(axis.dot(inner[2])) < .99999:
        return False
    # Nested counters must lie on the same cap, not the opposite wall.
    tol = min(tol,inner[3])*0.02
    if any(abs((p - pts[0]).dot(axis)) > tol for p in inner[1]):
        return False
    # Opposite sides of a thin shell can be closer than the plane tolerance.
    # Do not classify one as a counter when their walls leave in opposite directions.
    def side(r):
        signs=set()
        for edge in r[0]:
            for face in edge.link_faces:
                for v in face.verts:
                    delta=(v.co-edge.verts[0].co).dot(axis)
                    if abs(delta)>tol*0.02:
                        signs.add(delta>0)
                if len(signs)==2:
                    return signs
        return signs
    if not inner[0][0].is_wire:
        # A detached coplanar disk inside the opening is an obstacle, not a rim.
        if len({f for e in inner[0] for f in e.link_faces})==1:
            return False
        a,b=side(outer),side(inner)
        if a and b and a.isdisjoint(b):
            return False
    drop = max(range(3), key=lambda k: abs(axis[k]))
    x, y = (drop + 1) % 3, (drop + 2) % 3
    q = inner[1][0]
    inside = False
    a = pts[-1]
    for b in pts:
        if (a[y] > q[y]) != (b[y] > q[y]):
            if q[x] < a[x] + (b[x]-a[x]) * (q[y]-a[y]) / (b[y]-a[y]):
                inside = not inside
        a = b
    return inside


def grid_valid(faces, ring, width):
    """Check a disk of consistently oriented quads against its actual rim."""
    from math import isfinite, fsum
    edges, pts, axis, tol, planar = ring
    if len(faces) != width * (len(edges)//2-width):
        return False
    rim = set(edges)
    use = {}
    area = []
    for f in faces:
        if len(f.verts) != 4:
            return False
        for loop in f.loops:
            e = loop.edge
            if e in use:
                if use[e] is None or use[e] == loop.vert:
                    return False
                use[e] = None
            else:
                use[e] = loop.vert
        p = [v.co for v in f.verts]
        if not all(isfinite(x) for v in p for x in v):
            return False
        if planar and any(abs(axis.dot(v - pts[0])) > 3*tol for v in p):
            return False
        # Require strictly convex, consistently oriented grid cells.
        turns = [(p[i]-p[i-1]).cross(p[(i+1)%4]-p[i]).dot(axis) for i in range(4)]
        eps = max((p[i]-p[i-1]).length_squared for i in range(4))*1e-8
        if min(turns) <= eps:
            return False
        area.append(turns[0]+turns[2])
    if {e for e,v in use.items() if v is not None} != rim:
        return False
    if area:
        ref = fsum((v-pts[0]).cross(pts[(i+1)%len(pts)]-pts[0]).dot(axis)
                   for i,v in enumerate(pts))
        if ref <= 0 or abs(fsum(area)-ref) > 2e-5*ref:
            return False
    return True


def grid_patch(bm, ring, span, offset, simple, warnings, resolved=None):
    edges, pts, axis, tol, planar = ring
    n = len(edges)
    if n < 4 or n % 2:
        warnings.add("Grid Fill needs an even loop of at least four edges")
        return []
    width = span or max(1, (n + 2) // 4)
    if width >= n // 2:
        warnings.add(f"Span must be below {n // 2} for {n} edges")
        return []
    if width*(n//2-width) > 500000:
        warnings.add("Grid too dense. Reduce Span")
        return []
    wire = edges[0].is_wire
    boundary = {v for e in edges for v in e.verts}
    existing = {e for v in boundary for e in v.link_edges}
    offset %= n
    loop = edges[offset:] + edges[:offset]
    rails = loop[:width] + loop[n//2:n//2+width]
    try:
        faces = bmesh.ops.grid_fill(bm, edges=rails, use_smooth=False,
                                    use_interp_simple=simple)["faces"]
    except (RuntimeError, ValueError):
        faces = []
    if not faces:
        warnings.add("Grid skipped. Try another Span or Offset")
        return []
    if wire:
        for f in faces:
            f.normal_update()
        if sum(f.normal.dot(axis) for f in faces) < 0:
            for f in faces:
                f.normal_flip()
    if grid_valid(faces,ring,width):
        if resolved is not None:
            resolved.append(width)
        return faces
    # Remove only this attempt, including isolated grid edges. Preserve
    # original loose edges, the rim and every adjacent face.
    generated = {e for f in faces for e in f.edges if e not in existing}
    interior = {v for f in faces for v in f.verts if v not in boundary}
    bmesh.ops.delete(bm, geom=faces, context="FACES_ONLY")
    for e in generated:
        if e.is_valid and e.is_wire:
            bm.edges.remove(e)
    for v in interior:
        if v.is_valid and not v.link_edges:
            bm.verts.remove(v)
    warnings.add("Grid skipped. Try another Span or Offset")
    return []


def covered_side(group):
    """Test the side occupied by each incident face, independent of winding."""
    axis = group[0][2]
    for index, (edges, pts, own_axis, tol, planar) in enumerate(group):
        if not planar:
            continue
        inward = own_axis if not index else -own_axis
        for i, edge in enumerate(edges):
            if not edge.is_boundary:
                continue
            loop = edge.link_loops[0]
            face = loop.face
            if abs(face.normal.dot(axis)) < 0.99999:
                continue
            direction = pts[(i+1) % len(pts)] - pts[i]
            along = loop.link_loop_next.vert.co - loop.vert.co
            if direction.dot(along) * face.normal.dot(inward) > 0:
                return True
    return False


def matching(graph, optimize):
    """Quality-ordered greedy seed, then augment along alternating paths.

    Blossom contraction handles odd cycles around counters. Maximize the
    number of acceptable pairs for this triangulation, not total weight.
    """
    from collections import deque
    n = len(graph)
    mate = [-1] * n
    order = sorted(range(n), key=lambda v: (len(graph[v]), v))
    for v in order:
        if mate[v] == -1:
            for u in graph[v]:
                if mate[u] == -1:
                    mate[v], mate[u] = u, v
                    break
    if not optimize:
        return mate

    def augment(root):
        parent, base = {}, {}
        queue = deque([root])
        seen = {root}

        def leader(v):
            return base.get(v, v)

        def ancestors(v):
            while True:
                v = leader(v)
                yield v
                if mate[v] == -1:
                    break
                v = parent[mate[v]]

        def mark(v, child, common, cycle):
            while leader(v) != common:
                cycle.update((leader(v), leader(mate[v])))
                parent[v] = child
                child = mate[v]
                v = parent[child]

        while queue:
            v = queue.popleft()
            for u in graph[v]:
                if leader(v) == leader(u) or mate[v] == u:
                    continue
                if u in seen:
                    path = set(ancestors(v))
                    common = next(x for x in ancestors(u) if x in path)
                    cycle = set()
                    mark(v, u, common, cycle)
                    mark(u, v, common, cycle)
                    for x in seen.union(parent):
                        if leader(x) in cycle:
                            base[x] = common
                            if x not in seen:
                                seen.add(x)
                                queue.append(x)
                elif u not in parent:
                    parent[u] = v
                    if mate[u] == -1:
                        while u != -1:
                            prev = parent[u]
                            after = mate[prev]
                            mate[u], mate[prev] = prev, u
                            u = after
                        return
                    seen.add(mate[u])
                    queue.append(mate[u])
    for v in order:
        if mate[v] == -1 and graph[v]:
            augment(v)
    return mate


def quad_patch(bm, faces, options):
    face_angle, shape_angle, optimize = options
    ids = {f: i for i, f in enumerate(faces)}
    graph = [[] for _ in faces]
    edges = {}
    for i, face in enumerate(faces):
        for loop in face.loops:
            edge = loop.edge
            if not edge.is_manifold or not edge.is_contiguous:
                continue
            other = loop.link_loop_radial_next
            j = ids.get(other.face, -1)
            if j <= i:
                continue
            bend = face.normal.angle(other.face.normal, pi)
            if bend > face_angle:
                continue
            verts = [loop.vert, other.link_loop_prev.vert,
                     loop.link_loop_next.vert, loop.link_loop_prev.vert]
            if len(set(verts)) != 4:
                continue
            normal_sum = face.normal + other.face.normal
            sides = [verts[k].co - verts[k-1].co for k in range(4)]
            if any(d.length_squared == 0 for d in sides):
                continue
            if any(sides[k-1].cross(sides[k]).dot(normal_sum) <= 0 for k in range(4)):
                continue
            skew = max(abs(sides[k-1].angle(sides[k]) - pi/2) for k in range(4))
            if skew > shape_angle + 1e-6:
                continue
            lengths = [d.length for d in sides]
            ratio = min(lengths) / max(lengths)
            if ratio < 0.02:
                continue
            cost = skew + bend + 0.35 * (1 - ratio)
            graph[i].append((cost, j))
            graph[j].append((cost, i))
            edges[i, j] = edge
    mates = matching([[j for _, j in sorted(row)] for row in graph], optimize)
    remove = [edges[i, j] for i, j in enumerate(mates) if j > i]
    if not remove:
        return faces
    # Keep one perimeter edge per pair to recover the new faces after dissolve.
    anchors = [next(e for e in faces[i].edges if e != edges[i, j])
               for i, j in enumerate(mates) if j > i]
    original = {f for e in anchors for f in e.link_faces if f not in ids}
    bmesh.ops.dissolve_edges(bm, edges=remove, use_verts=False, use_face_split=False)
    result = {f for f in faces if f.is_valid}
    result.update(f for e in anchors for f in e.link_faces if f not in original)
    return list(result)


DEFAULT_QUAD = (radians(15), radians(55), True)


def quad_settings(op):
    return op.face_angle, op.shape_angle, op.optimize


def quad_summary(quads, tris):
    return f"{quads} Quads | {tris} Tris | {100 * quads / max(1, quads + tris):.1f}% Quads"


# Subdivision never splits a shared rim. Distances are Blender lengths:
# RNA performs the display-unit / scale_length conversion.

DEFAULT_SURFACE = (0, 0.1, 'NONE')
MAX_SAMPLES = 100000


def _has_selection(context):
    return context.mode == 'EDIT_MESH' and any(
        ob.type=='MESH' and ob.data.total_edge_sel for ob in context.objects_in_mode_unique_data)


def surface_options(op, context=None):
    return (0 if op.method == 'TRI' else op.grid_levels if op.method == 'GRID' else op.levels, op.spacing, op.uv_mode, op.split_boundary, op.min_angle,
            op.curvature, op.strength, op.sample_rings, op.smoothness, op.invert_curve, op.use_selection or (context is not None and not _has_selection(context)))


def ordered_vertices(ring):
    edges = ring[0]
    return [next(v for v in edge.verts if v in edges[i-1].verts)
            for i, edge in enumerate(edges)]


def frame(group, matrix):
    rings = [ordered_vertices(r) for r in group]
    origin = rings[0][0].co.copy()
    pts = [matrix @ (v.co - origin) for v in rings[0]]
    z = normal(pts)
    if z.length < 0.9:
        raise ValueError("Degenerate projection")
    x = max((p - pts[i-1] for i, p in enumerate(pts)), key=lambda d: d.length_squared)
    y = z.cross(x).normalized()
    if y.length < 0.9:
        raise ValueError("Unstable projection")
    x = y.cross(z)
    basis = Matrix((x, y, z)) @ matrix
    uv = {v: (basis @ (v.co - origin)).to_2d() for ring in rings for v in ring}
    return origin, basis, rings, uv


def lattice(outlines, step, rim_limit=0.0):
    # Scan all rings together using the even-odd rule. Alternate rows by
    # half a step to obtain near-equilateral triangles in the interior.
    pts = outlines[0]
    xmin, xmax = min(v.x for v in pts), max(v.x for v in pts)
    ymin, ymax = min(v.y for v in pts), max(v.y for v in pts)
    dx, dy = step, step * sqrt(0.75)
    nx, ny = (xmax-xmin)/dx, (ymax-ymin)/dy
    if (nx+1)*(ny+1) > MAX_SAMPLES:
        raise ValueError("Triangulated: increase Max Edge Length (over 100,000 grid sites per opening)")
    cx, cy = (xmin+xmax)/2, (ymin+ymax)/2
    segs = [(poly[i-1], v) for poly in outlines for i, v in enumerate(poly)]
    # Remove a narrow strip along all edges, including horizontal edges.
    # Refined Fill must accommodate long locked rim segments. Leave
    # more room for their adjacent triangles than for short segments.
    segs = [(a,b,max(0.46*step,min(rim_limit,0.30*(b-a).length))) for a,b in segs]
    for j in range(-int(ny/2), int(ny/2)+1):
        y = cy + dy*j
        cuts, blocked = [], []
        for a,b,clearance in segs:
            if (a.y > y) != (b.y > y):
                cuts.append(a.x + (y-a.y)*(b.x-a.x)/(b.y-a.y))
            if min(a.y,b.y) > y+clearance or max(a.y,b.y) < y-clearance:
                continue
            if a.y == b.y:
                lo, hi = a.x, b.x
            else:
                slope = (b.x-a.x)/(b.y-a.y)
                lo = a.x + (max(min(a.y,b.y),y-clearance)-a.y)*slope
                hi = a.x + (min(max(a.y,b.y),y+clearance)-a.y)*slope
            blocked.append((min(lo,hi)-clearance,max(lo,hi)+clearance))
        cuts.sort()
        blocked.sort()
        k = 0
        start = cx + (j % 2)*dx/2
        for left,right in zip(cuts[::2],cuts[1::2]):
            for i in range(ceil((left-start)/dx),ceil((right-start)/dx)):
                x = start + i*dx
                while k < len(blocked) and blocked[k][1] < x:
                    k += 1
                if k == len(blocked) or x < blocked[k][0]:
                    yield Vector((x,y))


def triangulate_domain(coords, constraints, eps):
    _, _, tris, ids, _, _ = delaunay_2d_cdt(coords, constraints, [], 0, eps)
    if len(ids) != len(coords) or any(len(row) != 1 for row in ids):
        raise ValueError("Ambiguous or intersecting contour")
    # Flood the convex hull from outside, flipping parity across constraints.
    border = {tuple(sorted(e)) for e in constraints}
    cells = [tuple(ids[i][0] for i in tri) for tri in tris]
    incidence = {}
    for i, tri in enumerate(cells):
        for k, v in enumerate(tri):
            incidence.setdefault(tuple(sorted((tri[k-1],v))), []).append(i)
    if not border.issubset(incidence):
        raise ValueError("Contour not preserved by triangulation")
    graph = [[] for _ in range(len(cells)+1)]
    for e, neighbors in incidence.items():
        a,b = neighbors if len(neighbors)==2 else (neighbors[0],len(cells))
        graph[a].append((b,e in border))
        graph[b].append((a,e in border))
    parity = {len(cells): False}
    queue = [len(cells)]
    for a in queue:
        for b,flip in graph[a]:
            if b not in parity:
                parity[b] = parity[a] ^ flip
                queue.append(b)
    inside = [tri for i,tri in enumerate(cells) if parity[i]]
    return inside


def edge_quality(coords, tri):
    a,b,c = (coords[i] for i in tri)
    ab,bc,ca = (a-b).length_squared,(b-c).length_squared,(c-a).length_squared
    # Sine squared of the smallest angle. Avoid acos on nearly flat faces.
    denom = max(ab*bc,bc*ca,ca*ab)
    return (b-a).cross(c-a)**2 / denom if denom else 0.0


def adaptive_cdt(coords, constraints, eps, limit, angle, warnings):
    target = sin(angle)**2
    border = {tuple(sorted(e)) for e in constraints}
    for iteration in range(6):
        inside = triangulate_domain(coords, constraints, eps)
        proposals = {}
        adjacent = {}
        long_count = low_count = 0
        for tri in inside:
            quality = edge_quality(coords,tri)
            if quality < target - 1e-6:
                low_count += 1
            longest = -1
            for i,v in enumerate(tri):
                u = tri[i-1]
                edge = (u,v) if u<v else (v,u)
                length = (coords[u]-coords[v]).length_squared
                if length > longest:
                    longest, key = length, edge
                if edge not in border:
                    adjacent.setdefault(edge,[]).append((tri[i-2],quality))
            over = longest > (limit+eps*4)**2
            long_count += int(over)
            if key not in border and (over or quality < target-1e-6):
                proposals[key] = longest
        if not (long_count or low_count):
            break
        additions = []
        if iteration < 5:
            for (u,v),length in proposals.items():
                if length < max((eps*12)**2,(limit*.05)**2):
                    continue
                point = (coords[u]+coords[v])*.5
                neighbors = adjacent[(u,v)]
                if len(neighbors)!=2:
                    continue
                before = min(q for _,q in neighbors)
                coords.append(point)
                after = min(edge_quality(coords,(k,-1,opposite))
                            for k in (u,v) for opposite,_ in neighbors)
                coords.pop()
                # For a length-only split tolerate a modest loss of quality,
                # never create slivers to chase an immutable rim.
                if (after > before+1e-6 or
                        (length > (limit+eps*4)**2 and after >= max(target,0.03))):
                    additions.append(point)
        if not additions or len(coords)+len(additions)>MAX_SAMPLES:
            if long_count:
                warnings.add("Edge target not reached on some triangles")
            if low_count:
                warnings.add("Some angles below target")
            break
        coords.extend(additions)
    return inside


def sampled_border(group, rings, uv, basis, pitch, split):
    # Work with virtual rim points until the full triangulation is valid.
    verts, coords, constraints, plans, actual = [], [], [], [], []
    origin = rings[0][0].co
    for ring, loop in zip(group,rings):
        start = len(coords)
        for i,v in enumerate(loop):
            end = loop[(i+1)%len(loop)]
            length = (basis @ (end.co-v.co)).length
            n = max(1,ceil(length/pitch-1e-6)) if split else 1
            if len(coords)+n > MAX_SAMPLES:
                raise ValueError("Increase Max Edge Length: too many rim points")
            plans.append((ring, v, end, len(coords), n))
            for j in range(n):
                t = j/n
                verts.append(v if j==0 else None)
                coords.append(uv[v].lerp(uv[end],t))
                actual.append(basis @ (v.co.lerp(end.co,t)-origin))
        constraints.extend((i-1 if i>start else len(coords)-1,i)
                           for i in range(start,len(coords)))
    return verts, coords, constraints, plans, actual


def split_rims(bm, plans, verts, uv, coords):
    for ring, start, end, idx, n in plans:
        for j in range(1,n):
            edge = bm.edges.get((start,end))
            new_edge, vertex = bmesh.utils.edge_split(edge,start,1/(n-j+1))
            verts[idx+j] = vertex
            uv[vertex] = coords[idx+j]
            ring[0].append(new_edge)
            start = vertex


def fill_refinement(coords, constraints, outlines, eps, levels):
    """Refine the domain as a whole, leaving every original segment locked."""
    areas = [abs(sum(v.cross(poly[i-1]) for i,v in enumerate(poly)))*0.5
             for poly in outlines]
    area = areas[0]-sum(areas[1:])
    perimeter = sum((coords[a]-coords[b]).length for a,b in constraints)
    if area <= eps*perimeter:
        raise ValueError("Fill: unstable projection")
    # Use both the typical triangle area and stroke width for narrow letters.
    pitch = min(sqrt(area/max(1,len(coords)-2)), 1.4*area/perimeter)
    # Bound density for long thin strokes with sparse borders.
    pitch = max(pitch,sqrt(area/(3*len(coords)))) / (2**(levels-1))
    if pitch <= eps or area/(pitch*pitch)>MAX_SAMPLES:
        raise ValueError("Fill: reduce Subdivisions")
    start = len(coords)
    try:
        coords.extend(lattice(outlines,pitch,min(2*pitch,0.55*area/perimeter)))
    except ValueError as exc:
        raise ValueError("Fill: reduce Subdivisions for this opening") from exc
    if len(coords)==start:
        # A tiny or narrow domain may miss all lattice sites. Place one
        # sample at the centre of its largest inscribed triangle circle.
        best=0
        for tri in triangulate_domain(coords,constraints,eps):
            a,b,c=(coords[i] for i in tri)
            x,y,z=(b-c).length,(c-a).length,(a-b).length
            radius=abs((b-a).cross(c-a))/(x+y+z)
            if radius>best:
                best=radius
                point=(x*a+y*b+z*c)/(x+y+z)
        if best>eps:
            coords.append(point)
    if len(coords)>MAX_SAMPLES:
        raise ValueError("Fill: reduce Subdivisions")
    return triangulate_domain(coords,constraints,eps)


def triangle_patch(bm, group, plane, limit, warnings, split, angle, fill_levels=0):
    origin, basis, rings, uv = plane
    if limit <= 0:
        raise ValueError("Max Edge Length must be positive")
    inv = basis.inverted()
    outlines = [[uv[v] for v in loop] for loop in rings]
    eps = max(p.length for p in outlines[0])*1e-7
    sizes = [(v-poly[i-1]).length for poly in outlines for i,v in enumerate(poly)]
    if not sizes or min(sizes)<=eps:
        raise ValueError("Zero-length edge in projection")
    pitch = limit*.78
    if split:
        # A long stroke can be narrower than the requested maximum.
        # Estimate its width from area/perimeter; ignore isolated short edges.
        areas = [abs(sum(v.cross(poly[i-1]) for i,v in enumerate(poly)))
                 for poly in outlines]
        width = (areas[0]-sum(areas[1:]))/sum(sizes)
        if width>eps:
            pitch = min(pitch, width*.64)
    elif not fill_levels and max(sizes)>limit+4*eps:
        warnings.add("Long rim edges locked: enable Subdivide Boundary")
    verts,coords,constraints,plans,actual = sampled_border(group,rings,uv,basis,pitch,split)
    if fill_levels:
        inside = fill_refinement(coords,constraints,outlines,eps,fill_levels)
    else:
        coords.extend(lattice(outlines,pitch))
        if len(coords)>MAX_SAMPLES:
            raise ValueError("Increase Max Edge Length: too many points")
        inside = adaptive_cdt(coords,constraints,eps,limit,angle,warnings)
    border = {tuple(sorted(e)) for e in constraints}
    if not inside:
        return []
    for tri in inside:
        if len(tri)!=3:
            raise ValueError("Invalid triangulation")
        for i,b in enumerate(tri):
            a = tri[i-1]
            if max(a,b)<len(verts) and tuple(sorted((a,b))) not in border:
                if verts[a] is not None and verts[b] is not None and bm.edges.get((verts[a],verts[b])) is not None:
                    raise ValueError("Existing interior edge; skipped opening")
    heights = {}
    if not group[0][4]:
        # Lift the projected samples onto a triangulation of the original
        # rim. No smoothing or projection is applied to existing vertices.
        from mathutils.bvhtree import BVHTree
        from mathutils.geometry import barycentric_transform
        flat, _, base, mapping, _, _ = delaunay_2d_cdt(
            coords[:len(verts)], constraints, [], 0, eps)
        flat = [p.to_3d() for p in flat]
        if len(flat) != len(verts) or any(len(row)!=1 for row in mapping):
            raise ValueError("Triangulated: rim overlaps in projection")
        actual = [actual[row[0]] for row in mapping]
        tree = BVHTree.FromPolygons(flat, base, all_triangles=True)
        for i in range(len(verts),len(coords)):
            point = coords[i].to_3d()
            _, _, index, _ = tree.find_nearest(point)
            if index is None:
                raise ValueError("Triangulated: could not interpolate the opening")
            a,b,c = base[index]
            heights[i] = barycentric_transform(point,flat[a],flat[b],flat[c],
                                                actual[a],actual[b],actual[c]).z
    made, new = [], []
    try:
        if split:
            split_rims(bm,plans,verts,uv,coords)
        index = dict(enumerate(verts))
        for tri in inside:
            for i in tri:
                if i not in index:
                    local = coords[i].to_3d()
                    local.z = heights.get(i,0.0)
                    index[i] = bm.verts.new(origin + inv @ local)
                    new.append(index[i])
            made.append(bm.faces.new([index[i] for i in tri]))
        return made
    except (RuntimeError, ValueError):
        bmesh.ops.delete(bm, geom=made, context='FACES_ONLY')
        bmesh.ops.delete(bm, geom=new, context='VERTS')
        raise


def refine(bm, faces, levels):
    # Preserve all perimeter edges even on a single triangle or quad.
    for _ in range(levels):
        large = [f for f in faces if len(f.verts)>4 or
                 (len(f.verts)==4 and any(not l.is_convex for l in f.loops))]
        if large:
            keep = set(faces)-set(large)
            faces = list(keep) + list(bmesh.ops.triangulate(bm,faces=large)['faces'])
        result = []
        for f in faces:
            vs = list(f.verts)
            center = f.calc_center_median()
            material = f.material_index
            if len(vs)==3:
                mid = bm.verts.new(center)
                polys = [(vs[i-1],v,mid) for i,v in enumerate(vs)]
            else:
                inner = [bm.verts.new(center.lerp(v.co, 0.42)) for v in vs]
                polys = [inner]+[(vs[i-1],v,inner[i],inner[i-1]) for i,v in enumerate(vs)]
            bm.faces.remove(f)
            for poly in polys:
                face = bm.faces.new(poly)
                face.material_index = material
                face.normal_update()
                result.append(face)
        faces = result
    return faces


def continuation(group, layer, uv, faces):
    # Fit an affine transformation from three non-collinear rim samples.
    # Require agreement at every old face corner, including both sides of seams.
    values = {}
    for ring in group:
        for e in ring[0]:
            old = [l for l in e.link_loops if l.face not in faces]
            if len(old)!=1:
                return None
            for l in (old[0],old[0].link_loop_next):
                v = l.vert
                val = l[layer].uv.copy()
                if (values.setdefault(v,val)-val).length > 1e-5:
                    return None
    a = next(iter(values))
    b = max(values,key=lambda v:(uv[v]-uv[a]).length_squared)
    line = uv[b]-uv[a]
    c = max(values,key=lambda v:abs(line.cross(uv[v]-uv[a])))
    source = Matrix((line,uv[c]-uv[a])).transposed()
    target = Matrix((values[b]-values[a],values[c]-values[a])).transposed()
    if abs(target.determinant())<1e-12 or not source.determinant():
        return None
    transform = target @ source.inverted()
    def project(p):
        return values[a]+transform @ (p-uv[a])
    if any((project(uv[v])-val).length>1e-5 for v,val in values.items()):
        return None
    return project


def map_patch(bm, group, plane, faces, mode, warnings):
    origin,basis,_,uv = plane
    layer = bm.loops.layers.uv.active
    project = None
    if mode=='EXTEND':
        if layer is not None:
            project = continuation(group,layer,uv,set(faces))
        if project is None:
            warnings.add("No continuous affine UV border; used planar UVs")
    if layer is None:
        layer = bm.loops.layers.uv.new("UVMap")
    if project is None:
        lo = Vector((min(p.x for p in uv.values()),min(p.y for p in uv.values())))
        size = max(max(p.x-lo.x,p.y-lo.y) for p in uv.values())
        def project(p):
            return (p-lo)/size
    for face in faces:
        for loop in face.loops:
            loop[layer].uv = project((basis @ (loop.vert.co-origin)).to_2d())


def _pairs(np, tri, count):
    """Broad phase: overlapping boxes involving at least one new triangle."""
    lo, hi = tri.min(1), tri.max(1)
    # Spatially sort the leaves of a binary box hierarchy.
    xyz = ((lo + hi - 2*lo.min(0)) * 511 / np.maximum(hi.max(0)-lo.min(0),1e-30)).astype(np.int64)
    code = np.zeros(len(tri), dtype=np.int64)
    for k in range(10):
        for j in range(3):
            code |= ((xyz[:, j] >> k) & 1) << (3*k+j)
    order = code.argsort()
    boxes = [(lo[order], hi[order], order<count)]
    while len(boxes[-1][0]) > 1:
        a,b,new = boxes[-1]
        idx = np.arange(0,len(a),2)
        boxes.append((np.minimum.reduceat(a,idx),np.maximum.reduceat(b,idx),
                      np.logical_or.reduceat(new,idx)))
    def visit(level, i, j):
        a,b,new = boxes[level]
        valid = (j<len(a)) & (i<=j)
        i,j = i[valid],j[valid]
        keep = (new[i]|new[j]) & (a[i]<=b[j]).all(1) & (b[i]>=a[j]).all(1)
        if not level:
            keep &= i!=j
            if keep.any():
                yield order[i[keep]],order[j[keep]]
            return
        i,j = i[keep],j[keep]
        for k in range(0,len(i),8192):
            yield from visit(level-1, (i[k:k+8192,None]*2+[0,0,1,1]).ravel(),
                            (j[k:k+8192,None]*2+[0,1,0,1]).ravel())
    yield from visit(len(boxes)-1,np.array([0]),np.array([0]))


def _sat(np, a, b):
    """Triangle intersection, including coplanar overlap and segment vs triangle."""
    origin = a[:,:1]
    a,b = a-origin,b-origin
    ea,eb = np.roll(a,-1,1)-a,np.roll(b,-1,1)-b
    na,nb = np.cross(ea[:,0],ea[:,1]),np.cross(eb[:,0],eb[:,1])
    axes = np.concatenate((na[:,None],nb[:,None],np.cross(na[:,None],ea),
        np.cross(nb[:,None],eb),np.cross(nb[:,None],ea),np.cross(ea[:,:,None],eb[:,None]).reshape(-1,9,3)),axis=1)
    pa,pb = (np.einsum('ijk,ilk->ijl',p,axes) for p in (a,b))
    tol = 1e-12*np.abs(axes).max(2)*np.maximum(abs(a).max((1,2)),abs(b).max((1,2)))[:,None]
    return ~((pa.max(1)<pb.min(1)-tol)|(pb.max(1)<pa.min(1)-tol)).any(1)


def _collision(bm, faces):
    import numpy as np
    # Use Blender's actual triangulation of quads and n-gons.
    patch=set(faces)
    bm.verts.index_update()
    points=np.array([tuple(v.co) for v in bm.verts])
    new,other=[],[]
    for loops in bm.calc_loop_triangles():
        (new if loops[0].face in patch else other).append(tuple(l.vert.index for l in loops))
    if not new or not np.isfinite(points).all():
        return True
    ids=np.asarray(new+other)
    tri=points[ids]
    a=tri[:len(new)]
    if (np.linalg.norm(np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0]),axis=1)==0).any():
        return True
    # Exclude distant existing geometry before constructing the hierarchy.
    old=tri[len(new):]
    near=(old.min(1)<=a.max((0,1))).all(1)&(old.max(1)>=a.min((0,1))).all(1)
    if not near.all():
        ids=np.concatenate((ids[:len(new)],ids[len(new):][near]))
        tri=points[ids]
    for i,j in _pairs(np,tri,len(new)):
        common=ids[i,:,None]==ids[j,None,:]
        count=common.sum((1,2))
        if (count==3).any():
            return True
        mask=count==0
        if mask.any() and _sat(np,tri[i[mask]],tri[j[mask]]).any():
            return True
        # A shared corner is legitimate. Any further intersection reaches
        # at least one opposite edge, including in the coplanar case.
        mask=count==1
        if mask.any():
            a,b=tri[i[mask]],tri[j[mask]]
            for x,y,shared in ((a,b,common[mask].any(2)),(b,a,common[mask].any(1))):
                seg=x[~shared].reshape(-1,2,3)
                if _sat(np,seg[:,[0,1,0]],y).any():
                    return True
        # Neighbours along an edge may only overlap if folded onto one side.
        mask=count==2
        if mask.any():
            a,b=tri[i[mask]],tri[j[mask]]
            ca,cb=common[mask].any(2),common[mask].any(1)
            edge=a[ca].reshape(-1,2,3)
            u=edge[:,1]-edge[:,0]
            p,q=(np.cross(u,t-edge[:,0]) for t in (a[~ca],b[~cb]))
            if ((p*q).sum(1)>=(1-1e-13)*np.linalg.norm(p,axis=1)*np.linalg.norm(q,axis=1)).any():
                return True
    return False


def _curve(group, faces, matrix, options, warnings, method, original):
    """Estimate a height field in a world-metric rim frame, fixing the rim."""
    import numpy as np
    enabled,strength,depth,smooth,invert=options
    if not enabled or not strength:
        return []
    rim={v for ring in group for e in ring[0] for v in e.verts}
    inside=list({v for f in faces for v in f.verts}-rim)
    if not inside:
        hint="Reduce Max Edge Length" if method=='TRI' else "Increase Subdivisions"
        warnings.add("Curvature needs interior vertices. "+hint)
        return []
    origin,basis,_,_=frame(group,matrix)
    zdir=basis.inverted() @ Vector((0,0,1))
    seen=set(rim)
    front=rim
    samples=list(rim)
    weights=[2.0]*len(samples)
    for ring in range(depth):
        front={w for v in front for f in v.link_faces if f in original for w in f.verts}-seen
        if not front:
            break
        seen.update(front)
        samples.extend(front)
        weights.extend([1/(ring+1)]*len(front))
    if len(samples)==len(rim):
        warnings.add("Curvature needs adjacent faces")
        return []
    def xyz(verts):
        return np.array([tuple(basis @ (v.co-origin)) for v in verts])
    P=xyz(samples)
    center=P[:len(rim)].mean(0)
    scale=np.linalg.norm(P[:len(rim)]-center,axis=1).max()
    if scale<=0:
        raise ValueError("Invalid rim")
    P=(P-center)/scale
    Q=(xyz(inside)-center)/scale
    W=np.array(weights)
    def fit(A,b):
        return np.linalg.lstsq(A*W[:,None],b*W,rcond=1e-7)
    def design(p):
        x,y=p[:,0],p[:,1]
        return np.column_stack((x*x,x*y,y*y,x,y,np.ones(len(x))))
    # Recognize genuine spherical neighbourhoods, even for an off-axis cut.
    A=np.column_stack((2*P,np.ones(len(P))))
    sol,_,rank,_=fit(A,(P*P).sum(1))
    c=sol[:3]
    r2=sol[3]+c@c
    test=r2-((Q[:,:2]-c[:2])**2).sum(1)
    distinct_heights = len(np.unique(P[:,2].round(5)))
    if (rank==4 and distinct_heights>=3 and 0<r2<1e5 and test.min()>=0 and
            np.max(abs(np.linalg.norm(P-c,axis=1)-np.sqrt(r2)))<1e-4
            and np.ptp(P[:len(rim),2])<1e-4 and abs(c[2])>1e-5):
        h=c[2]-np.sign(c[2])*np.sqrt(test)
    else:
        coeff,_,rank,_=fit(design(P),P[:,2])
        if rank<6:
            warnings.add("Insufficient surface samples for curvature")
            return []
        h=design(Q)@coeff
        # Extend the residual at the locked boundary to avoid a step.
        from mathutils.kdtree import KDTree
        R=P[:len(rim)]
        residual=R[:,2]-design(R)@coeff
        tree=KDTree(len(R))
        for i,p in enumerate(R):
            tree.insert((p[0],p[1],0),i)
        tree.balance()
        for i,p in enumerate(Q):
            nearby=tree.find_n((p[0],p[1],0),min(8,len(R)))
            weights=[1/(d*d+1e-12) for _,_,d in nearby]
            h[i]+=sum(w*residual[k] for w,(_,k,_) in zip(weights,nearby))/sum(weights)
    if smooth:
        # Smooth the estimated height while holding all boundary samples fixed.
        index={v:i for i,v in enumerate(inside+samples[:len(rim)])}
        links=np.array([(i,index[e.other_vert(v)]) for i,v in enumerate(inside)
                        for e in v.link_edges if e.other_vert(v) in index])
        a,b=links.T
        xy=np.vstack((Q,P[:len(rim)]))
        wt=1/np.maximum(np.linalg.norm(xy[a,:2]-xy[b,:2],axis=1),1e-9)
        for _ in range(3):
            heights=np.concatenate((h,P[:len(rim),2]))
            avg=np.bincount(a,wt*heights[b])/np.bincount(a,wt)
            h=h+(avg-h)*smooth
    dz=(h-Q[:,2])*scale*strength*(-1 if invert else 1)
    if not np.isfinite(dz).all():
        raise ValueError("Unstable curvature estimate")
    return [(v,v.co.copy(),zdir*float(d)) for v,d in zip(inside,dz)]


def _safe_patch(bm, faces, moves, warnings):
    for factor in ((1.0,0.5,0.25,0.125,0.0) if moves else (0.0,)):
        for v,base,delta in moves:
            v.co=base+delta*factor
        for f in faces:
            f.normal_update()
        if not _collision(bm,faces):
            if moves and factor<1:
                warnings.add(f"Collision avoided. Used {100*factor:g}% of requested curvature")
            return True
    warnings.add("Intersection or degenerate face. Opening skipped")
    return False


def _discard(bm, faces, old_edges, old_verts, edges):
    border={v for e in edges for v in e.verts}
    added={e for f in faces for e in f.edges if e not in old_edges and e not in edges}
    interior={v for f in faces for v in f.verts if v not in border}
    bmesh.ops.delete(bm, geom=list(faces), context='FACES_ONLY')
    for e in added:
        if e.is_valid and e.is_wire:
            bm.edges.remove(e)
    for v in interior:
        if v.is_valid and not v.link_edges:
            bm.verts.remove(v)
    for v in border-old_verts:
        if v.is_valid:
            bmesh.utils.vert_dissolve(v)


def fill_boundaries(bm, max_sides, selected_only, method, span, offset, simple, warnings, patches=None, quad=DEFAULT_QUAD, stats=None, surface=DEFAULT_SURFACE, matrix=None):
    levels, spacing, uv_mode = surface[:3]
    split, angle = surface[3:5] if len(surface)>=5 else (False,radians(25))
    curve = surface[5:10] if len(surface)>=10 else (False,1,3,0,False)
    restrict = selected_only and (len(surface)<11 or surface[10])
    original = set(bm.faces) if curve[0] else None
    if matrix is None:
        matrix = Matrix.Identity(3)
    bm.normal_update()
    bm.edges.index_update()
    rings = list(boundary_rings([e for e in bm.edges if e.is_boundary]))
    if method in {"GRID", "TRI"}:
        rings.extend(boundary_rings([e for e in bm.edges if e.is_wire]))
    if method == "TRI" and not rings:
        warnings.add("Triangulated needs a closed rim. Check for open ends, branches or unwelded vertices")
    rings.sort(key=lambda ring: ring[0][0].index)
    # Process each outer contour with its direct counters, including
    # counters that belong to a separate mesh island.
    parents = [[j for j, r in enumerate(rings) if i != j and contains(r, s)]
               for i, s in enumerate(rings)]
    count = 0
    rims = []
    for i, ring in enumerate(rings):
        depth = len(parents[i])
        if depth % 2:
            continue
        group = [ring] + [rings[j] for j, p in enumerate(parents)
                          if i in p and len(p) == depth + 1]
        edges = [e for r in group for e in r[0]]
        if restrict and not any(e.select for e in edges):
            continue
        if selected_only and any(e.hide or any(v.hide for v in e.verts) for e in edges):
            warnings.add("Skipped contours with hidden geometry")
            continue
        if covered_side(group):
            warnings.add("Skipped an already covered boundary")
            continue
        if max_sides and any(len(r[0]) > max_sides for r in group):
            warnings.add(f"Max Sides = {max_sides} excluded larger contours. Set it to 0 for no limit")
            continue
        old_verts={v for e in edges for v in e.verts}
        old_edges={e for v in old_verts for e in v.link_edges}
        width = height = 0
        if levels and method != "TRI":
            base_count = len(edges) + 2*len(group)-4
            if method == "GRID":
                w = span or (len(edges)+2)//4
                base_count = w * (len(edges)//2 - w)
            if base_count * (5**levels) > 500000:
                warnings.add("Reduce Subdivisions for this large opening")
                continue
        refined_fill = method == "FILL" and levels > 0
        if method == "TRI" or refined_fill or uv_mode != "NONE":
            try:
                plane = frame(group, matrix)
            except ValueError as exc:
                warnings.add(str(exc))
                continue
        if method == "TRI" or refined_fill:
            try:
                if refined_fill:
                    faces = triangle_patch(bm, group, plane, 1.0, warnings, False, 0, levels)
                else:
                    faces = triangle_patch(bm, group, plane, spacing, warnings, split, angle)
                edges = [e for part in group for e in part[0]]
            except (ValueError, RuntimeError) as exc:
                warnings.add(str(exc))
                continue
        elif method == "GRID":
            if len(group) != 1:
                warnings.add("Nested contours skipped. Use Fill to keep cutouts")
                continue
            resolved = []
            faces = grid_patch(bm, ring, span, offset, simple, warnings, resolved)
            if faces and patches is not None:
                width = resolved[0]
                height = len(edges) // 2 - width
        else:
            if ring[2].length < 0.9:
                warnings.add("Skipped a degenerate contour")
                continue
            result = bmesh.ops.triangle_fill(
                bm, edges=edges, normal=ring[2], use_beauty=True)
            faces = [f for f in result["geom"] if isinstance(f, bmesh.types.BMFace)]
            if not all(e.is_manifold for e in edges):
                bmesh.ops.delete(bm, geom=faces, context="FACES")
                continue
            for f in faces:
                f.normal_update()
                if f.normal.dot(ring[2]) < 0:
                    f.normal_flip()
            if method == "QUAD":
                faces = quad_patch(bm, faces, quad)
        if not faces:
            continue
        for f in faces:
            f.normal_update()
        if levels and method in {"QUAD","GRID"}:
            faces = refine(bm, faces, levels)
        try:
            moves = _curve(group, faces, matrix, curve, warnings, method, original)
        except (ValueError,RuntimeError,ArithmeticError):
            warnings.add("Could not estimate curvature. Using original fill")
            moves = []
        if not _safe_patch(bm, faces, moves, warnings):
            _discard(bm,faces,old_edges,old_verts,set(edges))
            continue
        if uv_mode != "NONE":
            map_patch(bm, group, plane, faces, uv_mode, warnings)
        for f in faces:
            f.smooth = False
            if method == "QUAD" and stats is not None:
                stats[int(len(f.verts)==3)] += 1
        if patches is not None:
            patches.append((width, height, faces, edges))
        if faces and patches is None:
            rims.extend(edges)
        count += len(faces)
    if rims:
        # Keep only successful rims. Vertex-mode flushing would also select
        # edges between two selected loops, so leave that mode deselected.
        bm.select_history.clear()
        for elements in (bm.faces, bm.edges, bm.verts):
            for element in elements:
                if element.select:
                    element.select = False
        if selected_only and bm.select_mode == {'EDGE'}:
            for edge in rims:
                if not edge.hide:
                    edge.select_set(True)
    return count


def fill_mesh(mesh, max_sides, selected_only=False, method="FILL", span=0, offset=0, simple=False, warnings=None, quad=DEFAULT_QUAD, stats=None, surface=DEFAULT_SURFACE, matrix=None):
    options = (method, span, offset, simple, warnings if warnings is not None else set())
    if selected_only:
        bm = bmesh.from_edit_mesh(mesh)
        # Rejected boundary splits must not replace edges on the live edit mesh.
        if method=="TRI" and len(surface)>3 and surface[3]:
            trial=bm.copy()
            try:
                if not fill_boundaries(trial,max_sides,True,*options,quad=quad,
                                       surface=surface,matrix=matrix):
                    return 0
            finally:
                trial.free()
        count = fill_boundaries(bm, max_sides, True, *options, quad=quad, stats=stats, surface=surface, matrix=matrix)
        if count:
            bmesh.update_edit_mesh(mesh, loop_triangles=True, destructive=True)
        return count
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        count = fill_boundaries(bm, max_sides, False, *options, quad=quad, stats=stats, surface=surface, matrix=matrix)
        if count:
            bm.to_mesh(mesh)
            mesh.update()
        return count
    finally:
        bm.free()


def grid_preview(context, max_sides, span, offset, simple, method="GRID", outlines=None, quad=DEFAULT_QUAD, colors=None, surface=DEFAULT_SURFACE, totals=None):
    """Collect successful rims separately from the interior grid on temporary meshes."""
    editing = context.mode == 'EDIT_MESH'
    objects = context.objects_in_mode_unique_data if editing else context.selected_objects
    lines, dimensions, warnings = [], [], set()
    for obj in objects:
        if obj.type != 'MESH' or not obj.data.is_editable:
            continue
        mesh = obj.data
        bm = bmesh.from_edit_mesh(mesh).copy() if editing else bmesh.new()
        try:
            if not editing:
                bm.from_mesh(mesh)
            start_verts = len(bm.verts)
            patches = []
            fill_boundaries(bm, max_sides, editing, method, span, offset, simple,
                            warnings, patches, quad, surface=surface, matrix=obj.matrix_world.to_3x3())
            if totals is not None:
                key = mesh.as_pointer()
                if key not in totals:
                    sizes = [len(f.verts) for _,_,faces,_ in patches for f in faces]
                    totals[key] = (len(bm.verts)-start_verts, sizes.count(3), sizes.count(4),
                                   sum(n>4 for n in sizes))
            matrix = obj.matrix_world
            for width, height, faces, rim in patches:
                if width:
                    dimensions.append((width, height))
                interior = {e for face in faces for e in face.edges}
                if outlines is not None:
                    interior.difference_update(rim)
                    for edge in rim:
                        outlines.extend(tuple(matrix @ v.co) for v in edge.verts)
                if colors is not None and method == "QUAD":
                    for face in faces:
                        bucket = colors[int(len(face.verts) == 3)]
                        bucket.append([tuple(matrix @ v.co) for v in face.verts])
                for edge in interior:
                    lines.extend(tuple(matrix @ v.co) for v in edge.verts)
        finally:
            bm.free()
    return lines, dimensions, warnings


def method_property():
    return EnumProperty(name="Method", items=[
        ("FILL", "Fill", "Beauty triangulation (Alt+F) at zero subdivisions. Refine the interior with constrained Delaunay at higher levels"),
        ("TRI", "Triangulated", "Adaptive constrained Delaunay fill with adjustable vertex density"),
        ("QUAD", "Quad Fill", "Pair new triangles while keeping the original rim"),
        ("GRID", "Grid Fill", "Create quads on simple even loops")], default="FILL")


def span_property():
    return IntProperty(name="Span", default=0, min=0,
                       description="Quads along one side (0 = automatic)")


def offset_property():
    return IntProperty(name="Offset", default=0,
                       description="Shift the grid corners by this many edges")


def simple_property():
    return BoolProperty(name="Simple Blending", default=False,
                        description="Use simple interpolation for the new vertices")


def face_property():
    return FloatProperty(name="Face Angle", subtype='ANGLE', min=0, max=pi/2,
                         default=DEFAULT_QUAD[0], description="Maximum angle between triangle normals")


def shape_property():
    return FloatProperty(name="Shape Angle", subtype='ANGLE', min=0, max=radians(89),
                         default=DEFAULT_QUAD[1], description="Maximum corner deviation from 90 degrees")


def optimize_property():
    return BoolProperty(name="Optimize Quads", default=True,
                        description="Find additional valid pairs using alternating paths")


def levels_property():
    return IntProperty(name="Subdivisions", min=0, max=3, default=0,
                       description="Refine new faces only, keeping every rim edge intact")


def spacing_property():
    return FloatProperty(name="Max Edge Length", subtype="DISTANCE", unit="LENGTH",
                         min=0.000001, default=0.1, precision=5,
                         description="Projected edge length target in scene units. Locked edges can exceed it")


def split_property():
    return BoolProperty(name="Subdivide Boundary", default=False,
                        description="Insert vertices on long rim edges, including adjacent face loops; keep the silhouette")


def angle_property():
    return FloatProperty(name="Min Angle", subtype="ANGLE", default=radians(25),
                         min=0, max=radians(40), description="Minimum angle target for adaptive refinement")


def uv_property():
    return EnumProperty(name="New Face UVs", items=[
        ("NONE", "No Projection", "No explicit UV mapping. Blender may still assign default or interpolated coordinates"),
        ("PLANAR", "Planar", "Generate UVs for the new faces only. Fit each patch independently in the unit square"),
        ("EXTEND", "Extend Adjacent", "Continue compatible UVs from the rim onto new faces, otherwise project them onto a plane")], default="NONE")


def draw_options(layout, data, prefix="", *, show_method=True):
    if show_method:
        layout.prop(data, prefix + "method")
    grid = getattr(data, prefix + "method") == "GRID"
    limit = prefix + ("grid_max_sides" if prefix and grid else "max_sides")
    layout.prop(data, limit, text="Max Sides (0 = All)")
    if getattr(data, prefix + "method") == "QUAD":
        for key in ("face_angle", "shape_angle", "optimize"):
            layout.prop(data, prefix + key)
    if getattr(data, prefix + "method") == "TRI":
        for key in ("spacing", "min_angle", "split_boundary"):
            layout.prop(data, prefix + key)
    else:
        layout.prop(data, prefix + ("grid_levels" if grid else "levels"))
    layout.prop(data, prefix+"curvature")
    if getattr(data,prefix+"curvature"):
        for key in ("strength","sample_rings","smoothness","invert_curve"):
            layout.prop(data, prefix+key)
    uv_column = layout.column(align=True)
    uv_column.use_property_split = False
    uv_column.label(text="New Face UVs")
    uv_column.prop(data, prefix + "uv_mode", text="")
    value = getattr(data, limit)
    if grid and value and value < 2 * (max(1, getattr(data, prefix + "span")) + 1):
        row = layout.row()
        row.alert = True
        row.label(text="Max Sides too low for Span", icon="ERROR")
    if getattr(data, prefix + "method") == "GRID":
        layout.prop(data, prefix + "span")
        layout.prop(data, prefix + "offset")
        layout.prop(data, prefix + "simple")


_FIELDS = ("method", "max_sides", "span", "offset", "simple", "face_angle",
           "shape_angle", "optimize", "levels", "grid_levels", "spacing", "uv_mode", "split_boundary", "min_angle", 'curvature', 'strength', 'sample_rings', 'smoothness', 'invert_curve', 'use_selection')
_PANEL_FIELDS = _FIELDS + ("grid_max_sides",)


def panel_state(wm):
    return {k: getattr(wm, "cap_holes_" + k) for k in _PANEL_FIELDS}


def set_panel(wm, values):
    for k, v in values.items():
        name = "cap_holes_" + k
        if getattr(wm, name) != v:
            setattr(wm, name, v)


def read_settings(op, state):
    for key in _FIELDS:
        source = "grid_max_sides" if key == "max_sides" and state["method"] == "GRID" else key
        setattr(op, key, state[source])


def targets(context):
    objects = context.objects_in_mode_unique_data if context.mode == 'EDIT_MESH' else context.selected_objects
    return (context.mode, tuple(sorted((obj.as_pointer(), obj.data.as_pointer())
                                      for obj in objects if obj.type == 'MESH')))


# Defer operator invocation until Blender has finished drawing the sidebar.
_auto_preview = {}


def _visible(area):
    if area.type != 'VIEW_3D' or not area.spaces.active.show_region_ui:
        return False
    return any(r.type == 'UI' and r.width > 1 and
               getattr(r, 'active_panel_category', 'Hole Filler') == 'Hole Filler'
               for r in area.regions)


def _enabled(context):
    addon = context.preferences.addons.get(__package__)
    return addon is None or addon.preferences.auto_preview


def _selection(context):
    mode, objects = targets(context)
    if mode not in {'OBJECT', 'EDIT_MESH'} or not objects:
        return None
    edges = ()
    if mode == 'EDIT_MESH':
        edges = tuple(sorted((obj.data.as_pointer(), tuple(
            i for i, edge in enumerate(bmesh.from_edit_mesh(obj.data).edges)
            if edge.select and not edge.hide))
            for obj in context.objects_in_mode_unique_data
            if obj.type == 'MESH' and obj.data.total_edge_sel))
        if not any(indices for _, indices in edges):
            return None
    return mode, objects, edges, context.window_manager.cap_holes_method


def _stop_pending():
    if bpy.app.timers.is_registered(_start_preview):
        bpy.app.timers.unregister(_start_preview)
    _auto_preview.pop('pending', None)


def _remember(context):
    _stop_pending()
    if getattr(context, 'window', None) and not bpy.app.background:
        _auto_preview['seen'] = _selection(context)


def _schedule_preview(context, allowed):
    if not getattr(context, 'window', None) or context.region.type != 'UI':
        return
    if not _enabled(context) or not _visible(context.area):
        return
    key = _selection(context) if allowed else None
    if not key or key == _auto_preview.get('seen'):
        _stop_pending()
        if not key:
            _auto_preview.clear()
        return
    pending = context.window.as_pointer(), context.area.as_pointer(), key, tuple(panel_state(context.window_manager).items())
    if pending != _auto_preview.get('pending'):
        _stop_pending()
        _auto_preview['pending'] = pending
        bpy.app.timers.register(_start_preview, first_interval=0.15)


def _start_preview():
    from types import SimpleNamespace
    pending = _auto_preview.pop('pending', None)
    if not pending or _previews:
        return
    win_id, area_id, key, settings = pending
    ctx = bpy.context
    win = next((w for w in ctx.window_manager.windows if w.as_pointer() == win_id), None)
    if not win or not _enabled(ctx):
        return
    area = next((a for a in win.screen.areas if a.as_pointer() == area_id), None)
    if not area or not _visible(area):
        return
    region = next((r for r in area.regions if r.type == 'WINDOW'), None)
    if not region:
        return
    with ctx.temp_override(window=win, area=area, region=region):
        if (_selection(ctx) != key or panel_state(ctx.window_manager) != dict(settings)
                or not bpy.ops.mesh.cap_holes.poll()):
            area.tag_redraw()
            return
        _auto_preview['seen'] = key
        args = SimpleNamespace()
        read_settings(args, dict(settings))
        bpy.ops.mesh.cap_holes('INVOKE_DEFAULT', interactive=True, automatic=True, **vars(args))


def change_setting(op, key, shift):
    if key == 'U':
        modes = ('NONE', 'PLANAR', 'EXTEND')
        op.uv_mode = modes[(modes.index(op.uv_mode) + 1) % len(modes)]
    elif op.method == 'GRID' and key == 'S':
        op.simple = not op.simple
    elif op.method == 'GRID' and key == 'A':
        op.span = 0
    elif key in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE', 'UP_ARROW', 'DOWN_ARROW'}:
        step = 1 if key in {'WHEELUPMOUSE', 'UP_ARROW'} else -1
        if op.method == 'TRI':
            op.spacing = max(1e-6, op.spacing * (1.025 if shift else 1.2) ** -step)
        elif op.method == 'GRID':
            if shift:
                op.offset += step
            else:
                start = op.span or min((w for w, h in op._dims), default=1)
                limit = min((w+h-1 for w,h in op._dims), default=max(1,start))
                op.span = max(1, min(limit, start + step))
        elif op.method == 'QUAD' and shift:
            op.shape_angle = min(radians(89),max(0,op.shape_angle + radians(step)))
        else:
            op.levels = max(0, min(3, op.levels + step))
    else:
        return False
    return True


def preview_label(op, context):
    if op.method == 'TRI':
        units = context.scene.unit_settings
        if units.system == 'NONE':
            dist = f"{op.spacing:.6g} BU"
        else:
            dist = bpy.utils.units.to_string(units.system, 'LENGTH',
                                             op.spacing * units.scale_length, precision=5)
        return f"Triangulated {dist} | Ctrl+Wheel: density, Shift: fine"
    if op.method == 'GRID':
        sizes = " / ".join(f"{w} x {h}" for w,h in sorted(set(op._dims))[:3])
        blend = "Simple" if op.simple else "Blend"
        return f"Grid {sizes} | Ctrl+Wheel: Span {op.span or 'Auto'} | Ctrl+Shift: Offset {op.offset} | S: {blend} | A: Auto"
    title = {'FILL':'Fill','TRI':'Triangulated','QUAD':'Quad Fill'}[op.method]
    return f"{title} | Ctrl+Wheel: Subdivisions {op.levels}"


# Keep preview cancellation independent of the Blender undo stack.
# Applied fills use Blender's own history to preserve UVs, selection and
# other mesh layers, only while the matching operation is still current.
_history = {}
_reopen = {}


@bpy.app.handlers.persistent
def clear_history(*args):
    _stop_pending()
    _auto_preview.clear()
    _grid_cache.clear()
    _history.clear()
    _reopen.clear()


def last_action(context):
    ops = context.window_manager.operators
    if not ops:
        return None
    return ops[-1].as_pointer()


def available(context, action):
    if _previews or _history.get("action") != action:
        return False
    if _history["targets"] != targets(context):
        return False
    top = last_action(context)
    if top != _history["top"]:
        return False
    if action == "UNDO":
        return bpy.ops.ed.undo.poll()
    return bpy.ops.ed.redo.poll()


class WM_OT_cap_holes_history(Operator):
    """Cancel the latest fill or restore the fill just cancelled"""
    bl_idname = "wm.cap_holes_history"
    bl_label = "Hole Filler History"
    bl_options = {'INTERNAL'}
    action: EnumProperty(items=[('UNDO', "Cancel", "Undo last fill"),
                                ('REDO', "Redo", "Restore cancelled fill")])

    def execute(self, context):
        action = self.action
        if not available(context, action):
            return {'CANCELLED'}
        # The undo/redo handlers invalidate old references during this call.
        undo = action == "UNDO"
        result = bpy.ops.ed.undo() if undo else bpy.ops.ed.redo()
        if 'FINISHED' not in result:
            return {'CANCELLED'}
        _remember(bpy.context)
        _history.update(action="REDO" if undo else "UNDO",
                        targets=targets(bpy.context), top=last_action(bpy.context))
        if bpy.context.area:
            bpy.context.area.tag_redraw()
        return {'FINISHED'}


def history_row(layout, context, preview=False):
    row = layout.row(align=True)
    left = row.row(align=True)
    right = row.row(align=True)
    if preview:
        left.operator("wm.hole_filler_preview_action", text="Cancel", icon="X").apply = False
        right.enabled = False
    else:
        left.enabled = available(context, "UNDO")
        left.operator("wm.cap_holes_history", text="Cancel", icon="BACK").action = 'UNDO'
        if _reopen and _reopen['targets'] == targets(context):
            right.operator_context = 'INVOKE_DEFAULT'
            op = right.operator("mesh.cap_holes", text="Redo", icon="FORWARD")
            op.interactive = True
            for key, value in _reopen['settings'].items():
                setattr(op, key, value)
            return
        right.enabled = available(context, "REDO")
    right.operator("wm.cap_holes_history", text="Redo", icon="FORWARD").action = 'REDO'


class WM_OT_hole_filler_preview_action(Operator):
    """Confirm or discard the current temporary mesh"""
    bl_idname = "wm.hole_filler_preview_action"
    bl_label = "Hole Filler Preview"
    bl_options = {'INTERNAL'}
    apply: BoolProperty(default=False)

    def execute(self, context):
        for state in _previews.values():
            if state['area'] == context.area:
                state['request'] = 'APPLY' if self.apply else 'CANCEL'
                return {'FINISHED'}
        return {'CANCELLED'}


def release_preview(state, wm, applied=False):
    if state.get('timer') is not None:
        try:
            wm.event_timer_remove(state['timer'])
        except (RuntimeError, ValueError, ReferenceError):
            pass
    if state.get('handle') is not None:
        try:
            bpy.types.SpaceView3D.draw_handler_remove(state['handle'], 'WINDOW')
        except (RuntimeError, ValueError, ReferenceError):
            pass
    if not applied and hasattr(wm, "cap_holes_method"):
        set_panel(wm, state['initial'])
    try:
        state['area'].header_text_set(None)
        state['area'].tag_redraw()
    except (RuntimeError, ReferenceError):
        pass


def in_canvas(area, event):
    """Use window coordinates: the sidebar can overlap the WINDOW region."""
    x, y = event.mouse_x, event.mouse_y
    on_canvas = False
    for region in area.regions:
        if region.width <= 1 or region.height <= 1:
            continue
        if not (region.x <= x < region.x + region.width and
                region.y <= y < region.y + region.height):
            continue
        if region.type == "WINDOW":
            on_canvas = True
        elif region.type not in {"TEMPORARY", "XR"}:
            return False
    return on_canvas


def navigation_zone(area, event, prefs):
    """Allow Blender to pick its own navigation gizmos in the visible corner."""
    space = area.spaces.active
    if not (space.show_gizmo and space.show_gizmo_navigate and prefs.view.show_gizmo):
        return False
    x, y = event.mouse_x, event.mouse_y
    region = next((r for r in area.regions if r.type == 'WINDOW'
                   and r.x <= x < r.x+r.width and r.y <= y < r.y+r.height), None)
    if region is None:
        return False
    right, top = region.x + region.width, region.y + region.height
    # In overlap mode the N panel and headers cover part of WINDOW.
    # Otherwise their bounds already lie outside it.
    for r in area.regions:
        if r.width <= 1 or r.height <= 1:
            continue
        if r.type == 'UI' and r.alignment == 'RIGHT' and x < r.x < right:
            right = r.x
        elif r.type in {'HEADER', 'TOOL_HEADER'} and r.alignment == 'TOP' and y < r.y < top:
            top = r.y
    scale = prefs.system.ui_scale or 1.0
    size = getattr(prefs.view, 'gizmo_size_navigate_v3d', 80)
    dx, dy = (right-x)/scale, (top-y)/scale
    # One space for the orientation sphere, plus the narrow strip of
    # zoom/pan/camera buttons underneath. No mesh action occurs here.
    return ((dx <= size+22 and dy <= size+22) or
            (dx <= 44 and dy <= size+165))


class MESH_OT_cap_holes(Operator):
    """Fill open boundaries on selected meshes or only marked openings in Edit Mode"""

    bl_idname = "mesh.cap_holes"
    bl_label = "Hole Filler"
    bl_options = {"REGISTER", "UNDO"}

    method: method_property()
    span: span_property()
    offset: offset_property()
    simple: simple_property()
    face_angle: face_property()
    shape_angle: shape_property()
    optimize: optimize_property()
    levels: levels_property()
    grid_levels: levels_property()
    spacing: spacing_property()
    split_boundary: split_property()
    min_angle: angle_property()
    uv_mode: uv_property()
    curvature: BoolProperty(name="Surface Curvature", default=False, description="Estimate the missing surface from adjacent geometry and move only interior vertices")
    strength: FloatProperty(name="Strength", subtype="FACTOR", default=1.0, min=0, max=1)
    sample_rings: IntProperty(name="Sample Rings", default=3, min=1, max=12, description="Adjacent face rings used to estimate curvature")
    smoothness: FloatProperty(name="Smoothness", subtype="FACTOR", default=0.0, min=0, max=1, description="Smooth estimated heights with the rim locked")
    invert_curve: BoolProperty(name="Invert", default=False, description="Reverse the displacement from the original fill")
    use_selection: BoolProperty(name="Use Selection", default=True, options={"SKIP_SAVE"}, description="Limit filling to openings with a selected edge in Edit Mode. Disable to include all visible openings")


    def draw(self, context):
        if context.mode == 'EDIT_MESH':
            self.layout.prop(self,"use_selection")
        draw_options(self.layout, self)

    max_sides: IntProperty(
        name="Max Sides",
        description="Maximum number of boundary edges per hole (0 = unlimited)",
        default=0,
        min=0,
    )

    @classmethod
    def poll(cls, context):
        return context.mode in {"OBJECT", "EDIT_MESH"} and any(
            obj.type == "MESH" for obj in context.selected_objects
        )

    automatic: BoolProperty(default=False, options={'HIDDEN', 'SKIP_SAVE'})
    interactive: BoolProperty(default=False, options={'HIDDEN', 'SKIP_SAVE'})

    def _refresh(self, context):
        outlines = []
        totals = {}
        colors = ([], [])
        lines, dimensions, warnings = grid_preview(
            context, self.max_sides, self.span, self.offset, self.simple, self.method, outlines, quad_settings(self), colors, surface_options(self, context), totals)
        self._state.pop('quad_counts', None)
        self._batch = None
        self._dims = dimensions
        if not outlines:
            self._state['summary'] = ""
            self._state['warning'] = "; ".join(sorted(warnings)) or "No eligible boundary"
            if self.method == 'GRID':
                if not any("Intersection" in warning for warning in warnings):
                    self._state['warning'] = _grid_hint(warnings)
            self._area.header_text_set(self._state['warning'].replace('\n', ' ') + " | Adjust settings or Esc")
            self._tints = []
            self._inside = None
            return False
        import gpu
        from gpu_extras.batch import batch_for_shader
        self._shader = gpu.shader.from_builtin("POLYLINE_UNIFORM_COLOR")
        self._batch = batch_for_shader(self._shader, 'LINES', {"pos": outlines})
        self._inside = batch_for_shader(self._shader, 'LINES', {"pos": lines}) if lines else None
        self._tints = []
        if self.method == 'QUAD':
            self._solid = gpu.shader.from_builtin("UNIFORM_COLOR")
            for polygons, tint in zip(colors, ((0.05, 0.9, 0.25, 0.48), (1.0, 0.36, 0.02, 0.75))):
                coords = [poly[k] for poly in polygons for i in range(1, len(poly)-1)
                          for k in (0, i, i+1)]
                if coords:
                    batch = batch_for_shader(self._solid, 'TRIS', {"pos": coords})
                    self._tints.append((batch, tint))
        verts, tris, quads, ngons = (sum(row[i] for row in totals.values()) for i in range(4))
        summary = f"+{verts} verts | {tris} tris | {quads} quads"
        if ngons:
            summary += f" | {ngons} n-gons"
        if self.method == 'QUAD':
            self._state['quad_counts'] = verts, quads, tris
            summary += f" ({100*quads/max(1,quads+tris):.1f}%)"
        self._state['summary'] = summary
        self._state['warning'] = "; ".join(sorted(warnings))
        self._area.header_text_set(
            f"{preview_label(self,context)} | {summary} | U: {self.uv_mode.title()} | Enter: Fill Holes  Esc: Cancel")
        return True

    def _draw(self):
        if bpy.context.area != self._area or self._batch is None:
            return
        import gpu
        old_depth = gpu.state.depth_test_get()
        try:
            gpu.state.depth_test_set('LESS_EQUAL')
            if self._tints:
                blend = gpu.state.blend_get()
                try:
                    gpu.state.blend_set('ALPHA')
                    self._solid.bind()
                    for batch, tint in self._tints:
                        self._solid.uniform_float("color", tint)
                        batch.draw(self._solid)
                finally:
                    gpu.state.blend_set(blend)
            self._shader.bind()
            self._shader.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
            if self._inside is not None:
                self._shader.uniform_float("lineWidth", 1.6)
                self._shader.uniform_float("color", (0.05, 0.9, 0.72, 1.0))
                self._inside.draw(self._shader)
            self._shader.uniform_float("lineWidth", 4.0)
            self._shader.uniform_float("color", (0.025, 0.36, 1.0, 1.0))
            self._batch.draw(self._shader)
        finally:
            gpu.state.depth_test_set(old_depth)

    def _sync(self, context, from_panel=False):
        wm = context.window_manager
        state = self._state
        current = panel_state(wm)
        if from_panel:
            if current == state.get('last') and not state.get('dirty'):
                return
            # Keep Auto distinct from the resolved width displayed in the panel.
            if (state.get('auto') and current["span"] == state["last"]["span"]):
                current["span"] = 0
            read_settings(self, current)
        state['dirty'] = False
        state['valid'] = self._refresh(context)
        values = {k:getattr(self,k) for k in _FIELDS if k != "max_sides"}
        values["grid_max_sides" if self.method=="GRID" else "max_sides"] = self.max_sides
        state['auto'] = self.span == 0
        if self.method == 'GRID' and state['auto']:
            widths = {w for w, h in self._dims}
            if len(widths) == 1:
                values['span'] = next(iter(widths))
        set_panel(wm, values)
        state['last'] = panel_state(wm)
        self._area.tag_redraw()

    def invoke(self, context, event):
        if not self.interactive:
            return self.execute(context)
        self._area = context.area
        if _previews or not self._area or self._area.type != 'VIEW_3D':
            return {'CANCELLED'}
        wm = context.window_manager
        _reopen.clear()
        self._preview_key = id(self)
        self._state = dict(area=self._area, initial=panel_state(wm), request=None,
                           targets=targets(context), valid=False, summary="", warning="")
        _previews[self._preview_key] = self._state
        try:
            self._sync(context)
            if self.automatic and not self._state['valid']:
                if 'Intersection' in self._state['warning']:
                    self.report({'WARNING'}, self._state['warning'])
                self.cancel(context)
                return {'CANCELLED'}
            self._state['started_auto'] = self.automatic
            self._state['handle'] = bpy.types.SpaceView3D.draw_handler_add(
                self._draw, (), 'WINDOW', 'POST_VIEW')
            self._state['timer'] = wm.event_timer_add(0.08, window=context.window)
            if wm.modal_handler_add(self) is False:
                self.cancel(context)
                return {'CANCELLED'}
            return {'RUNNING_MODAL'}
        except Exception:
            self.cancel(context)
            raise

    def cancel(self, context):
        state = _previews.pop(getattr(self, '_preview_key', None), None)
        if state is not None:
            if state.get("valid") and state["targets"] == targets(context):
                _reopen.update(targets=state["targets"],
                               settings={k:getattr(self,k) for k in _FIELDS})
            release_preview(state, context.window_manager)
            _remember(context)
        self._batch = None

    def _confirm(self, context):
        self._sync(context, from_panel=True)
        if not self._state['valid']:
            return {'RUNNING_MODAL'}
        self.interactive = False
        result = self.execute(context)
        if 'FINISHED' in result:
            set_panel(context.window_manager, {'span':self.span})
            release_preview(_previews.pop(self._preview_key), context.window_manager, True)
            self._batch = None
        else:
            self.cancel(context)
        return result

    def modal(self, context, event):
        if self._preview_key not in _previews:
            return {'CANCELLED'}
        try:
            return self._event(context, event)
        except Exception:
            self.cancel(context)
            raise

    def _event(self, context, event):
        key = event.type
        state = self._state
        # A screenshot tool or another window may temporarily take focus.
        # Keep the GPU batches, panel values and timer alive.
        if key in {'WINDOW_DEACTIVATE', 'WINDOW_ACTIVATE'}:
            self._area.tag_redraw()
            return {'PASS_THROUGH'}
        if getattr(event, 'oskey', False) or key == 'OSKEY':
            return {'PASS_THROUGH'}
        if state.get('started_auto'):
            if key == 'N':
                return {'PASS_THROUGH'}
            if key == 'TIMER' and (self._area not in list(context.screen.areas)
                    or not _visible(self._area) or not _enabled(context)
                    or (context.area == self._area and targets(context) != state['targets'])):
                self.cancel(context)
                _auto_preview.clear()
                return {'CANCELLED'}
        if key == 'ESC' and event.value == 'PRESS':
            self.cancel(context)
            return {'CANCELLED'}
        if key == 'TIMER':
            action, state['request'] = state['request'], None
            if (action == 'CANCEL' or self._area not in list(context.screen.areas)
                    or self._area.type != 'VIEW_3D'):
                self.cancel(context)
                return {'CANCELLED'}
            if context.area != self._area:
                # A popup can temporarily supply a different context.
                state['request'] = action
                return {'PASS_THROUGH'}
            if targets(context) != state['targets']:
                if not state.get('paused'):
                    state.update(paused=True, valid=False, summary="",
                                 warning="Preview paused. Restore the original selection or cancel.")
                    self._batch = None
                    self._area.header_text_set(state['warning'])
                    self._area.tag_redraw()
                return {'PASS_THROUGH'}
            if state.pop('paused', False):
                state['dirty'] = True
                action = None
            if action == 'APPLY' and not state.get('dirty'):
                return self._confirm(context)
            self._sync(context, from_panel=True)
            return {'PASS_THROUGH'}
        # Let Blender handle the complete UI gesture, including typing, popups,
        # slider drags and Enter in a numeric field. Mouse clicks in the canvas never commit.
        if not in_canvas(self._area, event):
            return {'PASS_THROUGH'}
        if key in {'MIDDLEMOUSE','MOUSEMOVE','INBETWEEN_MOUSEMOVE',
                   'TRACKPADPAN','TRACKPADZOOM'} or event.value != 'PRESS':
            return {'PASS_THROUGH'}
        if (key.startswith('NDOF_') or key.startswith('TRACKPAD') or
                key in {'LEFT_ALT', 'RIGHT_ALT', 'LEFT_CTRL', 'RIGHT_CTRL',
                        'LEFT_SHIFT', 'RIGHT_SHIFT', 'NUMPAD_1', 'NUMPAD_2',
                        'NUMPAD_3', 'NUMPAD_4', 'NUMPAD_5', 'NUMPAD_6',
                        'NUMPAD_7', 'NUMPAD_8', 'NUMPAD_9', 'NUMPAD_PERIOD',
                        'NUMPAD_PLUS', 'NUMPAD_MINUS'}):
            return {'PASS_THROUGH'}
        if event.alt and (key.endswith('MOUSE') or key.startswith('WHEEL')):
            return {'PASS_THROUGH'}
        if key.startswith('WHEEL') and not event.ctrl:
            return {'PASS_THROUGH'}
        if key == 'LEFTMOUSE' and navigation_zone(self._area, event, context.preferences):
            return {'PASS_THROUGH'}
        if key in {'LEFTMOUSE', 'RIGHTMOUSE'}:
            return {'RUNNING_MODAL'}
        if state.get('paused') or targets(context) != state['targets']:
            return {'PASS_THROUGH'}
        if state.get('dirty'):
            self._sync(context, from_panel=True)
            if key in {'RET','NUMPAD_ENTER'}:
                return {'RUNNING_MODAL'}
        if key == 'S' and (event.shift or event.ctrl or event.alt):
            return {'PASS_THROUGH'}
        if key in {'RET','NUMPAD_ENTER'} and not getattr(event, 'is_repeat', False):
            return self._confirm(context)
        self._sync(context, from_panel=True)
        if change_setting(self, key, event.shift):
            self._sync(context)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        stats = [0, 0]
        processed = set()
        warnings = set()
        filled_faces = 0
        changed_meshes = 0
        skipped = []
        editing = context.mode == "EDIT_MESH"
        objects = context.objects_in_mode_unique_data if editing else context.selected_objects
        for obj in objects:
            if obj.type != "MESH":
                continue
            mesh = obj.data
            key = mesh.as_pointer()
            if key in processed:
                continue
            processed.add(key)
            if not mesh.is_editable:
                skipped.append(f"{obj.name}: read-only mesh")
                continue
            try:
                count = fill_mesh(mesh, self.max_sides, editing, self.method,
                                  self.span, self.offset, self.simple, warnings, quad_settings(self), stats,
                                  surface_options(self, context), obj.matrix_world.to_3x3())
            except (RuntimeError, ValueError) as exc:
                skipped.append(f"{obj.name}: {exc}")
                continue
            if count:
                changed_meshes += 1
                filled_faces += count

        skipped.extend(sorted(warnings))
        if skipped:
            self.report({"WARNING"}, "; ".join(skipped))
        if not changed_meshes:
            if not skipped:
                self.report({"INFO"}, "No eligible open boundaries found")
            return {"CANCELLED"}

        context.window_manager.cap_holes_use_selection = True
        clear_history()
        _remember(context)
        if isinstance(self, Operator):
            _history.update(action="UNDO", targets=targets(context),
                            top=self.as_pointer())
        self.report(
            {"INFO"},
            quad_summary(*stats) if self.method == "QUAD" else f"Created {filled_faces} face(s) across {changed_meshes} mesh(es)",
        )
        return {"FINISHED"}


_GRID_MESSAGE = "Geometry does not support Grid Fill method"
_grid_cache = {}


@bpy.app.handlers.persistent
def invalidate_grid(scene=None, depsgraph=None):
    if not (_grid_cache or _previews):
        return
    if depsgraph is None or any(isinstance(x.id, bpy.types.Mesh) or
            (isinstance(x.id, bpy.types.Object) and
             (x.is_updated_geometry or x.is_updated_transform)) for x in depsgraph.updates):
        _grid_cache.clear()
        for state in _previews.values():
            state['dirty'] = True


def _grid_hint(warnings):
    details = sorted(w for w in warnings if not w.startswith("Grid skipped."))
    return "\n".join([_GRID_MESSAGE + ".", *details, "Try another method."])


def grid_status(context):
    """Use the same grid solver as Apply, exclusively on disposable meshes."""
    wm = context.window_manager
    editing = context.mode == 'EDIT_MESH'
    objects = context.objects_in_mode_unique_data if editing else context.selected_objects
    meshes = {o.data.as_pointer():o.data for o in objects
              if o.type == 'MESH' and o.data.is_editable}
    if not meshes:
        return False, "Select a mesh"
    if editing and not any(mesh.total_edge_sel for mesh in meshes.values()):
        return False, "Select a boundary edge"
    settings = (wm.cap_holes_grid_max_sides, wm.cap_holes_span, wm.cap_holes_offset,
                wm.cap_holes_simple, wm.cap_holes_grid_levels)
    curving=(wm.cap_holes_curvature,wm.cap_holes_strength,wm.cap_holes_sample_rings,
             wm.cap_holes_smoothness,wm.cap_holes_invert_curve,wm.cap_holes_use_selection)
    key = (editing, settings, curving, tuple((ptr, len(mesh.edges), len(mesh.polygons),
                                   mesh.total_edge_sel if editing else 0)
                                  for ptr,mesh in meshes.items()), last_action(context))
    if key in _grid_cache:
        return _grid_cache[key]
    limit, span, offset, simple, levels = settings
    warnings = set()
    ok = False
    for mesh in meshes.values():
        bm = bmesh.from_edit_mesh(mesh).copy() if editing else bmesh.new()
        try:
            if not editing:
                bm.from_mesh(mesh)
            if fill_boundaries(bm,limit,editing,'GRID',span,offset,simple,warnings,
                               surface=(levels,0.1,'NONE',False,0,*curving),
                               matrix=next(o.matrix_world.to_3x3() for o in objects if o.data==mesh)):
                ok = True
        except (ValueError,RuntimeError) as exc:
            warnings.add(str(exc))
        finally:
            bm.free()
    msg = "; ".join(sorted(warnings))
    if not ok and 'Intersection' not in msg:
        msg = _grid_hint(warnings)
    _grid_cache.clear()
    _grid_cache[key] = ok, msg
    return ok, msg


def draw_notice(layout, context, title, message, blocked=False):
    from textwrap import wrap
    box = layout.box()
    heading = box.row()
    heading.alert = blocked
    heading.label(text=title, icon='ERROR' if blocked else 'INFO')
    body = box.column(align=True)
    scale = context.preferences.system.ui_scale or 1.0
    width = max(18, int((context.region.width / scale - 60) / 8))
    for paragraph in message.splitlines():
        for line in wrap(paragraph, width):
            body.label(text=line)


def _legend_icons(collection):
    # Draw opaque symbols at icon resolution. Shape also distinguishes face types.
    for name, rgb in (("quad", (0.25, 0.9, 0.42)), ("tri", (1.0, 0.4, 0.12)),
                      ("rim", (0.15, 0.48, 1.0)), ("inner", (0.1, 0.9, 0.78))):
        icon = collection.new(name)
        icon.icon_size = (32, 32)
        pixels = []
        for y in range(32):
            for x in range(32):
                if name == "quad":
                    on = 4 <= x < 28 and 4 <= y < 28
                elif name == "tri":
                    on = 3 <= y < 29 and abs(x - 15.5) <= (29-y)*0.54
                else:
                    on = 2 <= x < 30 and abs(y-15.5) < (4 if name == "rim" else 2)
                pixels.extend((*rgb, 1.0) if on else (0., 0., 0., 0.))
        icon.icon_pixels_float = pixels


def _quad_legend(layout, counts):
    verts, quads, tris = counts
    percent = 100 * quads / max(1, quads + tris)
    col = layout.box().column(align=True)
    col.label(text=f"Selection   +{verts} verts")
    for name, color, label in (
            ("quad", "Green", f"{quads} quads ({percent:.1f}%)"),
            ("tri", "Orange", f"{tris} triangles"),
            ("rim", "Blue", "Original boundary"),
            ("inner", "Turquoise", "New edges")):
        if _brand is not None and name in _brand:
            col.label(text=label, icon_value=_brand[name].icon_id)
        else:
            col.label(text=f"{color} · {label}")


class VIEW3D_PT_cap_holes(Panel):
    bl_label = "Fill Settings"
    bl_idname = "VIEW3D_PT_cap_holes"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Hole Filler"

    @classmethod
    def poll(cls, context):
        return context.mode in {"OBJECT", "EDIT_MESH"}

    def draw(self, context):
        layout = self.layout
        if _brand is not None and "header" in _brand:
            row = layout.row()
            row.alignment = 'CENTER'
            width = context.region.width / max(0.1, context.preferences.system.ui_scale)
            row.template_icon(icon_value=_brand["header"].icon_id,
                              scale=max(2.0, min(6.0, (width-40)/20)))
        wm = context.window_manager
        layout.prop(wm, "cap_holes_method")
        state = next(iter(_previews.values()), None)
        if state is not None and state["area"] != context.area:
            layout.label(text="Preview in another view")
            return
        selection = _has_selection(context)
        if selection:
            layout.prop(wm,"cap_holes_use_selection")
        grid = wm.cap_holes_method == 'GRID' 
        if state is not None:
            allowed, message = state['valid'], state['warning']
        elif grid:
            allowed, message = grid_status(context)
        else:
            allowed, message = True, ""
        if state is None and not bpy.app.background:
            _schedule_preview(context, allowed)
        paused = state is not None and state.get("paused")
        unsupported = grid and not allowed and message.startswith(_GRID_MESSAGE)
        if unsupported or paused:
            if paused:
                draw_notice(layout, context, "Preview paused",
                            "Restore the original selection or cancel.")
            else:
                draw_notice(layout, context, "Grid Fill unavailable",
                            "Try another method.", blocked=True)
            if state is not None:
                layout.operator("wm.hole_filler_preview_action", text="Cancel", icon="X").apply = False
            return
        if message:
            draw_notice(layout, context, "Check settings" if allowed else "No preview",
                        message, blocked=not allowed)
        draw_options(layout, wm, "cap_holes_", show_method=False)
        if state is not None:
            if allowed:
                layout.label(text="Preview active", icon='HIDE_OFF')
                if wm.cap_holes_method == 'QUAD' and state.get('quad_counts'):
                    _quad_legend(layout, state['quad_counts'])
                elif state["summary"]:
                    layout.label(text=state["summary"])
            button = layout.row(align=True)
            button.enabled = allowed and not state.get("dirty")
            button.operator("wm.hole_filler_preview_action", text="Fill Holes", icon="FACESEL").apply = True
            history_row(layout, context, preview=True)
            return
        label = "Fill Holes"
        if not grid and context.mode == "EDIT_MESH" and not selection:
            layout.label(text="Select a boundary edge")
        preview_title = {
            "GRID": "Interactive Grid",
            "QUAD": "Preview Quads",
            "TRI": "Preview Triangles",
            "FILL": "Preview Boundaries",
        }[context.window_manager.cap_holes_method]
        for preview in (True, False):
            row = layout.row()
            row.enabled = allowed
            row.operator_context = 'INVOKE_DEFAULT' if preview else 'EXEC_DEFAULT'
            operator = row.operator("mesh.cap_holes",
                                    text=preview_title if preview else label,
                                    icon="MESH_GRID" if preview else "FACESEL")
            operator.interactive = preview
            read_settings(operator, panel_state(context.window_manager))
        history_row(layout, context)


class CAPHOLES_AddonPreferences(bpy.types.AddonPreferences):
    bl_idname = __package__
    auto_preview: BoolProperty(name="Auto Preview", default=True,
        description="Preview eligible selections when the Hole Filler sidebar is open")
    show_manual: BoolProperty(name="Manual", default=False, options={'SKIP_SAVE'})

    def draw(self, context):
        layout = self.layout
        layout.prop(self, "auto_preview")
        layout.prop(self, "show_manual", emboss=False,
                    icon='TRIA_DOWN' if self.show_manual else 'TRIA_RIGHT')
        if not self.show_manual:
            return
        from textwrap import wrap
        width = max(24, min(88, int(context.region.width /
                                    (8 * (context.preferences.system.ui_scale or 1.0))) - 14))
        sections = [
            ("Getting started", (
                "3D Viewport > N > Hole Filler > Fill Settings.",
                "Object Mode processes eligible openings on selected meshes. Linked copies share edits.",
                "In Edit Mode, deselect all, then select one edge per opening. Hidden rims are skipped.",
                "Auto Preview starts when you open this panel with an eligible selection. Cancel stops it until you change selection or method, or click Preview. Blue lines show the rim.",
            )),
            ("Selection and surface curvature", (
                "Use Selection limits the operation to openings with a selected edge. Turn it off to include all visible holes in Edit Mode.",
                "Surface Curvature fits a sphere or quadratic surface using neighbouring rings. Increase Subdivisions or decrease Max Edge Length for more interior samples.",
                "Strength controls displacement. Smoothness relaxes heights. Invert reverses displacement.",
                "Collision checks cover faces of the same base mesh. The tool reduces curvature or skips unsafe patches. Other objects and modifiers are excluded.",
            )),
            ("Fill methods", (
                "Fill uses Blender beauty triangulation at level 0 (Alt+F). Levels 1–3 add interior samples and use constrained Delaunay. Original rims and letter cutouts stay fixed.",
                "Triangulated uses constrained Delaunay triangulation. Reduce Max Edge Length for denser vertex painting. Min Angle is a target.",
                "Subdivide Boundary inserts vertices on rim edges and adds corners to neighboring faces. For a 20 mm stroke try 5 mm with this enabled.",
                "Quad Fill pairs suitable triangles. Green squares identify quads and orange triangles identify remaining triangles. Both are valid faces. Blue marks the rim and turquoise marks new edges. Counts cover the selection, counting linked meshes once. Lower Shape Angle for squarer quads.",
                "Grid Fill needs a simple even loop. Choose another method in the Method menu if unavailable. Span 0 is automatic. Offset shifts the corners.",
                "Max Sides 0 removes the edge count limit. Subdivisions refine only new faces.",
            )),
            ("Preview controls", (
                "Wheel, middle mouse and Alt + mouse follow Blender navigation settings.",
                "Ctrl + wheel or Up / Down changes density, subdivisions or Grid Span.",
                "Ctrl + Shift + wheel or Shift + Up / Down adjusts fine density, Quad Shape Angle or Grid Offset.",
                "Grid Fill: A resets Span. S toggles Simple Blending. U cycles UV mapping in every mode.",
                "Use Fill Holes or Enter in the viewport to commit. A plain left-click never commits.",
                "Change methods or switch to a screenshot tool without closing Preview. An incompatible method disables Fill Holes until the settings are valid again.",
                "Cancel or Esc discards preview. Redo reopens the discarded preview. After filling, Cancel and Redo use Blender history while the fill is current.",
            )),
            ("New Face UVs", (
                "No Projection leaves UV handling to Blender. Planar fits each patch independently in the unit square without packing.",
                "Extend Adjacent matches a continuous affine UV border or falls back to Planar. Mapping affects new face corners on the active UV layer.",
            )),
        ]
        for heading, paragraphs in sections:
            box = layout.box()
            box.label(text=heading)
            for paragraph in paragraphs:
                col = box.column(align=True)
                for line in wrap(paragraph, width):
                    col.label(text=line)


classes = (CAPHOLES_AddonPreferences, MESH_OT_cap_holes, WM_OT_hole_filler_preview_action,
           WM_OT_cap_holes_history, VIEW3D_PT_cap_holes)
_HISTORY_EVENTS = (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post,
                   bpy.app.handlers.load_pre)


def register():
    global _brand
    for handlers in _HISTORY_EVENTS:
        if clear_history not in handlers:
            handlers.append(clear_history)
    if invalidate_grid not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(invalidate_grid)
    _brand = bpy.utils.previews.new()
    try:
        _brand.load("header", str(Path(__file__).with_name("hole-filler.webp")), 'IMAGE')
    except (OSError, RuntimeError, ValueError):
        bpy.utils.previews.remove(_brand)
        _brand = None
    if _brand is not None:
        _legend_icons(_brand)
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.WindowManager.cap_holes_curvature = BoolProperty(name="Surface Curvature", default=False, description="Estimate the missing surface from adjacent geometry and move only interior vertices")
    bpy.types.WindowManager.cap_holes_strength = FloatProperty(name="Strength", subtype="FACTOR", default=1.0, min=0, max=1)
    bpy.types.WindowManager.cap_holes_sample_rings = IntProperty(name="Sample Rings", default=3, min=1, max=12, description="Adjacent face rings used to estimate curvature")
    bpy.types.WindowManager.cap_holes_smoothness = FloatProperty(name="Smoothness", subtype="FACTOR", default=0.0, min=0, max=1, description="Smooth estimated heights with the rim locked")
    bpy.types.WindowManager.cap_holes_invert_curve = BoolProperty(name="Invert", default=False, description="Reverse the displacement from the original fill")
    bpy.types.WindowManager.cap_holes_use_selection = BoolProperty(name="Use Selection", default=True, options={"SKIP_SAVE"}, description="Limit filling to openings with a selected edge in Edit Mode. Disable to include all visible openings")
    bpy.types.WindowManager.cap_holes_levels = levels_property()
    bpy.types.WindowManager.cap_holes_grid_levels = levels_property()
    bpy.types.WindowManager.cap_holes_spacing = spacing_property()
    bpy.types.WindowManager.cap_holes_split_boundary = split_property()
    bpy.types.WindowManager.cap_holes_min_angle = angle_property()
    bpy.types.WindowManager.cap_holes_uv_mode = uv_property()
    bpy.types.WindowManager.cap_holes_face_angle = face_property()
    bpy.types.WindowManager.cap_holes_shape_angle = shape_property()
    bpy.types.WindowManager.cap_holes_optimize = optimize_property()
    bpy.types.WindowManager.cap_holes_method = method_property()
    bpy.types.WindowManager.cap_holes_span = span_property()
    bpy.types.WindowManager.cap_holes_offset = offset_property()
    bpy.types.WindowManager.cap_holes_simple = simple_property()
    bpy.types.WindowManager.cap_holes_grid_max_sides = IntProperty(
        name="Max Sides", default=0, min=0,
        description="Grid Fill only: skip contours above this edge count (0 = unlimited)",
    )
    bpy.types.WindowManager.cap_holes_max_sides = IntProperty(
        name="Max Sides",
        description="Maximum number of boundary edges per hole (0 = unlimited)",
        default=0,
        min=0,
    )


def unregister():
    global _brand
    if invalidate_grid in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(invalidate_grid)
    for handlers in _HISTORY_EVENTS:
        if clear_history in handlers:
            handlers.remove(clear_history)
    clear_history()
    if _brand is not None:
        bpy.utils.previews.remove(_brand)
        _brand = None
    for state in list(_previews.values()):
        release_preview(state, bpy.context.window_manager)
    _previews.clear()
    for prop in _PANEL_FIELDS:
        delattr(bpy.types.WindowManager, "cap_holes_" + prop)
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
