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
import bmesh
from bpy.props import IntProperty, EnumProperty, BoolProperty
from bpy.types import Operator, Panel


from mathutils.geometry import normal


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
    if any(abs((p - pts[0]).dot(axis)) > tol for p in inner[1]):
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


def grid_patch(bm, ring, span, offset, simple, warnings):
    edges, _, axis, _, planar = ring
    n = len(edges)
    if n < 4 or n % 2:
        warnings.add("Grid Fill needs an even loop of at least four edges")
        return []
    width = span or max(1, (n + 2) // 4)
    if width >= n // 2:
        warnings.add(f"Span must be below {n // 2} for {n} edges")
        return []
    wire = edges[0].is_wire
    if not wire and planar and all(
            abs(e.link_faces[0].normal.dot(axis)) > .99999 for e in edges):
        # Avoid capping a flat disk again. Allow holes in a planar sheet.
        if all(e.link_faces[0].normal.dot(axis) < 0 for e in edges):
            return []
    offset %= n
    loop = edges[offset:] + edges[:offset]
    # Blender infers the other two sides from the connecting boundary paths.
    rails = loop[:width] + loop[n//2:n//2+width]
    faces = bmesh.ops.grid_fill(bm, edges=rails, use_smooth=False,
                                use_interp_simple=simple)["faces"]
    if not faces:
        warnings.add("Blender could not grid this contour")
        return []
    if wire:
        for f in faces:
            f.normal_update()
        if sum(f.normal.dot(axis) for f in faces) < 0:
            for f in faces:
                f.normal_flip()
    return faces


def fill_boundaries(bm, max_sides, selected_only, method, span, offset, simple, warnings, patches=None):
    bm.edges.index_update()
    rings = list(boundary_rings([e for e in bm.edges if e.is_boundary]))
    if method == "GRID":
        rings.extend(boundary_rings([e for e in bm.edges if e.is_wire]))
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
        if selected_only and not any(e.select for e in edges):
            continue
        if max_sides and any(len(r[0]) > max_sides for r in group):
            warnings.add(f"Max Sides = {max_sides} excluded larger contours. Set it to 0 for no limit")
            continue
        if method == "GRID":
            if len(group) != 1:
                warnings.add("Nested contours skipped. Use Fill to keep cutouts")
                continue
            faces = grid_patch(bm, ring, span, offset, simple, warnings)
            if faces and patches is not None:
                width = span or (len(edges) + 2) // 4
                patches.append((width, len(edges) // 2 - width, faces, edges))
        elif len(group) == 1:
            faces = bmesh.ops.holes_fill(bm, edges=edges, sides=max_sides)["faces"]
        else:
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
        for f in faces:
            f.smooth = False
        if faces and patches is not None and method == "FILL":
            patches.append((0, 0, [], edges))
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


def fill_mesh(mesh, max_sides, selected_only=False, method="FILL", span=0, offset=0, simple=False, warnings=None):
    options = (method, span, offset, simple, warnings if warnings is not None else set())
    if selected_only:
        bm = bmesh.from_edit_mesh(mesh)
        count = fill_boundaries(bm, max_sides, True, *options)
        if count:
            bmesh.update_edit_mesh(mesh, loop_triangles=True, destructive=True)
        return count
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        count = fill_boundaries(bm, max_sides, False, *options)
        if count:
            bm.to_mesh(mesh)
            mesh.update()
        return count
    finally:
        bm.free()


def grid_preview(context, max_sides, span, offset, simple, method="GRID", outlines=None):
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
            patches = []
            fill_boundaries(bm, max_sides, editing, method, span, offset, simple,
                            warnings, patches)
            matrix = obj.matrix_world
            for width, height, faces, rim in patches:
                if width:
                    dimensions.append((width, height))
                interior = {e for face in faces for e in face.edges}
                if outlines is not None:
                    interior.difference_update(rim)
                    for edge in rim:
                        outlines.extend(tuple(matrix @ v.co) for v in edge.verts)
                for edge in interior:
                    lines.extend(tuple(matrix @ v.co) for v in edge.verts)
        finally:
            bm.free()
    return lines, dimensions, warnings


def method_property():
    return EnumProperty(name="Method", items=[
        ("FILL", "Fill", "Fill boundaries while preserving planar cutouts"),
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


def draw_options(layout, data, prefix=""):
    layout.prop(data, prefix + "method", expand=True)
    grid = getattr(data, prefix + "method") == "GRID"
    limit = prefix + ("grid_max_sides" if prefix and grid else "max_sides")
    layout.prop(data, limit, text="Max Sides (0 = All)")
    value = getattr(data, limit)
    if grid and value and value < 2 * (max(1, getattr(data, prefix + "span")) + 1):
        row = layout.row()
        row.alert = True
        row.label(text="Max Sides too low for Span", icon="ERROR")
    if getattr(data, prefix + "method") == "GRID":
        layout.prop(data, prefix + "span")
        layout.prop(data, prefix + "offset")
        layout.prop(data, prefix + "simple")


def sync_grid_panel(op, context):
    if op.method != "GRID":
        return
    wm = context.window_manager
    if getattr(op, "_initial_grid", None) is None:
        op._initial_grid = (wm.cap_holes_span, wm.cap_holes_offset, wm.cap_holes_simple)
    widths = {width for width, height in op._dims}
    # Display the resolved width during Auto only when it is unambiguous.
    wm.cap_holes_span = op.span or (next(iter(widths)) if len(widths) == 1 else 0)
    wm.cap_holes_offset = op.offset
    wm.cap_holes_simple = op.simple
    op._area.tag_redraw()


def end_grid_sync(op, context, applied=False):
    initial = getattr(op, "_initial_grid", None)
    if initial is None:
        return
    values = (op.span, op.offset, op.simple) if applied else initial
    wm = context.window_manager
    wm.cap_holes_span, wm.cap_holes_offset, wm.cap_holes_simple = values
    op._initial_grid = None
    op._area.tag_redraw()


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


class MESH_OT_cap_holes(Operator):
    """Fill open boundaries on selected meshes or only marked openings in Edit Mode"""

    bl_idname = "mesh.cap_holes"
    bl_label = "Hole Filler"
    bl_options = {"REGISTER", "UNDO"}

    method: method_property()
    span: span_property()
    offset: offset_property()
    simple: simple_property()

    def draw(self, context):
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

    interactive: BoolProperty(default=False, options={'HIDDEN', 'SKIP_SAVE'})

    def _refresh(self, context):
        outlines = []
        lines, dimensions, warnings = grid_preview(
            context, self.max_sides, self.span, self.offset, self.simple, self.method, outlines)
        self._batch = None
        self._dims = dimensions
        if not outlines:
            self.report({'WARNING'}, "; ".join(sorted(warnings)) or "No eligible boundary")
            return False
        import gpu
        from gpu_extras.batch import batch_for_shader
        self._shader = gpu.shader.from_builtin("POLYLINE_UNIFORM_COLOR")
        self._batch = batch_for_shader(self._shader, 'LINES', {"pos": outlines})
        self._inside = batch_for_shader(self._shader, 'LINES', {"pos": lines}) if lines else None
        if self.method == 'FILL':
            self._area.header_text_set(
                f"Fill   |   {len(outlines)//2} boundary edges   Enter/Viewport click: Apply   Esc/RMB: Cancel")
            self._area.tag_redraw()
            return True
        sizes = sorted(set(dimensions))
        size = " / ".join(f"{w} x {h}" for w, h in sizes[:3])
        if len(sizes) > 3:
            size += " ..."
        mode = "Simple" if self.simple else "Blend"
        self._area.header_text_set(
            f"Grid Fill   {size}   |   Wheel: Span {self.span or 'Auto'}   "
            f"Shift+Wheel: Offset {self.offset}   S: {mode}   "
            "A: Auto   Enter/Viewport click: Apply   Esc/RMB: Cancel")
        self._area.tag_redraw()
        return True

    def _draw(self):
        if bpy.context.area != self._area or self._batch is None:
            return
        import gpu
        old_depth = gpu.state.depth_test_get()
        try:
            gpu.state.depth_test_set('LESS_EQUAL')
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

    def invoke(self, context, event):
        if not self.interactive:
            return self.execute(context)
        self._area = context.area
        self._handle = None
        if not self._area or self._area.type != 'VIEW_3D':
            return {'CANCELLED'}
        try:
            if not self._refresh(context):
                return {'CANCELLED'}
            sync_grid_panel(self, context)
            self._handle = bpy.types.SpaceView3D.draw_handler_add(
                self._draw, (), 'WINDOW', 'POST_VIEW')
            context.window_manager.modal_handler_add(self)
            return {'RUNNING_MODAL'}
        except Exception:
            self.cancel(context)
            raise

    def cancel(self, context):
        end_grid_sync(self, context)
        if getattr(self, "_handle", None) is not None:
            bpy.types.SpaceView3D.draw_handler_remove(self._handle, 'WINDOW')
            self._handle = None
        if getattr(self, "_area", None):
            self._area.header_text_set(None)
            self._area.tag_redraw()
        self._batch = None

    def modal(self, context, event):
        key = event.type
        # A sidebar click belongs to Blender. End the preview before the
        # widget receives the same press, without executing the fill.
        if key in {'LEFTMOUSE', 'RIGHTMOUSE'} and event.value == 'PRESS':
            if not in_canvas(self._area, event):
                self.cancel(context)
                return {'CANCELLED', 'PASS_THROUGH'}
        if key in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'}:
            self.cancel(context)
            return {'CANCELLED'}
        if key in {'MIDDLEMOUSE', 'MOUSEMOVE', 'INBETWEEN_MOUSEMOVE',
                   'TRACKPADPAN', 'TRACKPADZOOM'}:
            return {'PASS_THROUGH'}
        if event.value != 'PRESS':
            return {'RUNNING_MODAL'}
        if key in {'RET', 'NUMPAD_ENTER', 'LEFTMOUSE'}:
            self.interactive = False
            try:
                result = self.execute(context)
                end_grid_sync(self, context, 'FINISHED' in result)
                return result
            finally:
                self.cancel(context)
        if self.method == 'FILL':
            return {'PASS_THROUGH'} if key in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'} else {'RUNNING_MODAL'}
        if key in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE', 'UP_ARROW', 'DOWN_ARROW'}:
            if event.ctrl or (key.startswith('WHEEL') and not in_canvas(self._area, event)):
                return {'PASS_THROUGH'}
            step = 1 if key in {'WHEELUPMOUSE', 'UP_ARROW'} else -1
            if event.shift:
                self.offset += step
            else:
                start = self.span or min(w for w, h in self._dims)
                limit = min(w + h - 1 for w, h in self._dims)
                self.span = max(1, min(limit, start + step))
        elif key == 'S':
            self.simple = not self.simple
        elif key == 'A':
            self.span = 0
        else:
            return {'RUNNING_MODAL'}
        try:
            if self._refresh(context):
                sync_grid_panel(self, context)
                return {'RUNNING_MODAL'}
        except Exception:
            self.cancel(context)
            raise
        self.cancel(context)
        return {'CANCELLED'}

    def execute(self, context):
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
                                  self.span, self.offset, self.simple, warnings)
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

        self.report(
            {"INFO"},
            f"Created {filled_faces} face(s) across {changed_meshes} mesh(es)",
        )
        return {"FINISHED"}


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
        draw_options(layout, context.window_manager, "cap_holes_")
        label = "Fill Holes"
        if context.mode == "EDIT_MESH":
            layout.label(text="Select a boundary edge")
            label = "Fill Selected"
        grid = context.window_manager.cap_holes_method == 'GRID'
        preview_title = "Interactive Grid" if grid else "Preview Boundaries"
        for preview in (True, False):
            row = layout.row()
            row.operator_context = 'INVOKE_DEFAULT' if preview else 'EXEC_DEFAULT'
            operator = row.operator("mesh.cap_holes",
                                    text=preview_title if preview else label,
                                    icon="MESH_GRID" if preview else "FACESEL")
            operator.interactive = preview
            for prop in ("method", "max_sides", "span", "offset", "simple"):
                key = "grid_max_sides" if grid and prop == "max_sides" else prop
                setattr(operator, prop, getattr(context.window_manager, "cap_holes_" + key))



classes = (MESH_OT_cap_holes, VIEW3D_PT_cap_holes)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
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
    for prop in ("grid_max_sides", "method", "max_sides", "span", "offset", "simple"):
        delattr(bpy.types.WindowManager, "cap_holes_" + prop)
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
