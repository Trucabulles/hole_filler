# Hole Filler 1.7.1

Fill open mesh boundaries in Blender 4.2 or later. Tested in Blender 4.3.2.
No external dependencies. Copyright © 2026 Cyril Grégoire.

## Updating

Keep only one Hole Filler installation enabled. This package uses the original
cap_holes extension ID. Disable the separate hole_filler build before installing.

## Offline manual

Open Edit > Preferences > Add-ons, expand Hole Filler and click Manual.
Drag the top-right navigation gizmo to orbit while previewing.
Wheel zoom, middle mouse and Alt + mouse navigation follow your keymap.

## Surface Curvature

Enable Surface Curvature in any fill method. It starts disabled. A curved
patch requires interior vertices. For a round opening, try Grid Fill with
a suitable even rim, or Triangulated with Max Edge Length around 1/10 of
the opening diameter. With Fill or Quad Fill increase Subdivisions.
Long interior edges between two locked rim vertices remain straight.

The tool fits a sphere to sufficiently spherical samples or estimates a
quadratic height field from adjacent face rings. It corrects the estimated
heights near the fixed border. The result is an approximation. Overhangs,
sharp creases and missing sculpt detail cannot be inferred reliably.

- Strength scales displacement from the unmodified fill (default 1).
- Sample Rings controls the surrounding neighbourhood (default 3).
- Smoothness relaxes interior heights with the rim fixed (default 0).
- Invert reverses the estimated displacement.

The curvature step moves only new interior vertices. Subdivide Boundary
remains a separate, optional way to add vertices along the original rim.
UV projection still applies only to new faces.

## Selection and safety

In Edit Mode with selected edges, Use Selection starts enabled. One edge
on a rim targets that opening. Disable to process all visible openings
of the edited meshes. With no edges selected, select a rim as before.
Object Mode still processes eligible openings on selected meshes.

Preview and Apply test new triangles against each other and the same
base mesh, including disconnected pieces, previous fills and coplanar
overlaps. Shared corners and edges are allowed. On collision the tool
tries 50%, 25%, 12.5% and finally zero displacement. An unsafe patch is
skipped. Check warnings for reductions and skipped holes. Other objects,
modifiers and the swept volume of a displacement are outside this test.
Near-degenerate geometry and finite precision can affect these checks.
Dense meshes and many holes can slow the preview.

## Quad Fill legend

Green squares mark quads and orange triangles mark remaining triangles.
Orange is a face type, not an error. Blue lines show the original boundary
and turquoise lines show new edges. Counts cover the selection, with each
linked mesh counted once. The percentage is the share of quads by face count.

## Auto Preview

Opening the Hole Filler sidebar starts a temporary preview for eligible
selections. Adjust Method and settings directly. Confirm with Fill Holes
or Enter over the viewport. Esc or Cancel stops preview. To restart,
change selection or method, click Preview or use Redo after cancellation.
Closing the sidebar or switching tabs discards an automatic preview.
Turn off Auto Preview in the add-on preferences for manual operation.

## Quick start

In Blender Preferences, choose Add-ons and use Install from Disk to select
the ZIP. Enable Hole Filler. In the 3D Viewport, press N and open Hole Filler.

- In Object Mode, select one or more meshes and click Fill Holes. This
  processes all eligible openings, including both ends of an open cylinder.
- In Edit Mode, deselect everything and select one boundary edge per opening
  in Edge Select mode. Click Fill Holes to leave other openings alone.

The tool changes the underlying mesh, including linked duplicates.
Use Ctrl+Z to undo. Use F9 immediately after filling to adjust settings.

## Choosing a method

**Fill** uses Blender’s native beauty triangulation (Alt+F) at level 0,
without adding vertices. It triangulates between nested coplanar loops
to preserve cutouts in extruded letters. New faces use flat shading.
For reliable results, use welded, closed contours without intersections.
Branching contours are skipped.

**Triangulated** combines regular sampling for Vertex Paint and adaptive
constrained Delaunay triangulation. It supports closed loose edge loops,
concave contours and coplanar cutouts. On gently warped rims samples are
lifted onto a reference triangulation. Use a simple, non-overlapping
projection. Strongly folded openings and intersecting loops are unsupported.

- Max Edge Length is a target in scene units in the projection plane.
  Smaller values give more vertices. Unapplied scale is included.
- Min Angle (25 degrees by default) guides up to five refinement passes.
  The tool adds interior points and retriangulates instead of repeatedly
  splitting faces around their centroids. Targets are not guaranteed.
- Subdivide Boundary is off by default to preserve existing topology.
  Enable for long edges on thin letters. This inserts vertices along the
  original edges and adds corners to adjacent faces without moving the
  original vertices. Those faces can become n-gons. Boundary UVs are
  interpolated. The tool also adjusts sampling for narrow openings.
- Example: for a 20 mm stroke try 5 mm with Subdivide Boundary enabled.
  With locked edges, triangles along the rim can remain elongated.
- The preview reports unmet targets. Very large jobs are capped at
  100,000 sample sites per opening. Linked instances share one mesh.

**Quad Fill** triangulates the opening and pairs compatible triangles
on the new cap only. It never uses Blender's Tris to Quads operator.
Original boundary edges and vertices are always preserved. At zero subdivisions no new interior
vertices are needed. For a regular grid on an even loop, use Grid Fill.
For an opening with a counter (for example an extruded O), use Quad Fill.

- Face Angle (15 degrees) limits the angle between triangle normals.
- Shape Angle (55 degrees) limits corner deviation from 90 degrees.
  Lower it to favor more rectangular quads. Concave, degenerate and
  very thin pairs (shortest/longest side below 2%) remain triangles.
- Optimize Quads is enabled by default. It maximizes the number of valid
  pairs for the current triangulation. Disable for a faster greedy pass.
  The result is not a global optimization over all possible triangulations.
- Preview Quads shows original rims in blue, new quads in green and
  residual triangles in orange. The percentage is quads / new faces.
  Confirm with Enter or Fill Holes, cancel with Esc or Cancel.

All modes skip groups with hidden rim elements in Edit Mode. The initial coverage
check uses incident coplanar faces. The collision check follows patch generation. Nested rings are treated
as a group, so selecting one rim can affect other rims in that group.

**Grid Fill** builds quads on a simple loop with an even number of edges.
It also accepts a closed wire circle. Nested loops are skipped.
Span sets the number of quads along one side. Zero balances both dimensions.
On a 32-edge circle, Span 0 gives 8 by 8 and Span 5 gives 5 by 11.
Offset moves the corners along the loop. Simple Blending changes how Blender
interpolates the interior vertices.

**Max Sides** limits the edge count per contour separately for Fill and Grid Fill. Zero removes
the limit. For a group of nested contours, each must meet the limit.

## Subdivisions and UVs

Subdivisions (0–3, default 0) acts only on the newly filled patch in
Fill, Quad Fill and Grid Fill. Fill at levels 1–3 distributes interior points
on staggered rows and retriangulates the whole opening with constrained
Delaunay. Higher levels halve the target spacing. Fixed borders and sharp
corners can still cause thin triangles. Quad Fill and Grid Fill split triangles
at their centers and inserts an inner ring on convex quads. N-gons and
concave quads are triangulated first. These three modes never split original rim edges.
Triangulated uses Max Edge Length instead.
Very large refinement estimates are skipped to avoid excessive memory use.

New Face UVs defaults to No Projection (native behavior). Planar projects each new patch
independently into a unit square with uniform scale. Extend fits the UVs
of adjacent faces when all border samples agree with one affine transform.
At seams, missing UVs or inconsistent coordinates it falls back to Planar
and reports a warning. Only new face corners on the active UV layer are
mapped. A layer is created if needed. No UV packing is performed.

Preview before confirming. Press Enter or use Fill Holes to apply,
Esc or Cancel to cancel. F9 edits the last operation after applying.

## License

GNU General Public License version 3 or later. See LICENSE for the full text.
The editable Python source is included in __init__.py.

## Interactive Grid

Choose Grid Fill, click Interactive Grid and move the pointer over the viewport.
The turquoise wire preview shows the base mesh in world space before modifiers.
Ctrl + wheel or Up/Down changes Span. Hold Shift to change Offset. Press S to toggle
Simple Blending, A to restore automatic Span, and use the middle button to orbit.
Choose Fill Holes or press Enter to apply. Use Cancel or press Esc to discard.
Only confirmation writes geometry. F9 edits the applied settings.
The sidebar tracks Span, Offset and Simple Blending live. Confirm to keep edits.
Cancel to restore the starting values. Auto shows the calculated width during
preview if all openings share it, then returns to 0 so future holes adapt.
The regular fill button still
applies immediately. On dense meshes preview updates can take longer because
each adjustment uses a temporary mesh copy.

Settings belong to the current session and remain in place across Undo.
For a 32-edge cylinder, leave Grid Fill Max Sides at 0 and use Span 5
to get 5 by 11 quads per end. Max Sides 5 would exclude both ends.

## Selection after filling

In Edit Mode with Edge Select active, only the original rims of successful
fills remain selected. Other selection modes and Object Mode clear component
selection on changed meshes to avoid selecting connecting edges. Object
selection and viewport wire overlays are unchanged. Preview and cancelled
operations do not change selection.

## Blue boundary preview

Use Preview Boundaries in Fill or Interactive Grid in Grid Fill.
Blue lines identify only the original edges of openings that passed the
fill operation on a temporary mesh. Turquoise lines show new grid edges.
Orbit to inspect the other side. Fill Holes or Enter to apply, Esc or
Cancel to cancel. The ordinary fill buttons bypass the preview.

## Live controls (1.7.1)

Start a preview and edit settings in the sidebar, including Method, UVs,
and Max Sides. Committed field values update the temporary geometry.
Use Fill Holes or Cancel in the panel. A left-click in the viewport
leaves the preview active. With the pointer over the 3D canvas, Enter
or Numpad Enter confirms, Esc or Cancel cancels. Cancel restores
the panel values from the start of the session. If a setting leaves no
eligible contour, correct it in the panel without restarting the preview.

Ctrl + wheel or Up/Down in the 3D canvas:
- Triangulated: up increases density, down decreases it (factor 1.2).
  Hold Shift for finer steps (factor 1.025).
- Fill and Quad Fill: change subdivision level (0–3).
  In Quad Fill, Shift adjusts Shape Angle by one degree.
- Grid Fill: change Span. Shift changes Offset. S toggles Simple
  Blending, A restores automatic Span. Subdivisions are in the sidebar.
- U cycles No Projection, Planar, Extend Adjacent. The overlay displays geometry,
  not a texture preview.

New vertices, triangles, quads and any n-gons are counted across unique
mesh data. The unmodified wheel passes through to Blender. Use one preview at a
time. Switching methods, navigating or using a screenshot tool keeps the
preview open. A plain click in the viewport never commits or cancels.
Changing the object set or mode pauses manual previews and resets automatic ones. Incompatible
settings hide the temporary patch without ending the session. Choose a
compatible method to resume. Closing the host 3D view terminates preview.

## Cancel and Redo

During preview, Cancel discards the temporary patch. Redo reopens the
preview with the discarded settings on the current selection.
After filling, Cancel uses Blender's Undo while the last fill is current.
Redo restores that cancelled fill using Blender history. Buttons are
disabled when their action is unavailable. Use Blender's regular history
for older edits. Undo must be enabled for applied fills.

Grid Fill has its own Subdivisions setting, initially zero. Span and
Offset use the native grid layout. Folded or concave planar cells are rejected.
Invalid grids are discarded. Try a different Offset or use Quad Fill.
Grid Fill checks the selected contours on temporary copies. If none are compatible the settings and fill controls are hidden. Use the Method dropdown to change methods. Mixed selections skip unsupported contours.
