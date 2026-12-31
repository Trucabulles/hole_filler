# Hole Filler 1.4.2

Fill open mesh boundaries in Blender 4.2 or later. Tested in Blender 4.3.2.
No external dependencies. Copyright © 2026 Cyril Grégoire.

## Quick start

In Blender Preferences, choose Add-ons and use Install from Disk to select
the ZIP. Enable Hole Filler. In the 3D Viewport, press N and open Hole Filler.

- In Object Mode, select one or more meshes and click Fill Holes. This
  processes all eligible openings, including both ends of an open cylinder.
- In Edit Mode, deselect everything and select one boundary edge per opening
  in Edge Select mode. Click Fill Selected to leave other openings alone.

The tool changes the underlying mesh, including linked duplicates.
Use Ctrl+Z to undo. Use F9 immediately after filling to adjust settings.

## Choosing a method

**Fill** closes simple loops and triangulates between nested coplanar loops
to preserve cutouts in extruded letters. New faces use flat shading.
For reliable results, use welded, closed contours without intersections.
Branching contours are skipped.

**Grid Fill** builds quads on a simple loop with an even number of edges.
It also accepts a closed wire circle. Nested loops are skipped.
Span sets the number of quads along one side. Zero balances both dimensions.
On a 32-edge circle, Span 0 gives 8 by 8 and Span 5 gives 5 by 11.
Offset moves the corners along the loop. Simple Blending changes how Blender
interpolates the interior vertices.

**Max Sides** limits the edge count per contour separately for Fill and Grid Fill. Zero removes
the limit. For a group of nested contours, each must meet the limit.

## License

GNU General Public License version 3 or later. See LICENSE for the full text.
The editable Python source is included in __init__.py.

## Interactive Grid

Choose Grid Fill, click Interactive Grid and move the pointer over the viewport.
The turquoise wire preview shows the base mesh in world space before modifiers.
Wheel or Up/Down changes Span. Hold Shift to change Offset. Press S to toggle
Simple Blending, A to restore automatic Span, and use the middle button to orbit.
Click or press Enter to apply. Right-click or press Esc to discard.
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
Orbit to inspect the other side. Left-click or Enter to apply, Esc or
right-click to cancel. The ordinary fill buttons bypass the preview.

Click in the 3D canvas or press Enter to confirm a preview. Clicking the
sidebar cancels the preview and passes the click to the control. After
switching methods, start the desired preview again.
