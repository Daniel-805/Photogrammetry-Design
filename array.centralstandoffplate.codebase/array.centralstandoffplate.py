import bpy
import bmesh
import math

# ==============================================================================
# 1. USER PARAMETERS (ALL DIMENSIONS IN MILLIMETERS)
# ==============================================================================

# --- Plate Thickness & Full Standoff Span ---
PLATE_THICKNESS = 2.0               # 2.0 mm thick for both plates
STANDOFF_FULL_HEIGHT = 10.0         # Full 10.0 mm height between plates (Z = 2.0..12.0 mm)

# --- Concentric Double-Wall Standoff Dimensions ---
# Smaller Crossbar Plate Standoff (Middle Ring Wall):
SMALL_STANDOFF_ID = 5.20            # 5.20 mm hollow inner bore on smaller plate's standoff
SMALL_STANDOFF_WALL = 2.00          # 2.00 mm wall thickness on smaller plate's standoff
SMALL_STANDOFF_OD = SMALL_STANDOFF_ID + 2.0 * SMALL_STANDOFF_WALL        # 9.20 mm OD

# Larger Backplate Inner Post + Outer Surrounding Sleeve (Unified Into Backplate):
# 0.00 mm radial clearance = exact line-to-line CAD alignment ("no space");
# increase to 0.05..0.10 mm if compensating for FDM extrusion swell before slicing.
INNER_FIT_RADIAL_CLEARANCE = 0.00   # 0.00 mm -> Ø5.20 mm inner post matches Ø5.20 mm bore
OUTER_FIT_RADIAL_CLEARANCE = 0.00   # 0.00 mm -> Ø9.20 mm outer sleeve ID matches Ø9.20 mm OD
OUTER_SLEEVE_WALL = 2.00            # 2.00 mm wall thickness on backplate's surrounding standoff

BACKPLATE_INNER_POST_DIA = SMALL_STANDOFF_ID - 2.0 * INNER_FIT_RADIAL_CLEARANCE   # 5.20 mm OD
BACKPLATE_OUTER_SLEEVE_ID = SMALL_STANDOFF_OD + 2.0 * OUTER_FIT_RADIAL_CLEARANCE  # 9.20 mm ID
BACKPLATE_OUTER_SLEEVE_OD = BACKPLATE_OUTER_SLEEVE_ID + 2.0 * OUTER_SLEEVE_WALL   # 13.20 mm OD

# --- Top 10 mm Crossbar Plate (Aligned to Central HQ Camera Square Outer Holes) ---
CENTER_BAR_WIDTH_Y = 10.0           # 10.0 mm wide middle crossbar (Y = -5.0..+5.0 mm)
END_BAR_WIDTH_X = 8.0               # 8.0 mm wide perpendicular end bars
END_BAR_LENGTH_Y = 34.0             # 34.0 mm long perpendicular end bars (Y = -17.0..+17.0 mm)
OUTER_HOLE_X = 22.50                # Exact ±22.50 mm X-coordinate from central HQ camera square
OUTER_HOLE_PITCH_Y = 23.00          # Exact ±11.50 mm Y-coordinate from central HQ camera square
OUTER_HOLE_DIA = 2.50               # Exact Ø2.50 mm screw hole diameter
INCLUDE_OUTER_SCREW_HOLES = True

# End bars centered on ±22.50 mm -> |X| = 18.50..26.50 mm (53.0 mm total tip-to-tip span)
CROSS_TOTAL_SPAN_X = 2.0 * (OUTER_HOLE_X + 0.5 * END_BAR_WIDTH_X)   # 53.00 mm

# --- Larger Raspberry Pi Zero 2 WH Backplate (Bottom Plate: Z = 0.0..2.0 mm) ---
BACKPLATE_LENGTH_X = 67.50          # X = -33.75..+33.75 mm
BACKPLATE_WIDTH_Y = 32.50           # Y = -16.25..+16.25 mm
BACKPLATE_CORNER_R = 4.25           # Rounded corner radius matching 3.5 mm hole inset
BACKPLATE_HOLE_PITCH_X = 58.0       # Official Pi Zero 2 WH hole pitch (±29.00 mm)
BACKPLATE_HOLE_PITCH_Y = 23.0       # Official Pi Zero 2 WH hole pitch (±11.50 mm)
BACKPLATE_HOLE_DIA = 3.00           # Ø3.00 mm corner through-holes (1.0 mm corner bosses removed)

# --- 0.5 mm Exterior GPIO Pin Recess on Backplate (-Z Face, Facing Away) ---
ENABLE_PIN_RECESS = True
PIN_RECESS_DEPTH = 0.50             # 0.5 mm deep into outer -Z face (Z = 0.0..0.5 mm)
PIN_RECESS_LENGTH_X = 50.80         # Standard 40-pin (2x20, 2.54 mm pitch) header length
PIN_RECESS_WIDTH_Y = 5.10           # Standard 40-pin (2x20) header width
PIN_RECESS_CENTER_X = 0.0           # Centered along the 67.50 mm long edge
PIN_RECESS_EDGE_INSET = 1.00        # 1.00 mm solid margin from the outer long edge
PIN_RECESS_EDGE_SIDE = "+Y"         # "+Y" or "-Y" long edge of the larger backplate

# --- Viewport & Export Layout Mode ---
#   "ASSEMBLED" -> Nested together (Z = 0..14 mm)
#   "EXPLODED"  -> Vertically separated (+16 mm Z lift on top part) to inspect concentric fit
#   "PRINT_BED" -> Side-by-side flat on Z = 0 (top part flipped roof-down) for support-free printing
DISPLAY_MODE = "ASSEMBLED"
APPLY_BOOLEANS = True
ARC_SEGS = 16
CIRCLE_SEGS = 72
COLLECTION_NAME = "Paired_Crossbar_Unified_Backplate"


# ==============================================================================
# 2. SCENE & 2-MANIFOLD BMESH HELPERS
# ==============================================================================

def setup_millimeter_scene():
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 0.001  # 1 Blender Unit = 1.0 mm
    scene.unit_settings.length_unit = 'MILLIMETERS'

    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                for space in area.spaces:
                    if space.type == 'VIEW_3D':
                        space.clip_start = 0.1
                        space.clip_end = 2000.0


def reset_collection(name):
    if bpy.context.object and bpy.context.object.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')

    if name in bpy.data.collections:
        col = bpy.data.collections[name]
        for sub in list(col.children):
            for obj in list(sub.objects):
                m = obj.data if obj.type == 'MESH' else None
                bpy.data.objects.remove(obj, do_unlink=True)
                if m and m.users == 0:
                    bpy.data.meshes.remove(m)
            bpy.data.collections.remove(sub)
        for obj in list(col.objects):
            m = obj.data if obj.type == 'MESH' else None
            bpy.data.objects.remove(obj, do_unlink=True)
            if m and m.users == 0:
                bpy.data.meshes.remove(m)
        bpy.data.collections.remove(col)

    new_col = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(new_col)
    return new_col


def get_or_create_material(name, rgba, roughness=0.45):
    mat = bpy.data.materials.get(name)
    if mat is None:
        mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    mat.diffuse_color = rgba
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        if "Base Color" in bsdf.inputs:
            bsdf.inputs["Base Color"].default_value = rgba
        if "Roughness" in bsdf.inputs:
            bsdf.inputs["Roughness"].default_value = roughness
    return mat


def rounded_rect_pts_2d(length_x, width_y, corner_r, arc_segs=ARC_SEGS):
    hx = 0.5 * length_x
    hy = 0.5 * width_y
    r = max(0.0, min(corner_r, hx - 0.01, hy - 0.01))
    if r <= 1e-5:
        return [(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]

    corners = [
        ( hx - r,  hy - r, 0.0,               0.5 * math.pi),
        (-hx + r,  hy - r, 0.5 * math.pi,     math.pi),
        (-hx + r, -hy + r, math.pi,           1.5 * math.pi),
        ( hx - r, -hy + r, 1.5 * math.pi,     2.0 * math.pi),
    ]
    pts = []
    for cx, cy, a0, a1 in corners:
        for i in range(arc_segs + 1):
            ang = a0 + (a1 - a0) * (i / arc_segs)
            px = cx + r * math.cos(ang)
            py = cy + r * math.sin(ang)
            if not pts or (abs(px - pts[-1][0]) > 1e-6 or abs(py - pts[-1][1]) > 1e-6):
                pts.append((px, py))
    if len(pts) > 1 and abs(pts[0][0] - pts[-1][0]) < 1e-6 and abs(pts[0][1] - pts[-1][1]) < 1e-6:
        pts.pop()
    return pts


def rect_pts_2d(x0, x1, y0, y1):
    return [(x1, y1), (x0, y1), (x0, y0), (x1, y0)]


def circle_pts_2d(cx, cy, radius, segs=CIRCLE_SEGS):
    return [
        (
            cx + radius * math.cos(2.0 * math.pi * i / segs),
            cy + radius * math.sin(2.0 * math.pi * i / segs),
        )
        for i in range(segs)
    ]


def create_prism_object(name, pts_2d, z_bottom, height, collection):
    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()

    bot_verts = [bm.verts.new((x, y, z_bottom)) for (x, y) in pts_2d]
    top_verts = [bm.verts.new((x, y, z_bottom + height)) for (x, y) in pts_2d]
    n = len(pts_2d)

    bm.faces.new(list(reversed(bot_verts)))
    bm.faces.new(top_verts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([bot_verts[i], bot_verts[j], top_verts[j], top_verts[i]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def create_hollow_tube_object(name, cx, cy, inner_dia, outer_dia, z_bottom, height, collection, segs=CIRCLE_SEGS):
    """Build a closed 2-manifold hollow cylindrical tube directly in bmesh."""
    r_in = 0.5 * inner_dia
    r_out = 0.5 * outer_dia
    if r_in <= 0.0 or r_out <= r_in:
        raise ValueError("Invalid inner/outer diameters for hollow tube.")

    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()

    in_bot, in_top, out_bot, out_top = [], [], [], []
    for i in range(segs):
        ang = 2.0 * math.pi * i / segs
        ca, sa = math.cos(ang), math.sin(ang)
        in_bot.append(bm.verts.new((cx + r_in * ca, cy + r_in * sa, z_bottom)))
        in_top.append(bm.verts.new((cx + r_in * ca, cy + r_in * sa, z_bottom + height)))
        out_bot.append(bm.verts.new((cx + r_out * ca, cy + r_out * sa, z_bottom)))
        out_top.append(bm.verts.new((cx + r_out * ca, cy + r_out * sa, z_bottom + height)))

    for i in range(segs):
        j = (i + 1) % segs
        # Outer wall (outward normal)
        bm.faces.new([out_bot[i], out_bot[j], out_top[j], out_top[i]])
        # Inner wall (inward normal toward bore center)
        bm.faces.new([in_bot[j], in_bot[i], in_top[i], in_top[j]])
        # Top annular cap (+Z normal)
        bm.faces.new([in_top[i], out_top[i], out_top[j], in_top[j]])
        # Bottom annular cap (-Z normal)
        bm.faces.new([out_bot[i], in_bot[i], in_bot[j], out_bot[j]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def set_exact_boolean(mod):
    if hasattr(mod, "solver"):
        solvers = {item.identifier for item in mod.bl_rna.properties["solver"].enum_items}
        if "EXACT" in solvers:
            mod.solver = "EXACT"
    if hasattr(mod, "use_self"):
        mod.use_self = True


def bake_booleans(target_obj, union_col, diff_col, baked_mesh_name):
    if union_col is not None and len(union_col.objects) > 0:
        mod_u = target_obj.modifiers.new(name="Boolean_Union", type='BOOLEAN')
        mod_u.operation = 'UNION'
        mod_u.operand_type = 'COLLECTION'
        mod_u.collection = union_col
        set_exact_boolean(mod_u)

    if diff_col is not None and len(diff_col.objects) > 0:
        mod_d = target_obj.modifiers.new(name="Boolean_Difference", type='BOOLEAN')
        mod_d.operation = 'DIFFERENCE'
        mod_d.operand_type = 'COLLECTION'
        mod_d.collection = diff_col
        set_exact_boolean(mod_d)

    if not APPLY_BOOLEANS:
        return 0

    bpy.context.view_layer.update()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = target_obj.evaluated_get(depsgraph)
    baked_mesh = bpy.data.meshes.new_from_object(eval_obj)
    baked_mesh.name = baked_mesh_name

    bm = bmesh.new()
    bm.from_mesh(baked_mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-5)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    non_manifold = sum(1 for e in bm.edges if not e.is_manifold)
    bm.to_mesh(baked_mesh)
    bm.free()
    baked_mesh.update()

    old_mesh = target_obj.data
    target_obj.modifiers.clear()
    target_obj.data = baked_mesh
    if old_mesh and old_mesh.users == 0:
        bpy.data.meshes.remove(old_mesh)

    return non_manifold


def cleanup_collection(col):
    if col is None:
        return
    for obj in list(col.objects):
        m = obj.data if obj.type == 'MESH' else None
        bpy.data.objects.remove(obj, do_unlink=True)
        if m and m.users == 0:
            bpy.data.meshes.remove(m)
    bpy.data.collections.remove(col)


# ==============================================================================
# 3. MAIN BUILDER
# ==============================================================================

def build_unified_backplate_standoff_assembly():
    setup_millimeter_scene()

    root_col = reset_collection(COLLECTION_NAME)
    bp_pos_col = bpy.data.collections.new("_Temp_BP_Union")
    bp_neg_col = bpy.data.collections.new("_Temp_BP_Cutters")
    top_pos_col = bpy.data.collections.new("_Temp_Top_Union")
    top_neg_col = bpy.data.collections.new("_Temp_Top_Cutters")
    for c in (bp_pos_col, bp_neg_col, top_pos_col, top_neg_col):
        root_col.children.link(c)

    bp_mat = get_or_create_material(
        "Backplate_UnifiedStandoff_PLA_CF", (0.16, 0.19, 0.23, 1.0), roughness=0.45
    )
    top_mat = get_or_create_material(
        "Crossbar_UnifiedSleeve_PLA_CF", (0.24, 0.28, 0.34, 1.0), roughness=0.45
    )

    z_bot_plate_0 = 0.0
    z_bot_plate_1 = PLATE_THICKNESS                                      # 2.0 mm
    z_top_plate_0 = PLATE_THICKNESS + STANDOFF_FULL_HEIGHT               # 12.0 mm
    z_top_plate_1 = z_top_plate_0 + PLATE_THICKNESS                      # 14.0 mm

    if BACKPLATE_INNER_POST_DIA <= 0.0 or BACKPLATE_OUTER_SLEEVE_ID <= SMALL_STANDOFF_ID:
        raise ValueError("Invalid concentric standoff clearances/wall thicknesses.")

    # --------------------------------------------------------------------------
    # PART 1: Single Unified Backplate + Inner Post (Ø5.20) + Outer Sleeve (Ø9.20/Ø13.20)
    # --------------------------------------------------------------------------
    bp_pts = rounded_rect_pts_2d(BACKPLATE_LENGTH_X, BACKPLATE_WIDTH_Y, BACKPLATE_CORNER_R)
    backplate_obj = create_prism_object(
        "Part1_Backplate_With_ConcentricStandoff",
        bp_pts,
        z_bot_plate_0,
        PLATE_THICKNESS,
        root_col,
    )

    # 1a) Central Solid Inner Post (Ø5.20 mm OD, Z = 1.5..12.0 mm, embedded 0.5 mm into backplate)
    inner_post_pts = circle_pts_2d(0.0, 0.0, 0.5 * BACKPLATE_INNER_POST_DIA)
    create_prism_object(
        "BP_Inner_Solid_Post",
        inner_post_pts,
        z_bot_plate_1 - 0.5,
        STANDOFF_FULL_HEIGHT + 0.5,
        bp_pos_col,
    )

    # 1b) Coaxial Closed Outer Sleeve Tube (Ø9.20 mm ID / Ø13.20 mm OD, Z = 1.5..12.0 mm)
    create_hollow_tube_object(
        "BP_Outer_Surrounding_Sleeve",
        0.0,
        0.0,
        BACKPLATE_OUTER_SLEEVE_ID,
        BACKPLATE_OUTER_SLEEVE_OD,
        z_bot_plate_1 - 0.5,
        STANDOFF_FULL_HEIGHT + 0.5,
        bp_pos_col,
    )

    # 4x Ø3.00 mm Corner Through-Holes at (±29.00, ±11.50) mm (Corner bosses removed)
    bp_hx = 0.5 * BACKPLATE_HOLE_PITCH_X  # 29.00 mm
    bp_hy = 0.5 * BACKPLATE_HOLE_PITCH_Y  # 11.50 mm
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            pts = circle_pts_2d(sx * bp_hx, sy * bp_hy, 0.5 * BACKPLATE_HOLE_DIA)
            create_prism_object(
                f"Cut_BP_Hole_{int(sx)}_{int(sy)}",
                pts,
                z_bot_plate_0 - 1.0,
                PLATE_THICKNESS + 2.0,
                bp_neg_col,
            )

    # 0.5 mm Exterior GPIO Pin Recess on One Long Edge (-Z Face, Facing Away)
    recess_summary = "Disabled"
    if ENABLE_PIN_RECESS and PIN_RECESS_DEPTH > 0.0:
        half_bp_y = 0.5 * BACKPLATE_WIDTH_Y  # 16.25 mm
        half_rec_x = 0.5 * PIN_RECESS_LENGTH_X
        if PIN_RECESS_EDGE_SIDE.strip().upper() == "-Y":
            ry0 = -half_bp_y + PIN_RECESS_EDGE_INSET
            ry1 = ry0 + PIN_RECESS_WIDTH_Y
        else:  # "+Y"
            ry1 = half_bp_y - PIN_RECESS_EDGE_INSET
            ry0 = ry1 - PIN_RECESS_WIDTH_Y

        rx0 = PIN_RECESS_CENTER_X - half_rec_x
        rx1 = PIN_RECESS_CENTER_X + half_rec_x
        rec_pts = rect_pts_2d(rx0, rx1, ry0, ry1)
        create_prism_object(
            "Cut_Exterior_GPIO_Pin_Recess",
            rec_pts,
            z_bot_plate_0 - 0.5,
            PIN_RECESS_DEPTH + 0.5,
            bp_neg_col,
        )
        recess_summary = (
            f"{PIN_RECESS_LENGTH_X:.1f}x{PIN_RECESS_WIDTH_Y:.1f}x{PIN_RECESS_DEPTH:.2f} mm "
            f"on {PIN_RECESS_EDGE_SIDE} exterior (-Z) edge"
        )

    # --------------------------------------------------------------------------
    # PART 2: Single Unified Crossbar Plate + Hollow Standoff (Ø5.20 ID / Ø9.20 OD)
    # --------------------------------------------------------------------------
    half_span_x = 0.5 * CROSS_TOTAL_SPAN_X              # 26.50 mm
    inner_end_x = half_span_x - END_BAR_WIDTH_X         # 18.50 mm (8.0 mm end bars: |X| = 18.5..26.5 mm)
    half_end_y = 0.5 * END_BAR_LENGTH_Y                 # 17.00 mm (34.0 mm perpendicular ends)
    half_mid_y = 0.5 * CENTER_BAR_WIDTH_Y               # 5.00 mm  (10.0 mm wide middle crossbar)

    crossbar_pts = [
        ( half_span_x, -half_end_y),
        ( half_span_x,  half_end_y),
        ( inner_end_x,  half_end_y),
        ( inner_end_x,  half_mid_y),
        (-inner_end_x,  half_mid_y),
        (-inner_end_x,  half_end_y),
        (-half_span_x,  half_end_y),
        (-half_span_x, -half_end_y),
        (-inner_end_x, -half_end_y),
        (-inner_end_x, -half_mid_y),
        ( inner_end_x, -half_mid_y),
        ( inner_end_x, -half_end_y),
    ]

    crossbar_obj = create_prism_object(
        "Part2_Crossbar_With_HollowStandoff",
        crossbar_pts,
        z_top_plate_0,
        PLATE_THICKNESS,
        root_col,
    )

    # Closed Hollow Standoff Tube on Smaller Plate (Ø5.20 mm ID / Ø9.20 mm OD, Z = 2.0..12.5 mm)
    small_st_z0 = z_top_plate_0 - STANDOFF_FULL_HEIGHT  # 2.0 mm
    create_hollow_tube_object(
        "Small_Plate_Hollow_Standoff",
        0.0,
        0.0,
        SMALL_STANDOFF_ID,
        SMALL_STANDOFF_OD,
        small_st_z0,
        STANDOFF_FULL_HEIGHT + 0.5,     # Embedded 0.5 mm into top crossbar plate
        top_pos_col,
    )

    # 4x Outer-Most Screw Holes at Exact (±22.50, ±11.50) mm (Matching Central HQ Square)
    outer_hole_coords = []
    if INCLUDE_OUTER_SCREW_HOLES:
        hy_outer = 0.5 * OUTER_HOLE_PITCH_Y  # 11.50 mm
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                outer_hole_coords.append((sx * OUTER_HOLE_X, sy * hy_outer))

        for idx, (hx, hy) in enumerate(outer_hole_coords, start=1):
            pts = circle_pts_2d(hx, hy, 0.5 * OUTER_HOLE_DIA)
            create_prism_object(
                f"Cut_Outer_CrossBar_Hole_{idx}",
                pts,
                z_top_plate_0 - 1.0,
                PLATE_THICKNESS + 2.0,
                top_neg_col,
            )

    # --------------------------------------------------------------------------
    # C. Bake Both Unified Solids & Apply Display Layout
    # --------------------------------------------------------------------------
    nm_bp = bake_booleans(
        backplate_obj, bp_pos_col, bp_neg_col, "Part1_Backplate_ConcentricStandoff_Mesh"
    )
    nm_top = bake_booleans(
        crossbar_obj, top_pos_col, top_neg_col, "Part2_Crossbar_HollowStandoff_Mesh"
    )

    if APPLY_BOOLEANS:
        for c in (bp_pos_col, bp_neg_col, top_pos_col, top_neg_col):
            cleanup_collection(c)

    backplate_obj.data.materials.append(bp_mat)
    crossbar_obj.data.materials.append(top_mat)

    mode = DISPLAY_MODE.strip().upper()
    if mode == "EXPLODED":
        backplate_obj.location = (0.0, 0.0, 0.0)
        crossbar_obj.location = (0.0, 0.0, 16.0)
    elif mode == "PRINT_BED":
        backplate_obj.location = (-40.0, 0.0, 0.0)
        backplate_obj.rotation_euler = (0.0, 0.0, 0.0)
        crossbar_obj.location = (35.0, 0.0, z_top_plate_1)
        crossbar_obj.rotation_euler = (math.pi, 0.0, 0.0)
    else:  # "ASSEMBLED"
        backplate_obj.location = (0.0, 0.0, 0.0)
        crossbar_obj.location = (0.0, 0.0, 0.0)

    for obj in bpy.context.selected_objects:
        obj.select_set(False)
    for obj in (backplate_obj, crossbar_obj):
        obj.select_set(True)
    bpy.context.view_layer.objects.active = crossbar_obj

    print(
        f"[Unified Backplate + Concentric Standoff ({mode})] "
        f"Part 1: '{backplate_obj.name}' (Inner Post Ø{BACKPLATE_INNER_POST_DIA:.2f} mm + "
        f"Outer Sleeve ID=Ø{BACKPLATE_OUTER_SLEEVE_ID:.2f} mm / OD=Ø{BACKPLATE_OUTER_SLEEVE_OD:.2f} mm) | "
        f"Part 2: '{crossbar_obj.name}' (Hollow Standoff ID=Ø{SMALL_STANDOFF_ID:.2f} mm / OD=Ø{SMALL_STANDOFF_OD:.2f} mm, "
        f"Holes @ {outer_hole_coords}) | Pin Recess: {recess_summary} | "
        f"Non-manifold edges (Part1/Part2): {nm_bp}/{nm_top}"
    )


if __name__ == "__main__":
    build_unified_backplate_standoff_assembly()