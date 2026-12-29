import bpy
import bmesh
import math
from mathutils import Euler, Matrix, Vector

# ==============================================================================
# COMBINED RASPBERRY PI CAMERA ARRAY + CENTRAL STANDOFF PLATE + 5x PI ZERO 2 WH
# ENCLOSURES (BLENDER 3.x / 4.x / 5.x, bpy + bmesh, ALL UNITS IN MILLIMETERS)
# ==============================================================================
# Uses the exact 13-part modular array geometry from the reference script:
#   - 1x FaceScan_Center_HQ_Hub
#   - 4x *_ParallelArm
#   - 4x *_DiagonalArm
#   - 4x *_Cam3Holder
# Combined with:
#   - Rear Central Standoff Plate (HQ Camera <-> Central Pi Zero 2 WH Enclosure)
#   - 5x Single-Piece Surface-Mount Pi Zero 2 WH Enclosures (4 arm + 1 center)
# ==============================================================================

# ==============================================================================
# 1. USER PARAMETERS (ALL DIMENSIONS IN MILLIMETERS)
# ==============================================================================
DISPLAY_MODE = "ASSEMBLED"   # "ASSEMBLED" or "EXPLODED"
EXPLODE_OFFSET_MM = 15.0
APPLY_BOOLEANS = True
SHOW_GHOST_PCBS = False
CIRCLE_SEGS = 48
ARC_SEGS = 12

ROOT_COLLECTION = "Combined_RPi_Camera_Array_With_Enclosures"

# --- A. 13-Part Camera Array Parameters (Exact Reference Script) ---
TARGET_WORKING_DISTANCE = 600.0
CAMERA_SPACING_X = 160.0     # ±160.0 mm Left/Right Cam3 center-to-center from HQ (320 mm baseline)
CAMERA_SPACING_Y = 125.0     # ±125.0 mm Top/Bottom Cam3 center-to-center from HQ (250 mm baseline)
CAM3_YAW_DEG_X = 15.0        # 15.0 deg inward yaw on Left/Right Cam3 (30 deg total convergence)
CAM3_PITCH_DEG_Y = 12.0      # 12.0 deg inward pitch on Top/Bottom Cam3 (24 deg total convergence)
CAM3_ARC_Z_X = -22.0         # -22.0 mm forward (-Z) arc offset on Left/Right Cam3 pads
CAM3_ARC_Z_Y = -13.0         # -13.0 mm forward (-Z) arc offset on Top/Bottom Cam3 pads
KNEE_RUN_X = 20.0            # Horizontal run of diagonal section on ±X arms
KNEE_RUN_Y = 14.0            # Vertical run of diagonal section on ±Y arms

CAMERA_STANDOFF_H = 3.0
CAMERA_STANDOFF_WALL = 2.0

CAM3_W = 25.0
CAM3_H = 24.0
CAM3_PAD_OUTER_W = 36.0
CAM3_PAD_OUTER_H = 36.0
CAM3_CORNER_R = 2.0
CAM3_TOP_EDGE_INSET = 2.0
CAM3_SIDE_INSET = 2.0
CAM3_BOTTOM_REF = "FROM_TOP"
CAM3_BOTTOM_FROM_TOP = 14.5
CAM3_BOTTOM_FROM_BOTTOM = 9.5
CAM3_SCREW_CW_DEG = 90
MIRROR_LEFT_CAM3_FFC_INWARD = False
CAM3_ROTATE_PAD_WITH_SCREWS = True

CAM3_M2_NOMINAL_DIA = 2.5
CAM3_SCREW_RADIAL_CLEARANCE = 0.00
CAM3_STANDOFF_H = CAMERA_STANDOFF_H
CAM3_SCREW_ID = CAM3_M2_NOMINAL_DIA + 2.0 * CAM3_SCREW_RADIAL_CLEARANCE
CAM3_STANDOFF_WALL = CAMERA_STANDOFF_WALL
CAM3_STANDOFF_OD = CAM3_SCREW_ID + 2.0 * CAM3_STANDOFF_WALL
CAM3_WINDOW_W = 13.6
CAM3_WINDOW_H = 12.6

ENABLE_CAM3_RIGHT_CORNER_HOLES = True
CAM3_CORNER_HOLE_DIA = 2.50
CAM3_CORNER_HOLE_EDGE_INSET = 3.0

HQ_W = 38.0
HQ_H = 38.0
HQ_CORNER_R = 0.0
HQ_EDGE_INSET = 4.0
HQ_M25_NOMINAL_DIA = 2.5
HQ_SCREW_RADIAL_CLEARANCE = 0.00
HQ_STANDOFF_H = CAMERA_STANDOFF_H
HQ_SCREW_ID = HQ_M25_NOMINAL_DIA + 2.0 * HQ_SCREW_RADIAL_CLEARANCE
HQ_STANDOFF_WALL = CAMERA_STANDOFF_WALL
HQ_STANDOFF_OD = HQ_SCREW_ID + 2.0 * HQ_STANDOFF_WALL
HQ_WINDOW_W = 22.0
HQ_WINDOW_H = 22.0

BASE_THICKNESS = 4.0
LADDER_OUTER_W = 36.0
LADDER_RAIL_W = 3.0
LADDER_FLUSH_RUNG_LEN = 7.0
LADDER_FILL_DEPTH = BASE_THICKNESS

PI_ZERO_LENGTH = 65.0
PI_ZERO_WIDTH = 30.0
PI_ZERO_CORNER_INSET = 3.5
PI_ZERO_PITCH_ALONG = PI_ZERO_LENGTH - 2.0 * PI_ZERO_CORNER_INSET  # 58.00 mm
PI_ZERO_PITCH_ACROSS = PI_ZERO_WIDTH - 2.0 * PI_ZERO_CORNER_INSET  # 23.00 mm
ARM_PI_ZERO_HOLE_DIA = 2.75

LAP_RUNG_WIDTH = LADDER_OUTER_W    # 36.0 mm
CENTER_LAP_RUNG_LEN = 7.0
CAM3_LAP_RUNG_LEN = 7.0
DIAGONAL_BASE_FILL_LEN = 5.0
LAP_JOINT_THICKNESS = 2.0
JOINT_SCREW_HOLE_DIA = 2.50

ENABLE_RAIL_STIFFENER_RIBS = False
RAIL_STIFFENER_H = 3.5
RAIL_STIFFENER_SIDE = "-Z"
SCREW_HOLES_THROUGH_BASE = True

# --- B. Rear Central Standoff Plate Parameters (HQ Camera <-> Center Pi Zero 2 WH) ---
CP_PLATE_THICK = 2.0
CP_STANDOFF_H = 10.0
CP_BP_LEN = 67.50
CP_BP_WID = 32.50
CP_BP_CORNER_R = 4.25
CP_BP_HOLE_DIA = 3.00
CP_PIN_RECESS_LEN = 50.80
CP_PIN_RECESS_WID = 5.10
CP_PIN_RECESS_DEPTH = 0.50

CP_CROSS_SPAN_X = 53.0
CP_CROSS_BAR_Y = 10.0
CP_END_BAR_X = 8.0
CP_END_BAR_Y = 34.0
CP_OUTER_HOLE_X = 22.50
CP_OUTER_HOLE_Y = 11.50
CP_OUTER_HOLE_DIA = 2.50

CP_POST_OD = 5.20
CP_HOLLOW_ID = 5.20
CP_HOLLOW_OD = 9.20
CP_SLEEVE_ID = 9.20
CP_SLEEVE_OD = 13.20

# --- C. Pi Zero 2 WH Single-Piece Surface-Mount Enclosure Parameters ---
PI_PCB_LEN = 65.0
PI_PCB_WID = 30.0
PI_PCB_THICK = 1.6
PI_CORNER_R = 3.0
ENC_CLEARANCE_XY = 0.25
ENC_WALL = 2.0
ENC_OUTER_LEN = PI_PCB_LEN + 2.0 * (ENC_CLEARANCE_XY + ENC_WALL)  # 69.50 mm
ENC_OUTER_WID = PI_PCB_WID + 2.0 * (ENC_CLEARANCE_XY + ENC_WALL)  # 34.50 mm
ENC_OUTER_R = PI_CORNER_R + ENC_CLEARANCE_XY + ENC_WALL           # 5.25 mm
ENC_CAVITY_H = 8.0
ENC_ROOF_T = 2.0
ENC_TOTAL_H = ENC_CAVITY_H + ENC_ROOF_T                           # 10.00 mm
ENC_STANDOFF_OD = 5.50
ENC_STANDOFF_ID = 2.75

GPIO_CUT_X = (-25.8, 25.8)
GPIO_CUT_Y = (8.4, 15.25)
MEM_CUT_X = (-13.5, 4.5)
MEM_CUT_Y = (-9.0, 9.0)

PORTS_NEG_Y = [
    ("MiniHDMI", -20.1, 11.2, 3.2),
    ("USB_Data",   8.9,  7.5, 2.65),
    ("USB_Power", 21.5,  7.5, 2.65),
]
PORT_TOP_REDUCTION = 0.5
PORT_OVERHANG_T = 0.5
PORT_MICROSD = (1.9, 12.0, 1.85)
PORT_CSI     = (0.0, 16.9, 2.50)


# ==============================================================================
# 2. GEOMETRY & HOLE COORDINATE HELPERS
# ==============================================================================
def setup_millimeter_scene():
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 0.001
    scene.unit_settings.length_unit = 'MILLIMETERS'
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                for space in area.spaces:
                    if space.type == 'VIEW_3D':
                        space.clip_start = 0.1
                        space.clip_end = 5000.0


def reset_collection(name):
    if bpy.context.object and bpy.context.object.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')

    def _delete_col(col):
        for sub in list(col.children):
            _delete_col(sub)
        for obj in list(col.objects):
            m = obj.data if obj.type == 'MESH' else None
            bpy.data.objects.remove(obj, do_unlink=True)
            if m and m.users == 0:
                bpy.data.meshes.remove(m)
        bpy.data.collections.remove(col)

    if name in bpy.data.collections:
        _delete_col(bpy.data.collections[name])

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


def rounded_rect_pts_2d(cx, cy, width, height, corner_r, corner_segs=12):
    hw = width / 2.0
    hh = height / 2.0
    r = max(0.0, min(corner_r, hw - 0.01, hh - 0.01))
    if r <= 1e-5:
        return [(cx + hw, cy + hh), (cx - hw, cy + hh), (cx - hw, cy - hh), (cx + hw, cy - hh)]
    corners = [
        (cx + hw - r, cy + hh - r, 0.0, math.pi * 0.5),
        (cx - hw + r, cy + hh - r, math.pi * 0.5, math.pi),
        (cx - hw + r, cy - hh + r, math.pi, math.pi * 1.5),
        (cx + hw - r, cy - hh + r, math.pi * 1.5, math.pi * 2.0),
    ]
    pts = []
    for acx, acy, a0, a1 in corners:
        for i in range(corner_segs + 1):
            ang = a0 + (a1 - a0) * (i / corner_segs)
            px, py = acx + r * math.cos(ang), acy + r * math.sin(ang)
            if not pts or abs(px - pts[-1][0]) > 1e-6 or abs(py - pts[-1][1]) > 1e-6:
                pts.append((px, py))
    if len(pts) > 1 and abs(pts[0][0] - pts[-1][0]) < 1e-6 and abs(pts[0][1] - pts[-1][1]) < 1e-6:
        pts.pop()
    return pts


def rect_2d(x0, x1, y0, y1):
    return [(x1, y1), (x0, y1), (x0, y0), (x1, y0)]


def circle_pts_2d(cx, cy, radius, segs=CIRCLE_SEGS):
    return [
        (cx + radius * math.cos(2.0 * math.pi * i / segs), cy + radius * math.sin(2.0 * math.pi * i / segs))
        for i in range(segs)
    ]


def create_prism_object(name, pts_2d, z_bottom, height, collection, transform_mat=None):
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
    if transform_mat is not None:
        bmesh.ops.transform(bm, matrix=transform_mat, verts=bm.verts[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def create_box(name, x0, x1, y0, y1, z0, z1, col):
    if z1 < z0:
        z0, z1 = z1, z0
    return create_prism_object(name, rect_2d(x0, x1, y0, y1), z0, z1 - z0, col)


def create_cylinder(name, cx, cy, r, z0, z1, col, segs=CIRCLE_SEGS):
    if z1 < z0:
        z0, z1 = z1, z0
    return create_prism_object(name, circle_pts_2d(cx, cy, r, segs), z0, z1 - z0, col)


def create_lofted_sections_object(name, sections, collection):
    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()
    rings = [[bm.verts.new(pt) for pt in sec] for sec in sections]
    n = len(rings[0])
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    for r_idx in range(len(rings) - 1):
        ra = rings[r_idx]
        rb = rings[r_idx + 1]
        for i in range(n):
            j = (i + 1) % n
            bm.faces.new([ra[i], ra[j], rb[j], rb[i]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def get_arm_rung_hole_offsets():
    hy = PI_ZERO_PITCH_ACROSS / 2.0  # 11.50 mm
    max_dia = max(ARM_PI_ZERO_HOLE_DIA, JOINT_SCREW_HOLE_DIA)
    if (hy + max_dia / 2.0) > (LAP_RUNG_WIDTH / 2.0 - 1.0):
        raise ValueError(
            f"Rung holes (±{hy:.2f} mm, Ø{max_dia:.2f} mm) exceed lap rung width ({LAP_RUNG_WIDTH:.1f} mm)."
        )
    return (-hy, hy)


def rotate_2d_clockwise(x, y, cw_deg):
    rad = math.radians(cw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return (x * c + y * s, -x * s + y * c)


def get_cam3_station_spec(cw_deg=CAM3_SCREW_CW_DEG):
    cw = cw_deg % 360
    sx = (CAM3_W / 2.0) - CAM3_SIDE_INSET
    top_y = (CAM3_H / 2.0) - CAM3_TOP_EDGE_INSET
    if CAM3_BOTTOM_REF.upper() == "FROM_BOTTOM":
        bot_y = -(CAM3_H / 2.0) + CAM3_BOTTOM_FROM_BOTTOM
    else:
        bot_y = (CAM3_H / 2.0) - CAM3_BOTTOM_FROM_TOP
    base_holes = [(-sx, top_y), (sx, top_y), (-sx, bot_y), (sx, bot_y)]
    rot_holes = [rotate_2d_clockwise(dx, dy, cw) for (dx, dy) in base_holes]
    if cw in (90, 270):
        return CAM3_PAD_OUTER_W, CAM3_PAD_OUTER_H, CAM3_WINDOW_H, CAM3_WINDOW_W, rot_holes
    return CAM3_PAD_OUTER_W, CAM3_PAD_OUTER_H, CAM3_WINDOW_W, CAM3_WINDOW_H, rot_holes


def get_hq_hole_offsets():
    sx = (HQ_W / 2.0) - HQ_EDGE_INSET
    sy = (HQ_H / 2.0) - HQ_EDGE_INSET
    return [(-sx, -sy), (sx, -sy), (-sx, sy), (sx, sy)]


def make_station_matrix(cx, cy, cz, rx_deg=0.0, ry_deg=0.0):
    rot = Euler((math.radians(rx_deg), math.radians(ry_deg), 0.0), 'XYZ').to_matrix().to_4x4()
    return Matrix.Translation((cx, cy, cz)) @ rot


def lerp_vec(p0, p1, t):
    return (
        p0[0] + (p1[0] - p0[0]) * t,
        p0[1] + (p1[1] - p0[1]) * t,
        p0[2] + (p1[2] - p0[2]) * t,
    )


def set_exact_boolean(mod):
    if hasattr(mod, "solver"):
        solvers = {item.identifier for item in mod.bl_rna.properties["solver"].enum_items}
        if "EXACT" in solvers:
            mod.solver = "EXACT"
    if hasattr(mod, "use_self"):
        mod.use_self = True


def bake_boolean_object(target_obj, pos_col, neg_col, mesh_name):
    if len(pos_col.objects) > 0:
        mod_u = target_obj.modifiers.new(name="1_Union", type='BOOLEAN')
        mod_u.operation = 'UNION'
        mod_u.operand_type = 'COLLECTION'
        mod_u.collection = pos_col
        set_exact_boolean(mod_u)

    if len(neg_col.objects) > 0:
        mod_d = target_obj.modifiers.new(name="2_Diff", type='BOOLEAN')
        mod_d.operation = 'DIFFERENCE'
        mod_d.operand_type = 'COLLECTION'
        mod_d.collection = neg_col
        set_exact_boolean(mod_d)

    if not APPLY_BOOLEANS:
        pos_col.hide_viewport = True
        neg_col.hide_viewport = True
        return 0

    bpy.context.view_layer.update()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = target_obj.evaluated_get(depsgraph)
    baked_mesh = bpy.data.meshes.new_from_object(eval_obj)
    baked_mesh.name = mesh_name

    bm_clean = bmesh.new()
    bm_clean.from_mesh(baked_mesh)
    bmesh.ops.remove_doubles(bm_clean, verts=bm_clean.verts[:], dist=1e-4)
    bmesh.ops.recalc_face_normals(bm_clean, faces=bm_clean.faces[:])
    non_manifold_edges = sum(1 for e in bm_clean.edges if not e.is_manifold)
    bm_clean.to_mesh(baked_mesh)
    bm_clean.free()
    baked_mesh.update()

    old_mesh = target_obj.data
    target_obj.modifiers.clear()
    target_obj.data = baked_mesh
    if old_mesh and old_mesh.users == 0:
        bpy.data.meshes.remove(old_mesh)

    for temp_col in (pos_col, neg_col):
        for obj in list(temp_col.objects):
            m = obj.data
            bpy.data.objects.remove(obj, do_unlink=True)
            if m and m.users == 0:
                bpy.data.meshes.remove(m)
        bpy.data.collections.remove(temp_col)

    return non_manifold_edges


def make_temp_pair(parent_col, prefix):
    p = bpy.data.collections.new(f"_TmpPos_{prefix}")
    n = bpy.data.collections.new(f"_TmpNeg_{prefix}")
    parent_col.children.link(p)
    parent_col.children.link(n)
    return p, n


# ==============================================================================
# 3. MODULE 1: EXACT 13-PART CAMERA ARRAY BUILDERS (FROM REFERENCE SCRIPT)
# ==============================================================================
def add_camera_station(
    label,
    station_mat,
    width,
    height,
    corner_r,
    hole_offsets,
    standoff_h,
    standoff_od,
    screw_id,
    win_w,
    win_h,
    pos_target_col,
    neg_target_col,
    return_base_separately=False,
):
    pad_pts = rounded_rect_pts_2d(0.0, 0.0, width, height, corner_r)
    base_col = pos_target_col[0] if return_base_separately else pos_target_col[1]
    base_obj = create_prism_object(
        f"{label}_BasePad", pad_pts, 0.0, BASE_THICKNESS, base_col, transform_mat=station_mat
    )

    win_pts = rounded_rect_pts_2d(0.0, 0.0, win_w, win_h, corner_r=1.5, corner_segs=8)
    create_prism_object(
        f"{label}_CenterCutout",
        win_pts,
        z_bottom=-1.0,
        height=BASE_THICKNESS + 2.0,
        collection=neg_target_col,
        transform_mat=station_mat,
    )

    bore_z0 = -standoff_h - 1.0
    bore_h = (BASE_THICKNESS + standoff_h + 2.0) if SCREW_HOLES_THROUGH_BASE else (standoff_h + 1.5)

    for idx, (dx, dy) in enumerate(hole_offsets, start=1):
        s_pts = circle_pts_2d(dx, dy, standoff_od / 2.0)
        create_prism_object(
            f"{label}_Standoff_{idx}",
            s_pts,
            z_bottom=-standoff_h,
            height=standoff_h + BASE_THICKNESS,
            collection=pos_target_col[1],
            transform_mat=station_mat,
        )

        b_pts = circle_pts_2d(dx, dy, screw_id / 2.0)
        create_prism_object(
            f"{label}_ScrewBore_{idx}",
            b_pts,
            z_bottom=bore_z0,
            height=bore_h,
            collection=neg_target_col,
            transform_mat=station_mat,
        )

    return base_obj


def add_arm_rung_holes(
    label, tag, axis, mount_mid, neg_col,
    hole_dia, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0, transform_mat=None
):
    perp_offsets = get_arm_rung_hole_offsets()
    for s_idx, perp_off in enumerate(perp_offsets, start=1):
        hx, hy = (mount_mid, perp_off) if axis == 'X' else (perp_off, mount_mid)
        pts = circle_pts_2d(hx, hy, hole_dia / 2.0)
        create_prism_object(
            f"{label}_{tag}_Hole_{s_idx}", pts, z_bot, z_top - z_bot, neg_col, transform_mat=transform_mat
        )


def add_center_square_lap_rung(label, hq_edge, dir_s, axis, hub_pos_col, hub_neg_col):
    rung_w = LAP_RUNG_WIDTH
    weld_in = 1.5
    u_in = hq_edge - dir_s * weld_in
    u_out = hq_edge + dir_s * CENTER_LAP_RUNG_LEN
    seg_len = abs(u_out - u_in)
    seg_mid = 0.5 * (u_in + u_out)

    if axis == 'X':
        pts = rounded_rect_pts_2d(seg_mid, 0.0, seg_len, rung_w, corner_r=0.0)
    else:
        pts = rounded_rect_pts_2d(0.0, seg_mid, rung_w, seg_len, corner_r=0.0)

    create_prism_object(
        f"{label}_CenterLapRung_2p0mm",
        pts,
        z_bottom=LAP_JOINT_THICKNESS,
        height=BASE_THICKNESS - LAP_JOINT_THICKNESS,
        collection=hub_pos_col,
    )

    hole_mid = hq_edge + dir_s * (0.5 * CENTER_LAP_RUNG_LEN)
    add_arm_rung_holes(
        label, "CenterLap", axis, hole_mid, hub_neg_col,
        hole_dia=JOINT_SCREW_HOLE_DIA,
        z_bot=LAP_JOINT_THICKNESS - 1.0,
        z_top=BASE_THICKNESS + 1.0,
    )


def build_split_parallel_ladder_arm(name, inner_coord, outer_coord, axis, root_col, material):
    pos_col = bpy.data.collections.new(f"_{name}_ArmPos")
    neg_col = bpy.data.collections.new(f"_{name}_ArmNeg")
    root_col.children.link(pos_col)
    root_col.children.link(neg_col)

    dir_s = 1.0 if outer_coord >= inner_coord else -1.0

    inner_u0 = inner_coord
    inner_u1 = inner_coord + dir_s * CENTER_LAP_RUNG_LEN
    inner_mid = 0.5 * (inner_u0 + inner_u1)

    outer_u1 = outer_coord
    outer_u0 = outer_coord - dir_s * LADDER_FLUSH_RUNG_LEN
    outer_mid = 0.5 * (outer_u0 + outer_u1)

    rail_span = abs(outer_u0 - inner_u1)
    rail_mid = 0.5 * (inner_u1 + outer_u0)
    rail_offset = 0.5 * (LADDER_OUTER_W - LADDER_RAIL_W)
    inner_gap = LADDER_OUTER_W - 2.0 * LADDER_RAIL_W
    cross_span = inner_gap + 2.0

    arm_obj = None
    for side_idx, sign in enumerate((-1.0, 1.0), start=1):
        perp_pos = sign * rail_offset
        if axis == 'X':
            pts = rounded_rect_pts_2d(rail_mid, perp_pos, rail_span, LADDER_RAIL_W, corner_r=0.0)
        else:
            pts = rounded_rect_pts_2d(perp_pos, rail_mid, LADDER_RAIL_W, rail_span, corner_r=0.0)

        target_col = root_col if side_idx == 1 else pos_col
        rail_obj = create_prism_object(f"{name}_Rail_{side_idx}", pts, 0.0, BASE_THICKNESS, target_col)
        if side_idx == 1:
            arm_obj = rail_obj
            arm_obj.name = f"{name}_ParallelArm"

        if ENABLE_RAIL_STIFFENER_RIBS and RAIL_STIFFENER_H > 0.1:
            rib_z0 = -RAIL_STIFFENER_H if RAIL_STIFFENER_SIDE.upper() == "-Z" else BASE_THICKNESS
            if axis == 'X':
                rpts = rounded_rect_pts_2d(rail_mid, perp_pos, rail_span, LADDER_RAIL_W, corner_r=0.0)
            else:
                rpts = rounded_rect_pts_2d(perp_pos, rail_mid, LADDER_RAIL_W, rail_span, corner_r=0.0)
            create_prism_object(f"{name}_RailRib_{side_idx}", rpts, rib_z0, RAIL_STIFFENER_H + 0.5, pos_col)

        for end_tag, weld_u in (("InnerWeld", inner_u1 + dir_s * 0.5), ("OuterWeld", outer_u0 - dir_s * 0.5)):
            if axis == 'X':
                wpts = rounded_rect_pts_2d(weld_u, perp_pos, 1.5, LADDER_RAIL_W, corner_r=0.0)
            else:
                wpts = rounded_rect_pts_2d(perp_pos, weld_u, LADDER_RAIL_W, 1.5, corner_r=0.0)
            create_prism_object(f"{name}_{end_tag}_{side_idx}", wpts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col)

    if axis == 'X':
        in_pts = rounded_rect_pts_2d(inner_mid, 0.0, CENTER_LAP_RUNG_LEN, LAP_RUNG_WIDTH, corner_r=0.0)
    else:
        in_pts = rounded_rect_pts_2d(0.0, inner_mid, LAP_RUNG_WIDTH, CENTER_LAP_RUNG_LEN, corner_r=0.0)

    create_prism_object(f"{name}_InnerLapRung_2p0mm", in_pts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col)
    add_arm_rung_holes(name, "InnerLap", axis, inner_mid, neg_col, hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0)

    if axis == 'X':
        out_pts = rounded_rect_pts_2d(outer_mid, 0.0, LADDER_FLUSH_RUNG_LEN, LAP_RUNG_WIDTH, corner_r=0.0)
    else:
        out_pts = rounded_rect_pts_2d(0.0, outer_mid, LAP_RUNG_WIDTH, LADDER_FLUSH_RUNG_LEN, corner_r=0.0)

    create_prism_object(f"{name}_OuterLapRung_2p0mm", out_pts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col)
    add_arm_rung_holes(name, "OuterLap", axis, outer_mid, neg_col, hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0)
    last_rung_info = (outer_u0, outer_u1, outer_mid)

    interior_clear = abs(outer_u0 - inner_u1)
    needed_for_pair = PI_ZERO_PITCH_ALONG + LADDER_FLUSH_RUNG_LEN + 4.0

    if interior_clear >= needed_for_pair:
        int_mid = 0.5 * (inner_u1 + outer_u0)
        rung_centers = [
            int_mid - dir_s * (PI_ZERO_PITCH_ALONG / 2.0),
            int_mid + dir_s * (PI_ZERO_PITCH_ALONG / 2.0),
        ]
    else:
        rung_centers = [inner_mid + dir_s * PI_ZERO_PITCH_ALONG]

    pi_zero_center_u = 0.5 * (rung_centers[0] + rung_centers[-1]) if len(rung_centers) == 2 else (inner_mid + dir_s * (0.5 * PI_ZERO_PITCH_ALONG))

    for r_idx, r_mid in enumerate(rung_centers, start=1):
        if axis == 'X':
            f_pts = rounded_rect_pts_2d(r_mid, 0.0, LADDER_FLUSH_RUNG_LEN, cross_span, corner_r=0.0)
        else:
            f_pts = rounded_rect_pts_2d(0.0, r_mid, cross_span, LADDER_FLUSH_RUNG_LEN, corner_r=0.0)
        create_prism_object(f"{name}_PiZeroRung_{r_idx}", f_pts, z_bottom=0.0, height=LADDER_FILL_DEPTH, collection=pos_col)
        add_arm_rung_holes(name, f"PiZeroRung{r_idx}", axis, r_mid, neg_col, hole_dia=ARM_PI_ZERO_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0)

    nm_edges = bake_boolean_object(arm_obj, pos_col, neg_col, f"{name}_ParallelArm_Mesh")
    arm_obj.data.materials.append(material)
    return arm_obj, last_rung_info, pi_zero_center_u, nm_edges


def build_split_diagonal_arm(
    name,
    pad_mat,
    arm_end,
    dir_s,
    axis,
    pad_span,
    last_rung_info,
    root_col,
    material,
):
    pos_col = bpy.data.collections.new(f"_{name}_DiagPos")
    neg_col = bpy.data.collections.new(f"_{name}_DiagNeg")
    root_col.children.link(pos_col)
    root_col.children.link(neg_col)

    rail_offset = 0.5 * (LADDER_OUTER_W - LADDER_RAIL_W)
    half_rw = 0.5 * LADDER_RAIL_W
    half_full_w = 0.5 * LAP_RUNG_WIDTH

    u_pad_edge = -dir_s * (pad_span / 2.0)
    u_lap_start = -dir_s * (pad_span / 2.0 + CAM3_LAP_RUNG_LEN)
    u_lap_mid = 0.5 * (u_lap_start + u_pad_edge)

    def flat_sec(u, p0, p1, z0=0.0, z1=BASE_THICKNESS):
        if axis == 'X':
            return [(u, p0, z0), (u, p1, z0), (u, p1, z1), (u, p0, z1)]
        return [(p0, u, z0), (p1, u, z0), (p1, u, z1), (p0, u, z1)]

    def tilted_sec(local_u, p0, p1, z0=0.0, z1=BASE_THICKNESS):
        if axis == 'X':
            loc_pts = [(local_u, p0, z0), (local_u, p1, z0), (local_u, p1, z1), (local_u, p0, z1)]
        else:
            loc_pts = [(p0, local_u, z0), (p1, local_u, z0), (p1, local_u, z1), (p0, local_u, z1)]
        return [tuple(pad_mat @ Vector(pt)) for pt in loc_pts]

    diag_obj = None
    for side_idx, sign in enumerate((-1.0, 1.0), start=1):
        p_center = sign * rail_offset
        p0, p1 = p_center - half_rw, p_center + half_rw
        sections = [
            flat_sec(arm_end, p0, p1),
            tilted_sec(u_lap_start, p0, p1),
        ]
        target_col = root_col if side_idx == 1 else pos_col
        rail_obj = create_lofted_sections_object(f"{name}_DiagRail_{side_idx}", sections, target_col)
        if side_idx == 1:
            diag_obj = rail_obj
            diag_obj.name = f"{name}_DiagonalArm"

        sec_r0 = flat_sec(arm_end, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        sec_r1 = tilted_sec(u_lap_start, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        sec_r_back = [lerp_vec(a, b, 0.85) for a, b in zip(sec_r0, sec_r1)]
        sec_r_into = tilted_sec(u_lap_start + dir_s * 1.0, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        create_lofted_sections_object(f"{name}_OuterRailWeld_{side_idx}", [sec_r_back, sec_r1, sec_r_into], pos_col)

    c_start = Vector(flat_sec(arm_end, 0.0, 0.0)[0])
    c_knee_end = Vector(tilted_sec(u_lap_start, 0.0, 0.0)[0])
    diag_len = max(1e-3, (c_knee_end - c_start).length)
    t_base = min(0.85, DIAGONAL_BASE_FILL_LEN / diag_len)

    sec_base_0 = flat_sec(arm_end, -half_full_w, half_full_w, 0.0, BASE_THICKNESS)
    sec_base_1_full = tilted_sec(u_lap_start, -half_full_w, half_full_w, 0.0, BASE_THICKNESS)
    sec_base_end = [lerp_vec(a, b, t_base) for a, b in zip(sec_base_0, sec_base_1_full)]
    create_lofted_sections_object(f"{name}_DiagonalBase_4mm", [sec_base_0, sec_base_end], pos_col)

    mount_u0, mount_u1, mount_mid = last_rung_info
    lap_u_in = mount_u0 if abs(mount_u0 - arm_end) > abs(mount_u1 - arm_end) else mount_u1

    t_weld = 0.35 * t_base
    sec_lap_in = flat_sec(lap_u_in, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    sec_lap_mid = flat_sec(arm_end, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    sec_lap_tilted_full = tilted_sec(u_lap_start, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    sec_lap_weld = [lerp_vec(a, b, t_weld) for a, b in zip(sec_lap_mid, sec_lap_tilted_full)]
    create_lofted_sections_object(f"{name}_InnerLapRung_2p0mm", [sec_lap_in, sec_lap_mid, sec_lap_weld], pos_col)

    add_arm_rung_holes(name, "InnerDiagLap", axis, mount_mid, neg_col, hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=LAP_JOINT_THICKNESS - 1.0, z_top=BASE_THICKNESS + 1.0)

    if axis == 'X':
        out_pts = rounded_rect_pts_2d(u_lap_mid, 0.0, CAM3_LAP_RUNG_LEN, LAP_RUNG_WIDTH, corner_r=0.0)
    else:
        out_pts = rounded_rect_pts_2d(0.0, u_lap_mid, LAP_RUNG_WIDTH, CAM3_LAP_RUNG_LEN, corner_r=0.0)

    create_prism_object(f"{name}_OuterLapRung_2p0mm", out_pts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col, transform_mat=pad_mat)
    add_arm_rung_holes(name, "OuterDiagLap", axis, u_lap_mid, neg_col, hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0, transform_mat=pad_mat)

    nm_edges = bake_boolean_object(diag_obj, pos_col, neg_col, f"{name}_DiagonalArm_Mesh")
    diag_obj.data.materials.append(material)
    return diag_obj, nm_edges


def build_split_cam3_holder(
    name,
    pad_mat,
    c3_w,
    c3_h,
    c3_win_w,
    c3_win_h,
    cam3_holes,
    dir_s,
    axis,
    pad_span,
    root_col,
    material,
):
    pos_col = bpy.data.collections.new(f"_{name}_CamPos")
    neg_col = bpy.data.collections.new(f"_{name}_CamNeg")
    root_col.children.link(pos_col)
    root_col.children.link(neg_col)

    cam_obj = add_camera_station(
        label=name,
        station_mat=pad_mat,
        width=c3_w,
        height=c3_h,
        corner_r=CAM3_CORNER_R,
        hole_offsets=cam3_holes,
        standoff_h=CAM3_STANDOFF_H,
        standoff_od=CAM3_STANDOFF_OD,
        screw_id=CAM3_SCREW_ID,
        win_w=c3_win_w,
        win_h=c3_win_h,
        pos_target_col=(root_col, pos_col),
        neg_target_col=neg_col,
        return_base_separately=True,
    )
    cam_obj.name = f"{name}_Cam3Holder"

    if ENABLE_CAM3_RIGHT_CORNER_HOLES:
        cx_right = (c3_w / 2.0) - CAM3_CORNER_HOLE_EDGE_INSET
        cy_edge = (c3_h / 2.0) - CAM3_CORNER_HOLE_EDGE_INSET
        for corner_tag, hx, hy in (("TopRight", cx_right, cy_edge), ("BottomRight", cx_right, -cy_edge)):
            c_pts = circle_pts_2d(hx, hy, CAM3_CORNER_HOLE_DIA / 2.0)
            create_prism_object(f"{name}_CornerHole_{corner_tag}", c_pts, z_bottom=-1.0, height=BASE_THICKNESS + 2.0, collection=neg_col, transform_mat=pad_mat)

    rung_w = LAP_RUNG_WIDTH
    weld_in = 1.5
    u_pad_edge = -dir_s * (pad_span / 2.0)
    u_lap_start = -dir_s * (pad_span / 2.0 + CAM3_LAP_RUNG_LEN)
    u_weld_in = u_pad_edge + dir_s * weld_in

    seg_len = abs(u_weld_in - u_lap_start)
    seg_mid = 0.5 * (u_weld_in + u_lap_start)
    hole_mid = 0.5 * (u_lap_start + u_pad_edge)

    if axis == 'X':
        pts = rounded_rect_pts_2d(seg_mid, 0.0, seg_len, rung_w, corner_r=0.0)
    else:
        pts = rounded_rect_pts_2d(0.0, seg_mid, rung_w, seg_len, corner_r=0.0)

    create_prism_object(f"{name}_Cam3LapRung_2p0mm", pts, z_bottom=LAP_JOINT_THICKNESS, height=BASE_THICKNESS - LAP_JOINT_THICKNESS, collection=pos_col, transform_mat=pad_mat)
    add_arm_rung_holes(name, "Cam3Lap", axis, hole_mid, neg_col, hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=LAP_JOINT_THICKNESS - 1.0, z_top=BASE_THICKNESS + 1.0, transform_mat=pad_mat)

    nm_edges = bake_boolean_object(cam_obj, pos_col, neg_col, f"{name}_Cam3Holder_Mesh")
    cam_obj.data.materials.append(material)
    return cam_obj, nm_edges


# ==============================================================================
# 4. MODULE 2: REAR CENTRAL STANDOFF PLATE (HQ CAMERA <-> CENTER PI ZERO 2 WH)
# ==============================================================================
def build_central_standoff_plate(col, z_base, explode_z, mat_cross, mat_bp):
    p2_pos, p2_neg = make_temp_pair(col, "CentralPart2")
    hx = 0.5 * CP_CROSS_SPAN_X
    hy = 0.5 * CP_END_BAR_Y
    ha = 0.5 * CP_CROSS_BAR_Y
    ix = hx - CP_END_BAR_X

    cross_pts = [
        ( hx,  hy), ( ix,  hy), ( ix,  ha), (-ix,  ha),
        (-ix,  hy), (-hx,  hy), (-hx, -hy), (-ix, -hy),
        (-ix, -ha), ( ix, -ha), ( ix, -hy), ( hx, -hy),
    ]
    part2 = create_prism_object("Part2_Crossbar_With_HollowStandoff", cross_pts, 0.0, CP_PLATE_THICK, col)
    for sx in (-1, 1):
        for sy in (-1, 1):
            create_cylinder(f"CP2_Hole_{sx}_{sy}", sx * CP_OUTER_HOLE_X, sy * CP_OUTER_HOLE_Y, 0.5 * CP_OUTER_HOLE_DIA, -1.0, CP_PLATE_THICK + 1.0, p2_neg)
    create_cylinder("CP2_HollowOuter", 0.0, 0.0, 0.5 * CP_HOLLOW_OD, CP_PLATE_THICK - 0.2, CP_PLATE_THICK + CP_STANDOFF_H, p2_pos)
    create_cylinder("CP2_HollowInner", 0.0, 0.0, 0.5 * CP_HOLLOW_ID, CP_PLATE_THICK - 0.5, CP_PLATE_THICK + CP_STANDOFF_H + 1.0, p2_neg)

    nm2 = bake_boolean_object(part2, p2_pos, p2_neg, "Part2_Crossbar_With_HollowStandoff_Mesh")
    part2.data.materials.append(mat_cross)
    part2.location = Vector((0.0, 0.0, z_base + explode_z))

    p1_pos, p1_neg = make_temp_pair(col, "CentralPart1")
    z_bp_top = CP_PLATE_THICK + CP_STANDOFF_H + CP_PLATE_THICK
    z_bp_bot = z_bp_top - CP_PLATE_THICK

    part1 = create_prism_object(
        "Part1_Backplate_With_ConcentricStandoff",
        rounded_rect_pts_2d(0.0, 0.0, CP_BP_LEN, CP_BP_WID, CP_BP_CORNER_R),
        z_bp_bot, CP_PLATE_THICK, col,
    )
    for sx in (-1, 1):
        for sy in (-1, 1):
            create_cylinder(f"CP1_Hole_{sx}_{sy}", sx * 0.5 * PI_ZERO_PITCH_ALONG, sy * 0.5 * PI_ZERO_PITCH_ACROSS, 0.5 * CP_BP_HOLE_DIA, z_bp_bot - 1.0, z_bp_top + 1.0, p1_neg)
    rec_y1 = 0.5 * CP_BP_WID - 1.0
    rec_y0 = rec_y1 - CP_PIN_RECESS_WID
    create_box("CP1_GPIO_Recess", -0.5 * CP_PIN_RECESS_LEN, 0.5 * CP_PIN_RECESS_LEN, rec_y0, rec_y1, z_bp_top - CP_PIN_RECESS_DEPTH, z_bp_top + 0.5, p1_neg)
    create_cylinder("CP1_InnerPost", 0.0, 0.0, 0.5 * CP_POST_OD, CP_PLATE_THICK, z_bp_bot + 0.2, p1_pos)
    create_cylinder("CP1_OuterSleeve", 0.0, 0.0, 0.5 * CP_SLEEVE_OD, CP_PLATE_THICK, z_bp_bot + 0.2, p1_pos)
    create_cylinder("CP1_OuterSleeveBore", 0.0, 0.0, 0.5 * CP_SLEEVE_ID, CP_PLATE_THICK - 0.5, z_bp_bot - 0.05, p1_neg)

    nm1 = bake_boolean_object(part1, p1_pos, p1_neg, "Part1_Backplate_With_ConcentricStandoff_Mesh")
    part1.data.materials.append(mat_bp)
    part1.location = Vector((0.0, 0.0, z_base + 2.0 * explode_z))

    return part2, part1, z_base + z_bp_top, nm1 + nm2


# ==============================================================================
# 5. MODULE 3: SINGLE-PIECE SURFACE-MOUNT PI ZERO 2 WH ENCLOSURE
# ==============================================================================
def build_pi_zero_enclosure(name, col, mat, location, rot_z_rad=0.0):
    pos, neg = make_temp_pair(col, name)
    outer = create_prism_object(
        name,
        rounded_rect_pts_2d(0.0, 0.0, ENC_OUTER_LEN, ENC_OUTER_WID, ENC_OUTER_R),
        0.0, ENC_TOTAL_H, col,
    )
    cav_len = PI_PCB_LEN + 2.0 * ENC_CLEARANCE_XY
    cav_wid = PI_PCB_WID + 2.0 * ENC_CLEARANCE_XY
    create_prism_object(
        f"{name}_Cavity",
        rounded_rect_pts_2d(0.0, 0.0, cav_len, cav_wid, PI_CORNER_R + ENC_CLEARANCE_XY),
        -0.5, ENC_CAVITY_H + 0.5, neg,
    )
    hx = 0.5 * PI_ZERO_PITCH_ALONG
    hy = 0.5 * PI_ZERO_PITCH_ACROSS
    for sx in (-1, 1):
        for sy in (-1, 1):
            create_cylinder(f"{name}_SO_{sx}_{sy}", sx * hx, sy * hy, 0.5 * ENC_STANDOFF_OD, PI_PCB_THICK, ENC_CAVITY_H + 0.2, pos)
            create_cylinder(f"{name}_Bore_{sx}_{sy}", sx * hx, sy * hy, 0.5 * ENC_STANDOFF_ID, PI_PCB_THICK - 0.5, ENC_TOTAL_H + 1.0, neg)

    create_box(f"{name}_CutGPIO", GPIO_CUT_X[0], GPIO_CUT_X[1], GPIO_CUT_Y[0], GPIO_CUT_Y[1], ENC_CAVITY_H - 0.5, ENC_TOTAL_H + 1.0, neg)
    create_box(f"{name}_CutMem", MEM_CUT_X[0], MEM_CUT_X[1], MEM_CUT_Y[0], MEM_CUT_Y[1], ENC_CAVITY_H - 0.5, ENC_TOTAL_H + 1.0, neg)

    y_outer = -0.5 * ENC_OUTER_WID - 1.0
    y_inner = -0.5 * cav_wid + 0.5
    for p_name, px, pw, ph in PORTS_NEG_Y:
        top_z = ph + PI_PCB_THICK - PORT_TOP_REDUCTION
        create_box(f"{name}_Port_{p_name}", px - 0.5 * pw, px + 0.5 * pw, y_outer, y_inner, -0.5, top_z, neg)
        create_box(f"{name}_PortOH_{p_name}", px - 0.5 * pw - PORT_OVERHANG_T, px + 0.5 * pw + PORT_OVERHANG_T, y_outer, -0.5 * cav_wid - 0.5 * ENC_WALL, -0.5, top_z + PORT_OVERHANG_T, neg)

    sd_y, sd_w, sd_h = PORT_MICROSD
    create_box(f"{name}_MicroSD", -0.5 * ENC_OUTER_LEN - 1.0, -0.5 * cav_len + 0.5, sd_y - 0.5 * sd_w, sd_y + 0.5 * sd_w, -0.5, sd_h + PI_PCB_THICK, neg)

    csi_y, csi_w, csi_h = PORT_CSI
    create_box(f"{name}_CSI", 0.5 * cav_len - 0.5, 0.5 * ENC_OUTER_LEN + 1.0, csi_y - 0.5 * csi_w, csi_y + 0.5 * csi_w, -0.5, csi_h + PI_PCB_THICK, neg)

    nm = bake_boolean_object(outer, pos, neg, f"{name}_Mesh")
    outer.data.materials.append(mat)
    outer.location = Vector(location)
    outer.rotation_euler = Euler((0.0, 0.0, rot_z_rad), 'XYZ')
    return outer, nm


# ==============================================================================
# 6. MAIN COMBINED ASSEMBLY PIPELINE
# ==============================================================================
def build_combined_camera_array_with_enclosures():
    setup_millimeter_scene()
    root_col = reset_collection(ROOT_COLLECTION)

    array_col = bpy.data.collections.new("01_Camera_Array_13Part")
    plate_col = bpy.data.collections.new("02_Central_Standoff_Plate")
    enc_col = bpy.data.collections.new("03_PiZero2WH_Enclosures")
    for c in (array_col, plate_col, enc_col):
        root_col.children.link(c)

    hub_mat = get_or_create_material("Chassis_CenterHub_PLA_CF", (0.12, 0.14, 0.16, 1.0), roughness=0.55)
    arm_mat = get_or_create_material("Chassis_ParallelArm_PLA_CF", (0.17, 0.20, 0.23, 1.0), roughness=0.52)
    diag_mat = get_or_create_material("Chassis_DiagonalArm_PLA_CF", (0.22, 0.27, 0.32, 1.0), roughness=0.50)
    cam_mat = get_or_create_material("Chassis_Cam3Holder_PLA_CF", (0.28, 0.35, 0.42, 1.0), roughness=0.48)
    mat_plate_a = get_or_create_material("StandoffPlate_Crossbar", (0.20, 0.30, 0.42, 1.0), 0.45)
    mat_plate_b = get_or_create_material("StandoffPlate_Backplate", (0.26, 0.38, 0.52, 1.0), 0.45)
    mat_enc = get_or_create_material("PiZero2WH_Enclosure", (0.12, 0.42, 0.30, 1.0), 0.42)

    is_exp = (DISPLAY_MODE.upper() == "EXPLODED")
    plate_exp_z = 12.0 if is_exp else 0.0
    enc_exp_z = 16.0 if is_exp else 0.0

    hub_pos_col = bpy.data.collections.new("_CenterHub_Positive")
    hub_neg_col = bpy.data.collections.new("_CenterHub_Negative")
    array_col.children.link(hub_pos_col)
    array_col.children.link(hub_neg_col)

    hq_holes = get_hq_hole_offsets()
    hq_mat = make_station_matrix(0.0, 0.0, 0.0, 0.0, 0.0)

    hub_obj = add_camera_station(
        label="Center_HQ_Cam",
        station_mat=hq_mat,
        width=HQ_W,
        height=HQ_H,
        corner_r=HQ_CORNER_R,
        hole_offsets=hq_holes,
        standoff_h=HQ_STANDOFF_H,
        standoff_od=HQ_STANDOFF_OD,
        screw_id=HQ_SCREW_ID,
        win_w=HQ_WINDOW_W,
        win_h=HQ_WINDOW_H,
        pos_target_col=(array_col, hub_pos_col),
        neg_target_col=hub_neg_col,
        return_base_separately=True,
    )
    hub_obj.name = "FaceScan_Center_HQ_Hub"

    left_cw = (CAM3_SCREW_CW_DEG + 180) % 360 if MIRROR_LEFT_CAM3_FFC_INWARD else CAM3_SCREW_CW_DEG
    station_configs = [
        ("Right_Cam3",   CAMERA_SPACING_X,  0.0,               CAM3_ARC_Z_X,  0.0,               CAM3_YAW_DEG_X,   'X',  1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_X),
        ("Left_Cam3",   -CAMERA_SPACING_X,  0.0,               CAM3_ARC_Z_X,  0.0,              -CAM3_YAW_DEG_X,   'X', -1.0, left_cw,           KNEE_RUN_X),
        ("Top_Cam3",     0.0,               CAMERA_SPACING_Y,  CAM3_ARC_Z_Y, -CAM3_PITCH_DEG_Y,  0.0,              'Y',  1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_Y),
        ("Bottom_Cam3",  0.0,              -CAMERA_SPACING_Y,  CAM3_ARC_Z_Y,  CAM3_PITCH_DEG_Y,  0.0,              'Y', -1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_Y),
    ]

    total_nm = 0

    for name, cx, cy, cz, rx, ry, axis, dir_s, cw_deg, knee_run in station_configs:
        c3_w, c3_h, c3_win_w, c3_win_h, cam3_holes = get_cam3_station_spec(cw_deg)
        pad_mat = make_station_matrix(cx, cy, cz, rx, ry)
        pad_span = c3_w if axis == 'X' else c3_h
        tilt_rad = math.radians(abs(ry if axis == 'X' else rx))

        center_along = cx if axis == 'X' else cy
        pad_inner_world = center_along - dir_s * (0.5 * pad_span * math.cos(tilt_rad))

        hq_edge = dir_s * (HQ_W / 2.0 if axis == 'X' else HQ_H / 2.0)
        arm_outer_end = pad_inner_world - dir_s * knee_run

        add_center_square_lap_rung(name, hq_edge, dir_s, axis, hub_pos_col, hub_neg_col)

        arm_obj, last_rung_info, pi_zero_center_u, nm_arm = build_split_parallel_ladder_arm(
            name=name,
            inner_coord=hq_edge,
            outer_coord=arm_outer_end,
            axis=axis,
            root_col=array_col,
            material=arm_mat,
        )

        diag_obj, nm_diag = build_split_diagonal_arm(
            name=name,
            pad_mat=pad_mat,
            arm_end=arm_outer_end,
            dir_s=dir_s,
            axis=axis,
            pad_span=pad_span,
            last_rung_info=last_rung_info,
            root_col=array_col,
            material=diag_mat,
        )

        cam_obj, nm_cam = build_split_cam3_holder(
            name=name,
            pad_mat=pad_mat,
            c3_w=c3_w,
            c3_h=c3_h,
            c3_win_w=c3_win_w,
            c3_win_h=c3_win_h,
            cam3_holes=cam3_holes,
            dir_s=dir_s,
            axis=axis,
            pad_span=pad_span,
            root_col=array_col,
            material=cam_mat,
        )
        total_nm += nm_arm + nm_diag + nm_cam

        if is_exp:
            arm_shift = dir_s * EXPLODE_OFFSET_MM
            diag_shift = dir_s * (2.0 * EXPLODE_OFFSET_MM)
            cam_shift = dir_s * (3.0 * EXPLODE_OFFSET_MM)
            arm_obj.location = (arm_shift, 0.0, 0.0) if axis == 'X' else (0.0, arm_shift, 0.0)
            diag_obj.location = (diag_shift, 0.0, 0.0) if axis == 'X' else (0.0, diag_shift, 0.0)
            cam_obj.location = (cam_shift, 0.0, 0.0) if axis == 'X' else (0.0, cam_shift, 0.0)

        # Align Pi Zero 2 WH enclosure flat on the rear (+Z = BASE_THICKNESS) face of each arm
        enc_rot_z = 0.0 if axis == 'X' else 0.5 * math.pi
        shift_u = dir_s * EXPLODE_OFFSET_MM if is_exp else 0.0
        enc_loc = (
            (pi_zero_center_u + shift_u, 0.0, BASE_THICKNESS + enc_exp_z)
            if axis == 'X'
            else (0.0, pi_zero_center_u + shift_u, BASE_THICKNESS + enc_exp_z)
        )
        _, nm_e = build_pi_zero_enclosure(f"PiZero2WH_Enclosure_{name}", enc_col, mat_enc, enc_loc, enc_rot_z)
        total_nm += nm_e

    nm_hub = bake_boolean_object(hub_obj, hub_pos_col, hub_neg_col, "FaceScan_Center_HQ_Hub_Mesh")
    hub_obj.data.materials.append(hub_mat)
    total_nm += nm_hub

    # Rear Central Standoff Plate
    _, _, bp_outer_z, nm_cp = build_central_standoff_plate(plate_col, BASE_THICKNESS, plate_exp_z, mat_plate_a, mat_plate_b)
    total_nm += nm_cp

    # Central HQ Pi Zero 2 WH Enclosure seated on outer face of central standoff plate
    _, nm_ce = build_pi_zero_enclosure(
        "PiZero2WH_Enclosure_Center_HQ",
        enc_col,
        mat_enc,
        (0.0, 0.0, bp_outer_z + 2.0 * plate_exp_z + enc_exp_z),
        0.0,
    )
    total_nm += nm_ce

    print(
        f"[Combined Build Complete] Mode={DISPLAY_MODE} | "
        f"13 array parts (exact reference geometry) + 2 central standoff plate + 5 Pi Zero 2 WH enclosures | "
        f"Total non-manifold edges: {total_nm}"
    )


if __name__ == "__main__":
    build_combined_camera_array_with_enclosures()
    
    


import bpy
import bmesh
import math
from mathutils import Euler, Matrix, Vector

# ==============================================================================
# UNIFIED RASPBERRY PI CAMERA ARRAY + 3 FRONT RHOMBUS PLATES + REAR ENCLOSURE
# + SNUG FLAT-TOP PYRAMID SHROUDS + LARGE Ø36mm BALL JOINT + LIDLESS PI 5 CASE
# (BLENDER 3.x / 4.x / 5.x, bpy + bmesh, ALL UNITS IN MILLIMETERS)
# ==============================================================================

# ==============================================================================
# 1. USER PARAMETERS (ALL DIMENSIONS IN MILLIMETERS)
# ==============================================================================
DISPLAY_MODE = "ASSEMBLED"   # "ASSEMBLED" or "EXPLODED"
EXPLODE_OFFSET_MM = 15.0
APPLY_BOOLEANS = True
CIRCLE_SEGS = 48
ARC_SEGS = 12
SPHERE_SEGS = 48
SPHERE_RINGS = 24

ROOT_COLLECTION = "Combined_RPi_Array_Updated_All11"

# --- A. 13-Part Camera Array Parameters ---
CAMERA_SPACING_X = 160.0
CAMERA_SPACING_Y = 125.0
CAM3_YAW_DEG_X = 15.0
CAM3_PITCH_DEG_Y = 12.0
CAM3_ARC_Z_X = -22.0
CAM3_ARC_Z_Y = -13.0
KNEE_RUN_X = 20.0
KNEE_RUN_Y = 14.0

CAMERA_STANDOFF_H = 3.0
CAMERA_STANDOFF_WALL = 2.0

CAM3_W = 25.0
CAM3_H = 24.0
CAM3_PAD_OUTER_W = 36.0
CAM3_PAD_OUTER_H = 36.0
CAM3_CORNER_R = 2.0
CAM3_TOP_EDGE_INSET = 2.0
CAM3_SIDE_INSET = 2.0
CAM3_BOTTOM_REF = "FROM_TOP"
CAM3_BOTTOM_FROM_TOP = 14.5
CAM3_BOTTOM_FROM_BOTTOM = 9.5
CAM3_SCREW_CW_DEG = 90
MIRROR_LEFT_CAM3_FFC_INWARD = False

CAM3_M2_NOMINAL_DIA = 2.5
CAM3_SCREW_RADIAL_CLEARANCE = 0.00
CAM3_STANDOFF_H = CAMERA_STANDOFF_H
CAM3_SCREW_ID = CAM3_M2_NOMINAL_DIA + 2.0 * CAM3_SCREW_RADIAL_CLEARANCE
CAM3_STANDOFF_WALL = CAMERA_STANDOFF_WALL
CAM3_STANDOFF_OD = CAM3_SCREW_ID + 2.0 * CAM3_STANDOFF_WALL
CAM3_WINDOW_W = 13.6
CAM3_WINDOW_H = 12.6

ENABLE_CAM3_RIGHT_CORNER_HOLES = True
CAM3_CORNER_HOLE_DIA = 2.50
CAM3_CORNER_HOLE_EDGE_INSET = 3.0

HQ_W = 38.0
HQ_H = 38.0
HQ_CORNER_R = 0.0
HQ_EDGE_INSET = 4.0
HQ_M25_NOMINAL_DIA = 2.5
HQ_SCREW_RADIAL_CLEARANCE = 0.00
HQ_STANDOFF_H = CAMERA_STANDOFF_H
HQ_SCREW_ID = HQ_M25_NOMINAL_DIA + 2.0 * HQ_SCREW_RADIAL_CLEARANCE
HQ_STANDOFF_WALL = CAMERA_STANDOFF_WALL
HQ_STANDOFF_OD = HQ_SCREW_ID + 2.0 * HQ_STANDOFF_WALL
HQ_WINDOW_W = 22.0
HQ_WINDOW_H = 22.0

BASE_THICKNESS = 4.0
LADDER_OUTER_W = 36.0
LADDER_RAIL_W = 3.0
LADDER_FLUSH_RUNG_LEN = 7.0
LADDER_FILL_DEPTH = BASE_THICKNESS

PI_ZERO_LENGTH = 65.0
PI_ZERO_WIDTH = 30.0
PI_ZERO_CORNER_INSET = 3.5
PI_ZERO_PITCH_ALONG = PI_ZERO_LENGTH - 2.0 * PI_ZERO_CORNER_INSET   # 58.00 mm
PI_ZERO_PITCH_ACROSS = PI_ZERO_WIDTH - 2.0 * PI_ZERO_CORNER_INSET   # 23.00 mm
ARM_PI_ZERO_HOLE_DIA = 2.75

LAP_RUNG_WIDTH = LADDER_OUTER_W
CENTER_LAP_RUNG_LEN = 7.0
CAM3_LAP_RUNG_LEN = 7.0
DIAGONAL_BASE_FILL_LEN = 5.0
LAP_JOINT_THICKNESS = 2.0
JOINT_SCREW_HOLE_DIA = 2.50

ENABLE_RAIL_STIFFENER_RIBS = False
RAIL_STIFFENER_H = 3.5
RAIL_STIFFENER_SIDE = "-Z"
SCREW_HOLES_THROUGH_BASE = True

# --- B. Rear Central Standoff Plate ---
CP_PLATE_THICK = 2.0
CP_STANDOFF_H = 10.0
CP_BP_LEN = 67.50
CP_BP_WID = 32.50
CP_BP_CORNER_R = 4.25
CP_BP_HOLE_DIA = 3.00
CP_PIN_RECESS_LEN = 50.80
CP_PIN_RECESS_WID = 5.10
CP_PIN_RECESS_DEPTH = 0.50

CP_CROSS_SPAN_X = 53.0
CP_CROSS_BAR_Y = 10.0
CP_END_BAR_X = 8.0
CP_END_BAR_Y = 34.0
CP_OUTER_HOLE_X = 22.50
CP_OUTER_HOLE_Y = 11.50
CP_OUTER_HOLE_DIA = 2.50

CP_POST_OD = 5.20
CP_HOLLOW_ID = 5.20
CP_HOLLOW_OD = 9.20
CP_SLEEVE_ID = 9.20
CP_SLEEVE_OD = 13.20

# --- C. Pi Zero 2 WH Enclosure ---
PI_PCB_LEN = 65.0
PI_PCB_WID = 30.0
PI_PCB_THICK = 1.6
PI_CORNER_R = 3.0
ENC_CLEARANCE_XY = 0.25
ENC_WALL = 2.0
ENC_OUTER_LEN = PI_PCB_LEN + 2.0 * (ENC_CLEARANCE_XY + ENC_WALL)   # 69.50 mm
ENC_OUTER_WID = PI_PCB_WID + 2.0 * (ENC_CLEARANCE_XY + ENC_WALL)   # 34.50 mm
ENC_OUTER_R = PI_CORNER_R + ENC_CLEARANCE_XY + ENC_WALL            # 5.25 mm
ENC_CAVITY_H = 8.0
ENC_ROOF_T = 2.0
ENC_TOTAL_H = ENC_CAVITY_H + ENC_ROOF_T                            # 10.00 mm
ENC_STANDOFF_OD = 5.50
ENC_STANDOFF_ID = 2.75

GPIO_CUT_X = (-25.8, 25.8)
GPIO_CUT_Y = (8.4, 15.25)
MEM_CUT_X = (-13.5, 4.5)
MEM_CUT_Y = (-9.0, 9.0)

PORTS_NEG_Y = [
    ("MiniHDMI", -20.1, 11.2, 3.2),
    ("USB_Data",   8.9,  7.5, 2.65),
    ("USB_Power", 21.5,  7.5, 2.65),
]
PORT_TOP_REDUCTION = 0.5
PORT_OVERHANG_T = 0.5
PORT_MICROSD = (1.9, 12.0, 1.85)
PORT_CSI     = (0.0, 16.9, 2.50)

# --- D. Flat-Top Pyramid Shroud Parameters (Steps 2, 3, 4 & 11 Snug Fit) ---
SHROUD_WALL_T = 2.0
SHROUD_SNUG_CLEARANCE = 0.15       # Step 11: Tight slip fit against Pi Zero 2 WH enclosure exterior
SHROUD_TOP_TAPER_XY = 4.0          # Subtle inward taper while keeping snug interior base
SHROUD_LEG_WIDTH = 10.0
SHROUD_CLEARANCE_PAD = 1.0         # Rear shell cutout clearance margin
CENTER_SHROUD_H = 14.0             # Z = 18.0..32.0 mm
ARM_SHROUD_H = 14.0                # Z = 4.0..18.0 mm
SHROUD_CEILING_T = 2.0

# --- E. Three Front Rhombus Plates (Steps 1, 5, 6, 8) ---
INNER_CUTOUT_DIAG_X = 112.0
INNER_CUTOUT_DIAG_Y = 76.0
INNER_CUTOUT_CORNER_R = 8.0

LAP_INNER_MID_DIAG_X = 152.0
LAP_INNER_MID_DIAG_Y = 116.0
LAP_INNER_MID_CORNER_R = 12.0

MIDDLE_BODY_DIAG_X = 202.0
MIDDLE_BODY_DIAG_Y = 166.0
MIDDLE_BODY_CORNER_R = 16.0

OUTER_BODY_DIAG_X = 252.0
OUTER_BODY_DIAG_Y = 216.0
OUTER_BODY_CORNER_R = 12.0         # Step 1: Rounded corners on outer rhombus

PLATE_THICKNESS = 4.0
OVERHANG_WIDTH = 5.0
OVERHANG_THICKNESS = 2.0

# Step 5: Middle rhombus raised perimeter wall REMOVED
# Step 6 & 7: M2.5 hex nut recesses on Outer rhombus edges & aligned rear shell holes
M25_SCREW_DIA = 2.50
M25_HEX_AF = 5.00
HEX_RECESS_DEPTH = 1.60
OUTER_EDGE_HOLE_INSET = 4.0

SCREW_HOLE_DIA = 3.00
HEX_NUT_DIA = 5.00
INNER_HEX_ON_FRONT = False
MIDDLE_OVERHANG_ON_FRONT = False
MIDDLE_HEX_ON_FRONT = False
OUTER_HEX_ON_FRONT = False

# Step 8: Inter-leg raised edges (height = BASE_THICKNESS = 4.0 mm)
INTER_LEG_EDGE_H = BASE_THICKNESS
INTER_LEG_EDGE_T = 2.0
SLIT_Y_MIN = 18.0
SLIT_Y_MAX = 20.0
INNER_SLIT_X_START = 46.0
INNER_SLIT_X_END = 59.0
MIDDLE_SLIT_X_START = 63.0
MIDDLE_SLIT_X_END = 83.0
OUTER_SLIT_X_START = 87.0
OUTER_SLIT_X_END = 107.0

# --- F. Rear Rhombus Enclosure Shell + 10 mm Raised Rim (Steps 1, 7, 9, 10) ---
REAR_RHOMBUS_EXPAND_OUTWARD = 5.0
SHELL_WALL_T = 2.5
SHELL_ROOF_T = 2.5
TOP_CLEARANCE_Z = 4.0
CENTER_ENC_TOP_Z = 28.0
CAVITY_HEIGHT = CENTER_ENC_TOP_Z + TOP_CLEARANCE_Z   # 32.0 mm
SHELL_TOTAL_H = CAVITY_HEIGHT + SHELL_ROOF_T         # 34.5 mm
REAR_TAPER_INSET = 10.0
REAR_TAPER_START_Z = 14.0

# Step 10: Rectangular rounded-corner side cutouts at upright/diagonal wall junction
SIDE_CUT_H = 10.0
SIDE_CUT_LEN_FRACTION = 0.50       # Roughly half of each side length
SIDE_CUT_CORNER_R = 2.0
SIDE_CUT_DEPTH = 24.0              # Deep enough to cleanly pierce tapered + upright wall

ARM_CUTOUT_W = 37.0
ARM_CUTOUT_H = 15.0

STANDOFF_CUT_MARGIN = 5.0
CUTOUT_LEN = CP_BP_LEN + 2.0 * STANDOFF_CUT_MARGIN   # 77.50 mm
CUTOUT_WID = CP_BP_WID + 2.0 * STANDOFF_CUT_MARGIN   # 42.50 mm
CUTOUT_R = CP_BP_CORNER_R + STANDOFF_CUT_MARGIN      # 9.25 mm

RAISED_RIM_H = 10.0
RAISED_RIM_WALL_W = 8.0
RIM_SCREW_HOLE_DIA = 3.00
RIM_OUTER_LEN = CUTOUT_LEN + 2.0 * RAISED_RIM_WALL_W # 93.50 mm
RIM_OUTER_WID = CUTOUT_WID + 2.0 * RAISED_RIM_WALL_W # 58.50 mm
RIM_OUTER_R = CUTOUT_R + RAISED_RIM_WALL_W           # 17.25 mm
RIM_HOLE_COORDS = [
    ( (CUTOUT_LEN + RAISED_RIM_WALL_W) / 2.0, 0.0),
    (-(CUTOUT_LEN + RAISED_RIM_WALL_W) / 2.0, 0.0),
    (0.0,  (CUTOUT_WID + RAISED_RIM_WALL_W) / 2.0),
    (0.0, -(CUTOUT_WID + RAISED_RIM_WALL_W) / 2.0),
]

# --- G. Large Ø36 mm Moveable Ball Joint ---
BALL_ADAPTER_THICK = 5.0
BALL_NECK_LEN = 14.0
BALL_NECK_DIA = 18.0
BALL_DIA = 36.0
BALL_SOCKET_CLEARANCE = 0.30
BALL_SOCKET_WALL = 5.0
BALL_PINCH_SLOT_W = 2.4
BALL_CABLE_BORE_DIA = 10.0
BALL_SOCKET_WRAP_DROP = 6.0

RIM_TOP_Z = SHELL_TOTAL_H + RAISED_RIM_H                            # 44.50 mm
ADAPTER_TOP_Z = RIM_TOP_Z + BALL_ADAPTER_THICK                      # 49.50 mm
BALL_CENTER_Z = ADAPTER_TOP_Z + BALL_NECK_LEN + (BALL_DIA * 0.5)    # 81.50 mm
SOCKET_INNER_R = (BALL_DIA * 0.5) + BALL_SOCKET_CLEARANCE           # 18.30 mm
SOCKET_OUTER_R = SOCKET_INNER_R + BALL_SOCKET_WALL                  # 23.30 mm
SHROUD_BACK_Z = BALL_CENTER_Z + SOCKET_OUTER_R - 1.5                # 103.30 mm

# --- H. 5" Touch Display 2 + Lidless Stock Raspberry Pi 5 Case ---
DISP5_TOL = 0.40
DISP5_WALL = 3.00
DISP5_POCKET_W = 143.40 + DISP5_TOL
DISP5_POCKET_H = 91.46 + DISP5_TOL
DISP5_ACTIVE_W = 111.40
DISP5_ACTIVE_H = 63.10
DISP5_GLASS_T = 6.50
DISP5_CRADLE_D = 16.50

PI5_STOCK_CASE_LEN = 98.50
PI5_STOCK_CASE_WID = 70.30
PI5_STOCK_CASE_NO_LID_H = 27.50
PI5_CASE_CLEARANCE_XY = 3.00
PI5_CABLE_HEADROOM_Z = 8.50

SHROUD_CAVITY_W = PI5_STOCK_CASE_LEN + 2.0 * PI5_CASE_CLEARANCE_XY
SHROUD_CAVITY_H = PI5_STOCK_CASE_WID + 2.0 * PI5_CASE_CLEARANCE_XY
SHROUD_CAVITY_D = PI5_STOCK_CASE_NO_LID_H + PI5_CABLE_HEADROOM_Z
SHROUD_REAR_WALL_T = 3.50
SHROUD_DEPTH = SHROUD_CAVITY_D + SHROUD_REAR_WALL_T

DISP5_OUTER_W = DISP5_POCKET_W + (DISP5_WALL * 2.0) + 8.0
DISP5_OUTER_H = DISP5_POCKET_H + (DISP5_WALL * 2.0) + 8.0
DISP5_CORNER_R = 5.0
DISP5_M3_HOLE_DIA = 3.20
DISP5_M3_INSET = 6.50


# ==============================================================================
# 2. SHARED GEOMETRY & BOOLEAN HELPERS
# ==============================================================================
def setup_millimeter_scene():
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 0.001
    scene.unit_settings.length_unit = 'MILLIMETERS'
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                for space in area.spaces:
                    if space.type == 'VIEW_3D':
                        space.clip_start = 0.1
                        space.clip_end = 5000.0


def reset_collection(name):
    if bpy.context.object and bpy.context.object.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')

    def _delete_col(col):
        for sub in list(col.children):
            _delete_col(sub)
        for obj in list(col.objects):
            m = obj.data if obj.type == 'MESH' else None
            bpy.data.objects.remove(obj, do_unlink=True)
            if m and m.users == 0:
                bpy.data.meshes.remove(m)
        bpy.data.collections.remove(col)

    if name in bpy.data.collections:
        _delete_col(bpy.data.collections[name])

    new_col = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(new_col)
    return new_col


def cleanup_collection(col):
    if col is None:
        return
    for obj in list(col.objects):
        m = obj.data if obj.type == 'MESH' else None
        bpy.data.objects.remove(obj, do_unlink=True)
        if m and m.users == 0:
            bpy.data.meshes.remove(m)
    bpy.data.collections.remove(col)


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


def _normalize(vx, vy):
    length = math.hypot(vx, vy)
    return (vx / length, vy / length)


def rounded_rect_pts_2d(cx, cy, width, height, corner_r, corner_segs=ARC_SEGS):
    hw, hh = width * 0.5, height * 0.5
    r = max(0.0, min(corner_r, hw - 0.01, hh - 0.01))
    if r <= 1e-5:
        return [(cx + hw, cy + hh), (cx - hw, cy + hh), (cx - hw, cy - hh), (cx + hw, cy - hh)]
    corners = [
        (cx + hw - r, cy + hh - r, 0.0, math.pi * 0.5),
        (cx - hw + r, cy + hh - r, math.pi * 0.5, math.pi),
        (cx - hw + r, cy - hh + r, math.pi, math.pi * 1.5),
        (cx + hw - r, cy - hh + r, math.pi * 1.5, math.pi * 2.0),
    ]
    pts = []
    for acx, acy, a0, a1 in corners:
        for i in range(corner_segs + 1):
            ang = a0 + (a1 - a0) * (i / corner_segs)
            px, py = acx + r * math.cos(ang), acy + r * math.sin(ang)
            if not pts or abs(px - pts[-1][0]) > 1e-6 or abs(py - pts[-1][1]) > 1e-6:
                pts.append((px, py))
    if len(pts) > 1 and abs(pts[0][0] - pts[-1][0]) < 1e-6 and abs(pts[0][1] - pts[-1][1]) < 1e-6:
        pts.pop()
    return pts


def rounded_rhombus_pts_2d(diag_x, diag_y, corner_r, arc_segs=ARC_SEGS):
    hx, hy = 0.5 * diag_x, 0.5 * diag_y
    verts = [(hx, 0.0), (0.0, hy), (-hx, 0.0), (0.0, -hy)]
    if corner_r <= 1e-5:
        return verts
    pts = []
    n = len(verts)
    for i in range(n):
        vx, vy = verts[i]
        px, py = verts[(i - 1) % n]
        nx, ny = verts[(i + 1) % n]
        u_prev = _normalize(px - vx, py - vy)
        u_next = _normalize(nx - vx, ny - vy)
        dot = max(-0.999999, min(0.999999, u_prev[0] * u_next[0] + u_prev[1] * u_next[1]))
        half_theta = 0.5 * math.acos(dot)
        edge_len = min(math.hypot(px - vx, py - vy), math.hypot(nx - vx, ny - vy))
        r = min(corner_r, 0.45 * edge_len * math.tan(half_theta))
        dist_tangent = r / math.tan(half_theta)
        dist_center = r / math.sin(half_theta)
        bisector = _normalize(u_prev[0] + u_next[0], u_prev[1] + u_next[1])
        cx = vx + bisector[0] * dist_center
        cy = vy + bisector[1] * dist_center
        t0 = (vx + u_prev[0] * dist_tangent, vy + u_prev[1] * dist_tangent)
        t1 = (vx + u_next[0] * dist_tangent, vy + u_next[1] * dist_tangent)
        a0 = math.atan2(t0[1] - cy, t0[0] - cx)
        a1 = math.atan2(t1[1] - cy, t1[0] - cx)
        while a1 < a0:
            a1 += 2.0 * math.pi
        for s in range(arc_segs + 1):
            ang = a0 + (a1 - a0) * (s / arc_segs)
            qx, qy = cx + r * math.cos(ang), cy + r * math.sin(ang)
            if not pts or abs(qx - pts[-1][0]) > 1e-6 or abs(qy - pts[-1][1]) > 1e-6:
                pts.append((qx, qy))
    if len(pts) > 1 and abs(pts[0][0] - pts[-1][0]) < 1e-6 and abs(pts[0][1] - pts[-1][1]) < 1e-6:
        pts.pop()
    return pts


def offset_rhombus_diags(diag_x, diag_y, offset_perp):
    hx, hy = 0.5 * diag_x, 0.5 * diag_y
    edge_len = math.hypot(hx, hy)
    return (
        2.0 * (hx + offset_perp * edge_len / hy),
        2.0 * (hy + offset_perp * edge_len / hx),
    )


def get_rhombus_edge_holes(diag_x, diag_y):
    hx, hy = 0.5 * diag_x, 0.5 * diag_y
    verts = [(hx, 0.0), (0.0, hy), (-hx, 0.0), (0.0, -hy)]
    holes = []
    for i in range(4):
        x0, y0 = verts[i]
        x1, y1 = verts[(i + 1) % 4]
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        ang_deg = math.degrees(math.atan2(y1 - y0, x1 - x0))
        holes.append((mx, my, ang_deg))
    return holes


def regular_hex_pts_2d(cx, cy, across_flats, rot_deg=0.0):
    circum_r = across_flats / math.sqrt(3.0)
    base_rad = math.radians(rot_deg)
    return [
        (
            cx + circum_r * math.cos(base_rad + math.radians(60.0 * i + 30.0)),
            cy + circum_r * math.sin(base_rad + math.radians(60.0 * i + 30.0)),
        )
        for i in range(6)
    ]


def rect_2d(x0, x1, y0, y1):
    return [(x1, y1), (x0, y1), (x0, y0), (x1, y0)]


def circle_pts_2d(cx, cy, radius, segs=CIRCLE_SEGS):
    return [
        (cx + radius * math.cos(2.0 * math.pi * i / segs), cy + radius * math.sin(2.0 * math.pi * i / segs))
        for i in range(segs)
    ]


def create_prism_object(name, pts_2d, z_bottom, height, collection, transform_mat=None):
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
    if transform_mat is not None:
        bmesh.ops.transform(bm, matrix=transform_mat, verts=bm.verts[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def create_box(name, x0, x1, y0, y1, z0, z1, col):
    if z1 < z0:
        z0, z1 = z1, z0
    return create_prism_object(name, rect_2d(x0, x1, y0, y1), z0, z1 - z0, col)


def create_cylinder(name, cx, cy, r, z0, z1, col, segs=CIRCLE_SEGS):
    if z1 < z0:
        z0, z1 = z1, z0
    return create_prism_object(name, circle_pts_2d(cx, cy, r, segs), z0, z1 - z0, col)


def create_lofted_sections_object(name, sections, collection):
    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()
    rings = [[bm.verts.new(pt) for pt in sec] for sec in sections]
    n = len(rings[0])
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    for r_idx in range(len(rings) - 1):
        ra, rb = rings[r_idx], rings[r_idx + 1]
        for i in range(n):
            j = (i + 1) % n
            bm.faces.new([ra[i], ra[j], rb[j], rb[i]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def create_lofted_prism_object(name, ring_specs, col):
    sections = [[(x, y, z) for (x, y) in pts] for (pts, z) in ring_specs]
    return create_lofted_sections_object(name, sections, col)


def create_uv_sphere(name, center_xyz, radius, col, segs=SPHERE_SEGS, rings=SPHERE_RINGS):
    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=segs, v_segments=rings, radius=radius)
    bmesh.ops.translate(bm, verts=bm.verts[:], vec=Vector(center_xyz))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    col.objects.link(obj)
    return obj


def set_exact_boolean(mod):
    if hasattr(mod, "solver"):
        solvers = {item.identifier for item in mod.bl_rna.properties["solver"].enum_items}
        if "EXACT" in solvers:
            mod.solver = "EXACT"
    if hasattr(mod, "use_self"):
        mod.use_self = True


def bake_boolean_object(target_obj, pos_col, neg_col, mesh_name):
    if pos_col is not None and len(pos_col.objects) > 0:
        mod_u = target_obj.modifiers.new(name="1_Union", type='BOOLEAN')
        mod_u.operation = 'UNION'
        mod_u.operand_type = 'COLLECTION'
        mod_u.collection = pos_col
        set_exact_boolean(mod_u)

    if neg_col is not None and len(neg_col.objects) > 0:
        mod_d = target_obj.modifiers.new(name="2_Diff", type='BOOLEAN')
        mod_d.operation = 'DIFFERENCE'
        mod_d.operand_type = 'COLLECTION'
        mod_d.collection = neg_col
        set_exact_boolean(mod_d)

    if not APPLY_BOOLEANS:
        return 0

    bpy.context.view_layer.update()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = target_obj.evaluated_get(depsgraph)
    baked_mesh = bpy.data.meshes.new_from_object(eval_obj)
    baked_mesh.name = mesh_name

    bm_clean = bmesh.new()
    bm_clean.from_mesh(baked_mesh)
    bmesh.ops.remove_doubles(bm_clean, verts=bm_clean.verts[:], dist=1e-4)
    bmesh.ops.recalc_face_normals(bm_clean, faces=bm_clean.faces[:])
    non_manifold = sum(1 for e in bm_clean.edges if not e.is_manifold)
    bm_clean.to_mesh(baked_mesh)
    bm_clean.free()
    baked_mesh.update()

    old_mesh = target_obj.data
    target_obj.modifiers.clear()
    target_obj.data = baked_mesh
    if old_mesh and old_mesh.users == 0:
        bpy.data.meshes.remove(old_mesh)

    cleanup_collection(pos_col)
    cleanup_collection(neg_col)
    return non_manifold


def make_temp_pair(parent_col, prefix):
    p = bpy.data.collections.new(f"_TmpPos_{prefix}")
    n = bpy.data.collections.new(f"_TmpNeg_{prefix}")
    parent_col.children.link(p)
    parent_col.children.link(n)
    return p, n


def add_overhang_hex_holes(prefix, holes, z_lip_bot, lip_h, hex_on_front, neg_col, hole_dia=SCREW_HOLE_DIA, hex_af=HEX_NUT_DIA):
    for idx, (cx, cy, edge_ang) in enumerate(holes, start=1):
        create_prism_object(
            f"{prefix}_Bore_{idx}",
            circle_pts_2d(cx, cy, 0.5 * hole_dia),
            z_lip_bot - 0.5,
            lip_h + 1.0,
            neg_col,
        )
        hex_z0 = (z_lip_bot - 0.05) if hex_on_front else (z_lip_bot + lip_h - HEX_RECESS_DEPTH)
        create_prism_object(
            f"{prefix}_Hex_{idx}",
            regular_hex_pts_2d(cx, cy, hex_af, rot_deg=edge_ang),
            hex_z0,
            HEX_RECESS_DEPTH + 0.05,
            neg_col,
        )


def get_arm_rung_hole_offsets():
    hy = PI_ZERO_PITCH_ACROSS / 2.0
    return (-hy, hy)


def rotate_2d_clockwise(x, y, cw_deg):
    rad = math.radians(cw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return (x * c + y * s, -x * s + y * c)


def get_cam3_station_spec(cw_deg=CAM3_SCREW_CW_DEG):
    cw = cw_deg % 360
    sx = (CAM3_W / 2.0) - CAM3_SIDE_INSET
    top_y = (CAM3_H / 2.0) - CAM3_TOP_EDGE_INSET
    bot_y = -(CAM3_H / 2.0) + CAM3_BOTTOM_FROM_BOTTOM if CAM3_BOTTOM_REF.upper() == "FROM_BOTTOM" else (CAM3_H / 2.0) - CAM3_BOTTOM_FROM_TOP
    base_holes = [(-sx, top_y), (sx, top_y), (-sx, bot_y), (sx, bot_y)]
    rot_holes = [rotate_2d_clockwise(dx, dy, cw) for (dx, dy) in base_holes]
    if cw in (90, 270):
        return CAM3_PAD_OUTER_W, CAM3_PAD_OUTER_H, CAM3_WINDOW_H, CAM3_WINDOW_W, rot_holes
    return CAM3_PAD_OUTER_W, CAM3_PAD_OUTER_H, CAM3_WINDOW_W, CAM3_WINDOW_H, rot_holes


def get_hq_hole_offsets():
    sx = (HQ_W / 2.0) - HQ_EDGE_INSET
    sy = (HQ_H / 2.0) - HQ_EDGE_INSET
    return [(-sx, -sy), (sx, -sy), (-sx, sy), (sx, sy)]


def make_station_matrix(cx, cy, cz, rx_deg=0.0, ry_deg=0.0):
    rot = Euler((math.radians(rx_deg), math.radians(ry_deg), 0.0), 'XYZ').to_matrix().to_4x4()
    return Matrix.Translation((cx, cy, cz)) @ rot


def lerp_vec(p0, p1, t):
    return tuple(p0[i] + (p1[i] - p0[i]) * t for i in range(3))


# ==============================================================================
# 3. CAMERA ARRAY, STANDOFF PLATE, PI ZERO 2 WH ENCLOSURES & SNUG SHROUDS
# ==============================================================================
def add_camera_station(label, station_mat, width, height, corner_r, hole_offsets, standoff_h, standoff_od, screw_id, win_w, win_h, pos_target_col, neg_target_col, return_base_separately=False):
    pad_pts = rounded_rect_pts_2d(0.0, 0.0, width, height, corner_r)
    base_col = pos_target_col[0] if return_base_separately else pos_target_col[1]
    base_obj = create_prism_object(f"{label}_BasePad", pad_pts, 0.0, BASE_THICKNESS, base_col, transform_mat=station_mat)
    win_pts = rounded_rect_pts_2d(0.0, 0.0, win_w, win_h, corner_r=1.5, corner_segs=8)
    create_prism_object(f"{label}_CenterCutout", win_pts, -1.0, BASE_THICKNESS + 2.0, neg_target_col, transform_mat=station_mat)
    bore_z0 = -standoff_h - 1.0
    bore_h = (BASE_THICKNESS + standoff_h + 2.0) if SCREW_HOLES_THROUGH_BASE else (standoff_h + 1.5)
    for idx, (dx, dy) in enumerate(hole_offsets, start=1):
        create_prism_object(f"{label}_Standoff_{idx}", circle_pts_2d(dx, dy, standoff_od / 2.0), -standoff_h, standoff_h + BASE_THICKNESS, pos_target_col[1], transform_mat=station_mat)
        create_prism_object(f"{label}_ScrewBore_{idx}", circle_pts_2d(dx, dy, screw_id / 2.0), bore_z0, bore_h, neg_target_col, transform_mat=station_mat)
    return base_obj


def add_arm_rung_holes(label, tag, axis, mount_mid, neg_col, hole_dia, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0, transform_mat=None):
    for s_idx, perp_off in enumerate(get_arm_rung_hole_offsets(), start=1):
        hx, hy = (mount_mid, perp_off) if axis == 'X' else (perp_off, mount_mid)
        create_prism_object(f"{label}_{tag}_Hole_{s_idx}", circle_pts_2d(hx, hy, hole_dia / 2.0), z_bot, z_top - z_bot, neg_col, transform_mat=transform_mat)


def add_center_square_lap_rung(label, hq_edge, dir_s, axis, hub_pos_col, hub_neg_col):
    u_in = hq_edge - dir_s * 1.5
    u_out = hq_edge + dir_s * CENTER_LAP_RUNG_LEN
    seg_len, seg_mid = abs(u_out - u_in), 0.5 * (u_in + u_out)
    pts = rounded_rect_pts_2d(seg_mid, 0.0, seg_len, LAP_RUNG_WIDTH, 0.0) if axis == 'X' else rounded_rect_pts_2d(0.0, seg_mid, LAP_RUNG_WIDTH, seg_len, 0.0)
    create_prism_object(f"{label}_CenterLapRung", pts, LAP_JOINT_THICKNESS, BASE_THICKNESS - LAP_JOINT_THICKNESS, hub_pos_col)
    add_arm_rung_holes(label, "CenterLap", axis, hq_edge + dir_s * 0.5 * CENTER_LAP_RUNG_LEN, hub_neg_col, JOINT_SCREW_HOLE_DIA, LAP_JOINT_THICKNESS - 1.0, BASE_THICKNESS + 1.0)


def build_split_parallel_ladder_arm(name, inner_coord, outer_coord, axis, root_col, material):
    pos_col, neg_col = make_temp_pair(root_col, f"{name}_Arm")
    dir_s = 1.0 if outer_coord >= inner_coord else -1.0
    inner_u0, inner_u1 = inner_coord, inner_coord + dir_s * CENTER_LAP_RUNG_LEN
    outer_u1, outer_u0 = outer_coord, outer_coord - dir_s * LADDER_FLUSH_RUNG_LEN
    inner_mid, outer_mid = 0.5 * (inner_u0 + inner_u1), 0.5 * (outer_u0 + outer_u1)
    rail_span, rail_mid = abs(outer_u0 - inner_u1), 0.5 * (inner_u1 + outer_u0)
    rail_offset = 0.5 * (LADDER_OUTER_W - LADDER_RAIL_W)
    cross_span = (LADDER_OUTER_W - 2.0 * LADDER_RAIL_W) + 2.0

    arm_obj = None
    for side_idx, sign in enumerate((-1.0, 1.0), start=1):
        perp_pos = sign * rail_offset
        pts = rounded_rect_pts_2d(rail_mid, perp_pos, rail_span, LADDER_RAIL_W, 0.0) if axis == 'X' else rounded_rect_pts_2d(perp_pos, rail_mid, LADDER_RAIL_W, rail_span, 0.0)
        rail_obj = create_prism_object(f"{name}_Rail_{side_idx}", pts, 0.0, BASE_THICKNESS, root_col if side_idx == 1 else pos_col)
        if side_idx == 1:
            arm_obj = rail_obj
            arm_obj.name = f"{name}_ParallelArm"
        for end_tag, weld_u in (("InnerWeld", inner_u1 + dir_s * 0.5), ("OuterWeld", outer_u0 - dir_s * 0.5)):
            wpts = rounded_rect_pts_2d(weld_u, perp_pos, 1.5, LADDER_RAIL_W, 0.0) if axis == 'X' else rounded_rect_pts_2d(perp_pos, weld_u, LADDER_RAIL_W, 1.5, 0.0)
            create_prism_object(f"{name}_{end_tag}_{side_idx}", wpts, 0.0, LAP_JOINT_THICKNESS, pos_col)

    in_pts = rounded_rect_pts_2d(inner_mid, 0.0, CENTER_LAP_RUNG_LEN, LAP_RUNG_WIDTH, 0.0) if axis == 'X' else rounded_rect_pts_2d(0.0, inner_mid, LAP_RUNG_WIDTH, CENTER_LAP_RUNG_LEN, 0.0)
    create_prism_object(f"{name}_InnerLapRung", in_pts, 0.0, LAP_JOINT_THICKNESS, pos_col)
    add_arm_rung_holes(name, "InnerLap", axis, inner_mid, neg_col, JOINT_SCREW_HOLE_DIA)

    out_pts = rounded_rect_pts_2d(outer_mid, 0.0, LADDER_FLUSH_RUNG_LEN, LAP_RUNG_WIDTH, 0.0) if axis == 'X' else rounded_rect_pts_2d(0.0, outer_mid, LAP_RUNG_WIDTH, LADDER_FLUSH_RUNG_LEN, 0.0)
    create_prism_object(f"{name}_OuterLapRung", out_pts, 0.0, LAP_JOINT_THICKNESS, pos_col)
    add_arm_rung_holes(name, "OuterLap", axis, outer_mid, neg_col, JOINT_SCREW_HOLE_DIA)

    interior_clear = abs(outer_u0 - inner_u1)
    if interior_clear >= (PI_ZERO_PITCH_ALONG + LADDER_FLUSH_RUNG_LEN + 4.0):
        int_mid = 0.5 * (inner_u1 + outer_u0)
        rung_centers = [int_mid - dir_s * (PI_ZERO_PITCH_ALONG / 2.0), int_mid + dir_s * (PI_ZERO_PITCH_ALONG / 2.0)]
    else:
        rung_centers = [inner_mid + dir_s * PI_ZERO_PITCH_ALONG]
    pi_zero_center_u = 0.5 * (rung_centers[0] + rung_centers[-1]) if len(rung_centers) == 2 else (inner_mid + dir_s * 0.5 * PI_ZERO_PITCH_ALONG)

    for r_idx, r_mid in enumerate(rung_centers, start=1):
        f_pts = rounded_rect_pts_2d(r_mid, 0.0, LADDER_FLUSH_RUNG_LEN, cross_span, 0.0) if axis == 'X' else rounded_rect_pts_2d(0.0, r_mid, cross_span, LADDER_FLUSH_RUNG_LEN, 0.0)
        create_prism_object(f"{name}_PiZeroRung_{r_idx}", f_pts, 0.0, LADDER_FILL_DEPTH, pos_col)
        add_arm_rung_holes(name, f"PiZeroRung{r_idx}", axis, r_mid, neg_col, ARM_PI_ZERO_HOLE_DIA)

    nm = bake_boolean_object(arm_obj, pos_col, neg_col, f"{name}_ParallelArm_Mesh")
    arm_obj.data.materials.append(material)
    return arm_obj, (outer_u0, outer_u1, outer_mid), pi_zero_center_u, nm


def build_split_diagonal_arm(name, pad_mat, arm_end, dir_s, axis, pad_span, last_rung_info, root_col, material):
    pos_col, neg_col = make_temp_pair(root_col, f"{name}_Diag")
    rail_offset = 0.5 * (LADDER_OUTER_W - LADDER_RAIL_W)
    half_rw, half_full_w = 0.5 * LADDER_RAIL_W, 0.5 * LAP_RUNG_WIDTH
    u_pad_edge = -dir_s * (pad_span / 2.0)
    u_lap_start = -dir_s * (pad_span / 2.0 + CAM3_LAP_RUNG_LEN)
    u_lap_mid = 0.5 * (u_lap_start + u_pad_edge)

    def flat_sec(u, p0, p1, z0=0.0, z1=BASE_THICKNESS):
        return [(u, p0, z0), (u, p1, z0), (u, p1, z1), (u, p0, z1)] if axis == 'X' else [(p0, u, z0), (p1, u, z0), (p1, u, z1), (p0, u, z1)]

    def tilted_sec(local_u, p0, p1, z0=0.0, z1=BASE_THICKNESS):
        loc_pts = [(local_u, p0, z0), (local_u, p1, z0), (local_u, p1, z1), (local_u, p0, z1)] if axis == 'X' else [(p0, local_u, z0), (p1, local_u, z0), (p1, local_u, z1), (p0, local_u, z1)]
        return [tuple(pad_mat @ Vector(pt)) for pt in loc_pts]

    diag_obj = None
    for side_idx, sign in enumerate((-1.0, 1.0), start=1):
        p0, p1 = sign * rail_offset - half_rw, sign * rail_offset + half_rw
        rail_obj = create_lofted_sections_object(f"{name}_DiagRail_{side_idx}", [flat_sec(arm_end, p0, p1), tilted_sec(u_lap_start, p0, p1)], root_col if side_idx == 1 else pos_col)
        if side_idx == 1:
            diag_obj = rail_obj
            diag_obj.name = f"{name}_DiagonalArm"
        sec_r0 = flat_sec(arm_end, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        sec_r1 = tilted_sec(u_lap_start, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        create_lofted_sections_object(f"{name}_OuterRailWeld_{side_idx}", [[lerp_vec(a, b, 0.85) for a, b in zip(sec_r0, sec_r1)], sec_r1, tilted_sec(u_lap_start + dir_s * 1.0, p0, p1, 0.0, LAP_JOINT_THICKNESS)], pos_col)

    diag_len = max(1e-3, (Vector(tilted_sec(u_lap_start, 0.0, 0.0)[0]) - Vector(flat_sec(arm_end, 0.0, 0.0)[0])).length)
    t_base = min(0.85, DIAGONAL_BASE_FILL_LEN / diag_len)
    sec_base_0 = flat_sec(arm_end, -half_full_w, half_full_w, 0.0, BASE_THICKNESS)
    sec_base_1 = tilted_sec(u_lap_start, -half_full_w, half_full_w, 0.0, BASE_THICKNESS)
    create_lofted_sections_object(f"{name}_DiagonalBase", [sec_base_0, [lerp_vec(a, b, t_base) for a, b in zip(sec_base_0, sec_base_1)]], pos_col)

    mount_u0, mount_u1, mount_mid = last_rung_info
    lap_u_in = mount_u0 if abs(mount_u0 - arm_end) > abs(mount_u1 - arm_end) else mount_u1
    sec_lap_mid = flat_sec(arm_end, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    sec_lap_tilted = tilted_sec(u_lap_start, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    create_lofted_sections_object(f"{name}_InnerLapRung", [flat_sec(lap_u_in, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS), sec_lap_mid, [lerp_vec(a, b, 0.35 * t_base) for a, b in zip(sec_lap_mid, sec_lap_tilted)]], pos_col)
    add_arm_rung_holes(name, "InnerDiagLap", axis, mount_mid, neg_col, JOINT_SCREW_HOLE_DIA, LAP_JOINT_THICKNESS - 1.0, BASE_THICKNESS + 1.0)

    out_pts = rounded_rect_pts_2d(u_lap_mid, 0.0, CAM3_LAP_RUNG_LEN, LAP_RUNG_WIDTH, 0.0) if axis == 'X' else rounded_rect_pts_2d(0.0, u_lap_mid, LAP_RUNG_WIDTH, CAM3_LAP_RUNG_LEN, 0.0)
    create_prism_object(f"{name}_OuterLapRung", out_pts, 0.0, LAP_JOINT_THICKNESS, pos_col, transform_mat=pad_mat)
    add_arm_rung_holes(name, "OuterDiagLap", axis, u_lap_mid, neg_col, JOINT_SCREW_HOLE_DIA, -1.0, BASE_THICKNESS + 1.0, transform_mat=pad_mat)

    nm = bake_boolean_object(diag_obj, pos_col, neg_col, f"{name}_DiagonalArm_Mesh")
    diag_obj.data.materials.append(material)
    return diag_obj, nm


def build_split_cam3_holder(name, pad_mat, c3_w, c3_h, c3_win_w, c3_win_h, cam3_holes, dir_s, axis, pad_span, root_col, material):
    pos_col, neg_col = make_temp_pair(root_col, f"{name}_Cam")
    cam_obj = add_camera_station(name, pad_mat, c3_w, c3_h, CAM3_CORNER_R, cam3_holes, CAM3_STANDOFF_H, CAM3_STANDOFF_OD, CAM3_SCREW_ID, c3_win_w, c3_win_h, (root_col, pos_col), neg_col, True)
    cam_obj.name = f"{name}_Cam3Holder"

    if ENABLE_CAM3_RIGHT_CORNER_HOLES:
        cx_right = (c3_w / 2.0) - CAM3_CORNER_HOLE_EDGE_INSET
        cy_edge = (c3_h / 2.0) - CAM3_CORNER_HOLE_EDGE_INSET
        for tag, hx, hy in (("TopRight", cx_right, cy_edge), ("BottomRight", cx_right, -cy_edge)):
            create_prism_object(f"{name}_CornerHole_{tag}", circle_pts_2d(hx, hy, CAM3_CORNER_HOLE_DIA / 2.0), -1.0, BASE_THICKNESS + 2.0, neg_col, transform_mat=pad_mat)

    u_pad_edge = -dir_s * (pad_span / 2.0)
    u_lap_start = -dir_s * (pad_span / 2.0 + CAM3_LAP_RUNG_LEN)
    u_weld_in = u_pad_edge + dir_s * 1.5
    seg_len, seg_mid, hole_mid = abs(u_weld_in - u_lap_start), 0.5 * (u_weld_in + u_lap_start), 0.5 * (u_lap_start + u_pad_edge)
    pts = rounded_rect_pts_2d(seg_mid, 0.0, seg_len, LAP_RUNG_WIDTH, 0.0) if axis == 'X' else rounded_rect_pts_2d(0.0, seg_mid, LAP_RUNG_WIDTH, seg_len, 0.0)
    create_prism_object(f"{name}_Cam3LapRung", pts, LAP_JOINT_THICKNESS, BASE_THICKNESS - LAP_JOINT_THICKNESS, pos_col, transform_mat=pad_mat)
    add_arm_rung_holes(name, "Cam3Lap", axis, hole_mid, neg_col, JOINT_SCREW_HOLE_DIA, LAP_JOINT_THICKNESS - 1.0, BASE_THICKNESS + 1.0, transform_mat=pad_mat)

    nm = bake_boolean_object(cam_obj, pos_col, neg_col, f"{name}_Cam3Holder_Mesh")
    cam_obj.data.materials.append(material)
    return cam_obj, nm


def build_central_standoff_plate(col, z_base, explode_z, mat_cross, mat_bp):
    p2_pos, p2_neg = make_temp_pair(col, "CentralPart2")
    hx, hy, ha = 0.5 * CP_CROSS_SPAN_X, 0.5 * CP_END_BAR_Y, 0.5 * CP_CROSS_BAR_Y
    ix = hx - CP_END_BAR_X
    cross_pts = [(hx, hy), (ix, hy), (ix, ha), (-ix, ha), (-ix, hy), (-hx, hy), (-hx, -hy), (-ix, -hy), (-ix, -ha), (ix, -ha), (ix, -hy), (hx, -hy)]
    part2 = create_prism_object("Part2_Crossbar_With_HollowStandoff", cross_pts, 0.0, CP_PLATE_THICK, col)
    for sx in (-1, 1):
        for sy in (-1, 1):
            create_cylinder(f"CP2_Hole_{sx}_{sy}", sx * CP_OUTER_HOLE_X, sy * CP_OUTER_HOLE_Y, 0.5 * CP_OUTER_HOLE_DIA, -1.0, CP_PLATE_THICK + 1.0, p2_neg)
    create_cylinder("CP2_HollowOuter", 0.0, 0.0, 0.5 * CP_HOLLOW_OD, CP_PLATE_THICK - 0.2, CP_PLATE_THICK + CP_STANDOFF_H, p2_pos)
    create_cylinder("CP2_HollowInner", 0.0, 0.0, 0.5 * CP_HOLLOW_ID, CP_PLATE_THICK - 0.5, CP_PLATE_THICK + CP_STANDOFF_H + 1.0, p2_neg)
    nm2 = bake_boolean_object(part2, p2_pos, p2_neg, "Part2_Crossbar_With_HollowStandoff_Mesh")
    part2.data.materials.append(mat_cross)
    part2.location = Vector((0.0, 0.0, z_base + explode_z))

    p1_pos, p1_neg = make_temp_pair(col, "CentralPart1")
    z_bp_top = CP_PLATE_THICK + CP_STANDOFF_H + CP_PLATE_THICK
    z_bp_bot = z_bp_top - CP_PLATE_THICK
    part1 = create_prism_object("Part1_Backplate_With_ConcentricStandoff", rounded_rect_pts_2d(0.0, 0.0, CP_BP_LEN, CP_BP_WID, CP_BP_CORNER_R), z_bp_bot, CP_PLATE_THICK, col)
    for sx in (-1, 1):
        for sy in (-1, 1):
            create_cylinder(f"CP1_Hole_{sx}_{sy}", sx * 0.5 * PI_ZERO_PITCH_ALONG, sy * 0.5 * PI_ZERO_PITCH_ACROSS, 0.5 * CP_BP_HOLE_DIA, z_bp_bot - 1.0, z_bp_top + 1.0, p1_neg)
    rec_y1 = 0.5 * CP_BP_WID - 1.0
    create_box("CP1_GPIO_Recess", -0.5 * CP_PIN_RECESS_LEN, 0.5 * CP_PIN_RECESS_LEN, rec_y1 - CP_PIN_RECESS_WID, rec_y1, z_bp_top - CP_PIN_RECESS_DEPTH, z_bp_top + 0.5, p1_neg)
    create_cylinder("CP1_InnerPost", 0.0, 0.0, 0.5 * CP_POST_OD, CP_PLATE_THICK, z_bp_bot + 0.2, p1_pos)
    create_cylinder("CP1_OuterSleeve", 0.0, 0.0, 0.5 * CP_SLEEVE_OD, CP_PLATE_THICK, z_bp_bot + 0.2, p1_pos)
    create_cylinder("CP1_OuterSleeveBore", 0.0, 0.0, 0.5 * CP_SLEEVE_ID, CP_PLATE_THICK - 0.5, z_bp_bot - 0.05, p1_neg)
    nm1 = bake_boolean_object(part1, p1_pos, p1_neg, "Part1_Backplate_With_ConcentricStandoff_Mesh")
    part1.data.materials.append(mat_bp)
    part1.location = Vector((0.0, 0.0, z_base + 2.0 * explode_z))
    return part2, part1, z_base + z_bp_top, nm1 + nm2


def build_pi_zero_enclosure(name, col, mat, location, rot_z_rad=0.0):
    pos, neg = make_temp_pair(col, name)
    outer = create_prism_object(name, rounded_rect_pts_2d(0.0, 0.0, ENC_OUTER_LEN, ENC_OUTER_WID, ENC_OUTER_R), 0.0, ENC_TOTAL_H, col)
    cav_len, cav_wid = PI_PCB_LEN + 2.0 * ENC_CLEARANCE_XY, PI_PCB_WID + 2.0 * ENC_CLEARANCE_XY
    create_prism_object(f"{name}_Cavity", rounded_rect_pts_2d(0.0, 0.0, cav_len, cav_wid, PI_CORNER_R + ENC_CLEARANCE_XY), -0.5, ENC_CAVITY_H + 0.5, neg)
    hx, hy = 0.5 * PI_ZERO_PITCH_ALONG, 0.5 * PI_ZERO_PITCH_ACROSS
    for sx in (-1, 1):
        for sy in (-1, 1):
            create_cylinder(f"{name}_SO_{sx}_{sy}", sx * hx, sy * hy, 0.5 * ENC_STANDOFF_OD, PI_PCB_THICK, ENC_CAVITY_H + 0.2, pos)
            create_cylinder(f"{name}_Bore_{sx}_{sy}", sx * hx, sy * hy, 0.5 * ENC_STANDOFF_ID, PI_PCB_THICK - 0.5, ENC_TOTAL_H + 1.0, neg)
    create_box(f"{name}_CutGPIO", GPIO_CUT_X[0], GPIO_CUT_X[1], GPIO_CUT_Y[0], GPIO_CUT_Y[1], ENC_CAVITY_H - 0.5, ENC_TOTAL_H + 1.0, neg)
    create_box(f"{name}_CutMem", MEM_CUT_X[0], MEM_CUT_X[1], MEM_CUT_Y[0], MEM_CUT_Y[1], ENC_CAVITY_H - 0.5, ENC_TOTAL_H + 1.0, neg)
    y_outer, y_inner = -0.5 * ENC_OUTER_WID - 1.0, -0.5 * cav_wid + 0.5
    for p_name, px, pw, ph in PORTS_NEG_Y:
        top_z = ph + PI_PCB_THICK - PORT_TOP_REDUCTION
        create_box(f"{name}_Port_{p_name}", px - 0.5 * pw, px + 0.5 * pw, y_outer, y_inner, -0.5, top_z, neg)
        create_box(f"{name}_PortOH_{p_name}", px - 0.5 * pw - PORT_OVERHANG_T, px + 0.5 * pw + PORT_OVERHANG_T, y_outer, -0.5 * cav_wid - 0.5 * ENC_WALL, -0.5, top_z + PORT_OVERHANG_T, neg)
    sd_y, sd_w, sd_h = PORT_MICROSD
    create_box(f"{name}_MicroSD", -0.5 * ENC_OUTER_LEN - 1.0, -0.5 * cav_len + 0.5, sd_y - 0.5 * sd_w, sd_y + 0.5 * sd_w, -0.5, sd_h + PI_PCB_THICK, neg)
    csi_y, csi_w, csi_h = PORT_CSI
    create_box(f"{name}_CSI", 0.5 * cav_len - 0.5, 0.5 * ENC_OUTER_LEN + 1.0, csi_y - 0.5 * csi_w, csi_y + 0.5 * csi_w, -0.5, csi_h + PI_PCB_THICK, neg)
    nm = bake_boolean_object(outer, pos, neg, f"{name}_Mesh")
    outer.data.materials.append(mat)
    outer.location = Vector(location)
    outer.rotation_euler = Euler((0.0, 0.0, rot_z_rad), 'XYZ')
    return outer, nm


def build_flat_top_pyramid_shroud(name, col, mat, location, z_height, rot_z_rad=0.0):
    """
    Steps 2, 3, 4 & 11: Clean flat-top pyramid shroud (solid uninterrupted ceiling)
    sized to fit snugly onto the exterior of the Pi Zero 2 WH enclosure.
    """
    _, neg_col = make_temp_pair(col, name)

    # Step 11: Snug inner base matching ENC_OUTER_LEN / ENC_OUTER_WID + SHROUD_SNUG_CLEARANCE
    in_base_l = ENC_OUTER_LEN + 2.0 * SHROUD_SNUG_CLEARANCE
    in_base_w = ENC_OUTER_WID + 2.0 * SHROUD_SNUG_CLEARANCE
    base_l = in_base_l + 2.0 * SHROUD_WALL_T
    base_w = in_base_w + 2.0 * SHROUD_WALL_T

    top_l = base_l - 2.0 * SHROUD_TOP_TAPER_XY
    top_w = base_w - 2.0 * SHROUD_TOP_TAPER_XY
    in_top_l = top_l - 2.0 * SHROUD_WALL_T
    in_top_w = top_w - 2.0 * SHROUD_WALL_T

    in_r = ENC_OUTER_R + SHROUD_SNUG_CLEARANCE
    out_r = in_r + SHROUD_WALL_T

    shroud = create_lofted_prism_object(
        name,
        [
            (rounded_rect_pts_2d(0.0, 0.0, base_l, base_w, out_r), 0.0),
            (rounded_rect_pts_2d(0.0, 0.0, base_l, base_w, out_r), ENC_TOTAL_H),   # Straight snug collar around Pi Zero 2 WH unit
            (rounded_rect_pts_2d(0.0, 0.0, top_l, top_w, max(2.5, out_r - 2.0)), z_height),
        ],
        col,
    )

    create_lofted_prism_object(
        f"{name}_Cavity",
        [
            (rounded_rect_pts_2d(0.0, 0.0, in_base_l, in_base_w, in_r), -0.5),
            (rounded_rect_pts_2d(0.0, 0.0, in_base_l, in_base_w, in_r), ENC_TOTAL_H),
            (rounded_rect_pts_2d(0.0, 0.0, in_top_l, in_top_w, max(1.5, in_r - 2.0)), z_height - SHROUD_CEILING_T),
        ],
        neg_col,
    )

    # Side arches leaving 4 sturdy corner legs
    arch_h = z_height - SHROUD_CEILING_T - 2.0
    if arch_h > 2.0:
        side_l = max(10.0, in_base_l - 2.0 * SHROUD_LEG_WIDTH)
        side_w = max(8.0, in_base_w - 2.0 * SHROUD_LEG_WIDTH)
        create_box(f"{name}_SideOpen_X", -side_l * 0.5, side_l * 0.5, -base_w * 0.6, base_w * 0.6, -0.5, arch_h, neg_col)
        create_box(f"{name}_SideOpen_Y", -base_l * 0.6, base_l * 0.6, -side_w * 0.5, side_w * 0.5, -0.5, arch_h, neg_col)

    nm = bake_boolean_object(shroud, None, neg_col, f"{name}_Mesh")
    shroud.data.materials.append(mat)
    shroud.location = Vector(location)
    shroud.rotation_euler = Euler((0.0, 0.0, rot_z_rad), 'XYZ')
    return shroud, (base_l, base_w, top_l, top_w), nm


# ==============================================================================
# 4. THREE FRONT RHOMBUS PLATES (STEPS 1, 5, 6, 8)
# ==============================================================================
def build_three_rhombus_plates(root_col):
    inner_mat = get_or_create_material("Inner_Rhombus_Mat", (0.18, 0.42, 0.68, 1.0))
    middle_mat = get_or_create_material("Middle_Rhombus_Mat", (0.20, 0.24, 0.29, 1.0))
    outer_mat = get_or_create_material("Outer_Rhombus_Mat", (0.28, 0.34, 0.26, 1.0))
    z_bot = -PLATE_THICKNESS

    lap_im_od_x, lap_im_od_y = offset_rhombus_diags(LAP_INNER_MID_DIAG_X, LAP_INNER_MID_DIAG_Y, OVERHANG_WIDTH)
    lap_im_mid_x, lap_im_mid_y = offset_rhombus_diags(LAP_INNER_MID_DIAG_X, LAP_INNER_MID_DIAG_Y, 0.5 * OVERHANG_WIDTH)
    lap_mo_od_x, lap_mo_od_y = offset_rhombus_diags(MIDDLE_BODY_DIAG_X, MIDDLE_BODY_DIAG_Y, OVERHANG_WIDTH)
    lap_mo_mid_x, lap_mo_mid_y = offset_rhombus_diags(MIDDLE_BODY_DIAG_X, MIDDLE_BODY_DIAG_Y, 0.5 * OVERHANG_WIDTH)

    lap_im_holes = get_rhombus_edge_holes(lap_im_mid_x, lap_im_mid_y)
    lap_mo_holes = get_rhombus_edge_holes(lap_mo_mid_x, lap_mo_mid_y)

    outer_edge_diag_x, outer_edge_diag_y = offset_rhombus_diags(OUTER_BODY_DIAG_X, OUTER_BODY_DIAG_Y, -OUTER_EDGE_HOLE_INSET)
    outer_edge_holes = get_rhombus_edge_holes(outer_edge_diag_x, outer_edge_diag_y)

    def _add_inter_leg_edges(prefix, x_start, x_end, pos_col):
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                x0, x1 = sorted((sx * x_start, sx * x_end))
                y0, y1 = sorted((sy * SLIT_Y_MIN, sy * (SLIT_Y_MIN + INTER_LEG_EDGE_T)))
                create_box(f"{prefix}_EdgeX_{int(sx)}_{int(sy)}", x0, x1, y0, y1, -0.1, INTER_LEG_EDGE_H, pos_col)
                create_box(f"{prefix}_EdgeY_{int(sx)}_{int(sy)}", y0, y1, x0, x1, -0.1, INTER_LEG_EDGE_H, pos_col)

    in_pos, in_neg = make_temp_pair(root_col, "FrontInner")
    inner_obj = create_prism_object("Front_Plate_Inner_Rhombus", rounded_rhombus_pts_2d(LAP_INNER_MID_DIAG_X, LAP_INNER_MID_DIAG_Y, LAP_INNER_MID_CORNER_R), z_bot, PLATE_THICKNESS, root_col)
    create_prism_object("Inner_Overhang_Lip", rounded_rhombus_pts_2d(lap_im_od_x, lap_im_od_y, LAP_INNER_MID_CORNER_R + OVERHANG_WIDTH), z_bot, OVERHANG_THICKNESS, in_pos)
    _add_inter_leg_edges("Inner", INNER_SLIT_X_START, INNER_SLIT_X_END, in_pos)
    create_prism_object("Cut_Inner_HQ_Clearance", rounded_rhombus_pts_2d(INNER_CUTOUT_DIAG_X, INNER_CUTOUT_DIAG_Y, INNER_CUTOUT_CORNER_R), z_bot - 1.0, PLATE_THICKNESS + 2.0, in_neg)
    add_overhang_hex_holes("InnerHole", lap_im_holes, z_bot, OVERHANG_THICKNESS, INNER_HEX_ON_FRONT, in_neg)
    nm_in = bake_boolean_object(inner_obj, in_pos, in_neg, "Front_Plate_Inner_Rhombus_Mesh")
    inner_obj.data.materials.append(inner_mat)

    mid_pos, mid_neg = make_temp_pair(root_col, "FrontMiddle")
    middle_obj = create_prism_object("Front_Plate_Middle_Rhombus", rounded_rhombus_pts_2d(MIDDLE_BODY_DIAG_X, MIDDLE_BODY_DIAG_Y, MIDDLE_BODY_CORNER_R), z_bot, PLATE_THICKNESS, root_col)
    mid_lip_z0 = z_bot if MIDDLE_OVERHANG_ON_FRONT else (0.0 - OVERHANG_THICKNESS)
    create_prism_object("Middle_Outer_Overhang_Lip", rounded_rhombus_pts_2d(lap_mo_od_x, lap_mo_od_y, MIDDLE_BODY_CORNER_R + OVERHANG_WIDTH), mid_lip_z0, OVERHANG_THICKNESS, mid_pos)
    _add_inter_leg_edges("Middle", MIDDLE_SLIT_X_START, MIDDLE_SLIT_X_END, mid_pos)
    create_prism_object("Cut_Middle_Inner_Lap", rounded_rhombus_pts_2d(LAP_INNER_MID_DIAG_X, LAP_INNER_MID_DIAG_Y, LAP_INNER_MID_CORNER_R), z_bot - 1.0, PLATE_THICKNESS + INTER_LEG_EDGE_H + 2.0, mid_neg)
    create_prism_object("Cut_Middle_Lap_Recess", rounded_rhombus_pts_2d(lap_im_od_x, lap_im_od_y, LAP_INNER_MID_CORNER_R + OVERHANG_WIDTH), z_bot - 0.5, OVERHANG_THICKNESS + 0.5, mid_neg)
    add_overhang_hex_holes("MiddleInnerLapHole", lap_im_holes, 0.0 - OVERHANG_THICKNESS, OVERHANG_THICKNESS, MIDDLE_HEX_ON_FRONT, mid_neg)
    add_overhang_hex_holes("MiddleOuterLipHole", lap_mo_holes, mid_lip_z0, OVERHANG_THICKNESS, MIDDLE_HEX_ON_FRONT, mid_neg)
    nm_mid = bake_boolean_object(middle_obj, mid_pos, mid_neg, "Front_Plate_Middle_Rhombus_Mesh")
    middle_obj.data.materials.append(middle_mat)

    out_pos, out_neg = make_temp_pair(root_col, "FrontOuter")
    outer_obj = create_prism_object("Front_Plate_Outer_Rhombus", rounded_rhombus_pts_2d(OUTER_BODY_DIAG_X, OUTER_BODY_DIAG_Y, OUTER_BODY_CORNER_R), z_bot, PLATE_THICKNESS, root_col)
    _add_inter_leg_edges("Outer", OUTER_SLIT_X_START, OUTER_SLIT_X_END, out_pos)
    create_prism_object("Cut_Outer_Center_Opening", rounded_rhombus_pts_2d(MIDDLE_BODY_DIAG_X, MIDDLE_BODY_DIAG_Y, MIDDLE_BODY_CORNER_R), z_bot - 1.0, PLATE_THICKNESS + 2.0, out_neg)
    create_prism_object("Cut_Outer_Inner_Lap_Shelf", rounded_rhombus_pts_2d(lap_mo_od_x, lap_mo_od_y, MIDDLE_BODY_CORNER_R + OVERHANG_WIDTH), 0.0 - OVERHANG_THICKNESS, OVERHANG_THICKNESS + 0.5, out_neg)
    add_overhang_hex_holes("OuterLapHole", lap_mo_holes, z_bot, OVERHANG_THICKNESS, OUTER_HEX_ON_FRONT, out_neg)
    add_overhang_hex_holes("OuterEdgeM25", outer_edge_holes, z_bot, PLATE_THICKNESS, OUTER_HEX_ON_FRONT, out_neg, hole_dia=M25_SCREW_DIA, hex_af=M25_HEX_AF)
    nm_out = bake_boolean_object(outer_obj, out_pos, out_neg, "Front_Plate_Outer_Rhombus_Mesh")
    outer_obj.data.materials.append(outer_mat)

    return inner_obj, middle_obj, outer_obj, outer_edge_holes, (nm_in + nm_mid + nm_out)


# ==============================================================================
# 5. REAR RHOMBUS ENCLOSURE (WITH STEP 10 SIDE CUTOUTS) + BALL JOINT + PI 5 MOUNT
# ==============================================================================
def build_rear_rhombus_enclosure(root_col, mat, outer_edge_holes, arm_shroud_cutouts):
    pos_col, neg_col = make_temp_pair(root_col, "RearShell")
    out_dx, out_dy = offset_rhombus_diags(OUTER_BODY_DIAG_X, OUTER_BODY_DIAG_Y, REAR_RHOMBUS_EXPAND_OUTWARD)
    top_dx, top_dy = offset_rhombus_diags(out_dx, out_dy, -REAR_TAPER_INSET)

    outer_bot_pts = rounded_rhombus_pts_2d(out_dx, out_dy, OUTER_BODY_CORNER_R + REAR_RHOMBUS_EXPAND_OUTWARD)
    outer_top_pts = rounded_rhombus_pts_2d(top_dx, top_dy, max(4.0, OUTER_BODY_CORNER_R))

    shell = create_lofted_prism_object(
        "Rear_Rhombus_Back_Enclosure_Shell",
        [(outer_bot_pts, 0.0), (outer_bot_pts, REAR_TAPER_START_Z), (outer_top_pts, SHELL_TOTAL_H)],
        root_col,
    )

    rim_pts = rounded_rect_pts_2d(0.0, 0.0, RIM_OUTER_LEN, RIM_OUTER_WID, RIM_OUTER_R)
    create_prism_object("Add_Raised_Rim", rim_pts, SHELL_TOTAL_H - 0.5, RAISED_RIM_H + 0.5, pos_col)

    in_dx, in_dy = offset_rhombus_diags(out_dx, out_dy, -SHELL_WALL_T)
    in_top_dx, in_top_dy = offset_rhombus_diags(top_dx, top_dy, -SHELL_WALL_T)
    inner_bot_pts = rounded_rhombus_pts_2d(in_dx, in_dy, max(4.0, OUTER_BODY_CORNER_R + REAR_RHOMBUS_EXPAND_OUTWARD - SHELL_WALL_T))
    inner_top_pts = rounded_rhombus_pts_2d(in_top_dx, in_top_dy, max(3.0, OUTER_BODY_CORNER_R - SHELL_WALL_T))
    create_lofted_prism_object("Cut_Interior_Cavity", [(inner_bot_pts, -0.5), (inner_bot_pts, REAR_TAPER_START_Z), (inner_top_pts, CAVITY_HEIGHT)], neg_col)

    arm_len = max(out_dx, out_dy) * 0.65
    create_box("Cut_Arm_PX", 0.0, arm_len, -ARM_CUTOUT_W * 0.5, ARM_CUTOUT_W * 0.5, -0.5, ARM_CUTOUT_H, neg_col)
    create_box("Cut_Arm_NX", -arm_len, 0.0, -ARM_CUTOUT_W * 0.5, ARM_CUTOUT_W * 0.5, -0.5, ARM_CUTOUT_H, neg_col)
    create_box("Cut_Arm_PY", -ARM_CUTOUT_W * 0.5, ARM_CUTOUT_W * 0.5, 0.0, arm_len, -0.5, ARM_CUTOUT_H, neg_col)
    create_box("Cut_Arm_NY", -ARM_CUTOUT_W * 0.5, ARM_CUTOUT_W * 0.5, -arm_len, 0.0, -0.5, ARM_CUTOUT_H, neg_col)

    # Step 9: Ceiling clearance cutouts for the 4 arm flat-top pyramid shrouds
    for idx, (cx, cy, sx, sy, sz_top) in enumerate(arm_shroud_cutouts, start=1):
        create_box(f"Cut_Shroud_Clearance_{idx}", cx - 0.5 * sx, cx + 0.5 * sx, cy - 0.5 * sy, cy + 0.5 * sy, -0.5, sz_top, neg_col)

    # Step 10: Rectangular rounded-corner side cutouts at upright/diagonal wall junction
    side_len = math.hypot(0.5 * out_dx, 0.5 * out_dy)
    cut_w = side_len * SIDE_CUT_LEN_FRACTION
    cut_pts_local = rounded_rect_pts_2d(0.0, 0.0, cut_w, SIDE_CUT_H, SIDE_CUT_CORNER_R)
    for idx, (mx, my, edge_ang_deg) in enumerate(get_rhombus_edge_holes(out_dx, out_dy), start=1):
        rot_z = Matrix.Rotation(math.radians(edge_ang_deg), 4, 'Z')
        rot_x = Matrix.Rotation(math.radians(90.0), 4, 'X')
        xform = Matrix.Translation((mx, my, REAR_TAPER_START_Z)) @ rot_z @ rot_x
        create_prism_object(
            f"Cut_Rear_SideWindow_{idx}",
            cut_pts_local,
            -0.5 * SIDE_CUT_DEPTH,
            SIDE_CUT_DEPTH,
            neg_col,
            transform_mat=xform,
        )

    # Step 7: 4x Ø2.50 mm screw holes aligned with outer rhombus edge hex recesses
    for i, (hx, hy, _) in enumerate(outer_edge_holes, start=1):
        create_cylinder(f"Cut_OuterEdge_M25_{i}", hx, hy, 0.5 * M25_SCREW_DIA, -1.0, SHELL_TOTAL_H + 1.0, neg_col)

    create_prism_object("Cut_Central_Standoff_Opening", rounded_rect_pts_2d(0.0, 0.0, CUTOUT_LEN, CUTOUT_WID, CUTOUT_R), CAVITY_HEIGHT - 1.0, RIM_TOP_Z - CAVITY_HEIGHT + 2.0, neg_col)
    for i, (hx, hy) in enumerate(RIM_HOLE_COORDS, start=1):
        create_cylinder(f"Cut_Rim_Hole_{i}", hx, hy, 0.5 * RIM_SCREW_HOLE_DIA, CAVITY_HEIGHT - 1.0, RIM_TOP_Z + 1.0, neg_col)

    nm = bake_boolean_object(shell, pos_col, neg_col, "Rear_Rhombus_Back_Enclosure_Shell_Mesh")
    shell.data.materials.append(mat)
    return shell, nm


def build_ball_joint_adapter(root_col, mat):
    pos_col, neg_col = make_temp_pair(root_col, "BallAdapter")
    adapter = create_prism_object("BallJoint_Rhombus_Adapter_Plate", rounded_rect_pts_2d(0.0, 0.0, RIM_OUTER_LEN, RIM_OUTER_WID, RIM_OUTER_R), RIM_TOP_Z, BALL_ADAPTER_THICK, root_col)
    create_cylinder("Add_Neck", 0.0, 0.0, 0.5 * BALL_NECK_DIA, ADAPTER_TOP_Z - 1.0, BALL_CENTER_Z - 4.0, pos_col)
    create_uv_sphere("Add_Large_Ball", (0.0, 0.0, BALL_CENTER_Z), 0.5 * BALL_DIA, pos_col)
    create_cylinder("Cut_Cable_Bore", 0.0, 0.0, 0.5 * BALL_CABLE_BORE_DIA, RIM_TOP_Z - 1.0, BALL_CENTER_Z + BALL_DIA, neg_col)
    for i, (hx, hy) in enumerate(RIM_HOLE_COORDS, start=1):
        create_cylinder(f"Cut_Adapter_Hole_{i}", hx, hy, 0.5 * RIM_SCREW_HOLE_DIA, RIM_TOP_Z - 1.0, ADAPTER_TOP_Z + 1.0, neg_col)
    nm = bake_boolean_object(adapter, pos_col, neg_col, "BallJoint_Rhombus_Adapter_Plate_Mesh")
    adapter.data.materials.append(mat)
    return adapter, nm


def build_pi5_stock_case_shroud_with_socket(root_col, mat):
    pos_col, neg_col = make_temp_pair(root_col, "Pi5Shroud")
    shroud_front_z = SHROUD_BACK_Z + SHROUD_DEPTH
    shroud = create_prism_object("Pi5_StockCase_Rear_Shroud_With_BallSocket", rounded_rect_pts_2d(0.0, 0.0, DISP5_OUTER_W, DISP5_OUTER_H, DISP5_CORNER_R), SHROUD_BACK_Z, SHROUD_DEPTH, root_col)
    create_uv_sphere("Add_Socket_Outer", (0.0, 0.0, BALL_CENTER_Z), SOCKET_OUTER_R, pos_col)
    create_cylinder("Add_Socket_Stem", 0.0, 0.0, SOCKET_OUTER_R * 0.85, BALL_CENTER_Z, SHROUD_BACK_Z + 1.5, pos_col)
    create_uv_sphere("Cut_Socket_Inner", (0.0, 0.0, BALL_CENTER_Z), SOCKET_INNER_R, neg_col)
    create_box("Cut_Socket_Entry_Trim", -SOCKET_OUTER_R - 2.0, SOCKET_OUTER_R + 2.0, -SOCKET_OUTER_R - 2.0, SOCKET_OUTER_R + 2.0, BALL_CENTER_Z - SOCKET_OUTER_R - 4.0, BALL_CENTER_Z - BALL_SOCKET_WRAP_DROP, neg_col)
    create_box("Cut_Slot_X", -SOCKET_OUTER_R - 2.0, SOCKET_OUTER_R + 2.0, -BALL_PINCH_SLOT_W * 0.5, BALL_PINCH_SLOT_W * 0.5, BALL_CENTER_Z - SOCKET_OUTER_R - 1.0, BALL_CENTER_Z + 4.0, neg_col)
    create_box("Cut_Slot_Y", -BALL_PINCH_SLOT_W * 0.5, BALL_PINCH_SLOT_W * 0.5, -SOCKET_OUTER_R - 2.0, SOCKET_OUTER_R + 2.0, BALL_CENTER_Z - SOCKET_OUTER_R - 1.0, BALL_CENTER_Z + 4.0, neg_col)
    create_cylinder("Cut_Shroud_Cable_Bore", 0.0, 0.0, 0.5 * BALL_CABLE_BORE_DIA, BALL_CENTER_Z, SHROUD_BACK_Z + SHROUD_REAR_WALL_T + 1.0, neg_col)
    create_prism_object("Cut_StockPi5_Cavity", rounded_rect_pts_2d(0.0, 0.0, SHROUD_CAVITY_W, SHROUD_CAVITY_H, 4.0), SHROUD_BACK_Z + SHROUD_REAR_WALL_T, SHROUD_DEPTH - SHROUD_REAR_WALL_T + 0.5, neg_col)
    create_box("Cut_Lateral_Cable_Relief", -DISP5_POCKET_W * 0.5 + 3.0, DISP5_POCKET_W * 0.5 - 3.0, -DISP5_POCKET_H * 0.5 + 10.0, DISP5_POCKET_H * 0.5 - 10.0, SHROUD_BACK_Z + SHROUD_REAR_WALL_T + 8.0, shroud_front_z + 0.5, neg_col)
    port_z0, port_z1 = SHROUD_BACK_Z + SHROUD_REAR_WALL_T + 2.0, shroud_front_z - 10.0
    create_box("Cut_Port_PY", -38.0, 38.0, DISP5_OUTER_H * 0.5 - 20.0, DISP5_OUTER_H * 0.5 + 2.0, port_z0, port_z1, neg_col)
    create_box("Cut_Port_NY", -38.0, 38.0, -DISP5_OUTER_H * 0.5 - 2.0, -DISP5_OUTER_H * 0.5 + 20.0, port_z0, port_z1, neg_col)
    create_box("Cut_Port_PX", DISP5_OUTER_W * 0.5 - 30.0, DISP5_OUTER_W * 0.5 + 2.0, -28.0, 28.0, port_z0, port_z1, neg_col)
    create_box("Cut_Port_NX", -DISP5_OUTER_W * 0.5 - 2.0, -DISP5_OUTER_W * 0.5 + 30.0, -28.0, 28.0, port_z0, port_z1, neg_col)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            create_cylinder(f"Cut_Shroud_M3_{sx}_{sy}", sx * (DISP5_OUTER_W * 0.5 - DISP5_M3_INSET), sy * (DISP5_OUTER_H * 0.5 - DISP5_M3_INSET), 0.5 * DISP5_M3_HOLE_DIA, SHROUD_BACK_Z - 1.0, shroud_front_z + 1.0, neg_col)
    nm = bake_boolean_object(shroud, pos_col, neg_col, "Pi5_StockCase_Rear_Shroud_With_BallSocket_Mesh")
    shroud.data.materials.append(mat)
    return shroud, nm


def build_display5_front_cradle(root_col, mat):
    _, neg_col = make_temp_pair(root_col, "Disp5Cradle")
    cradle_z0 = SHROUD_BACK_Z + SHROUD_DEPTH
    cradle_z1 = cradle_z0 + DISP5_CRADLE_D
    cradle = create_prism_object("Pi5_Touch2_Front_Display_Cradle", rounded_rect_pts_2d(0.0, 0.0, DISP5_OUTER_W, DISP5_OUTER_H, DISP5_CORNER_R), cradle_z0, DISP5_CRADLE_D, root_col)
    create_box("Cut_Active_Viewport", -DISP5_ACTIVE_W * 0.5, DISP5_ACTIVE_W * 0.5, -DISP5_ACTIVE_H * 0.5, DISP5_ACTIVE_H * 0.5, cradle_z0 - 1.0, cradle_z1 + 1.0, neg_col)
    create_box("Cut_Display_Pocket", -DISP5_POCKET_W * 0.5, DISP5_POCKET_W * 0.5, -DISP5_POCKET_H * 0.5, DISP5_POCKET_H * 0.5, cradle_z0 - 0.5, cradle_z1 - 2.0, neg_col)
    create_box("Cut_Open_Rear_Bay", -61.0, 61.0, -38.0, 38.0, cradle_z0 - 0.5, cradle_z1 - 2.0 - DISP5_GLASS_T, neg_col)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            create_cylinder(f"Cut_Cradle_M3_{sx}_{sy}", sx * (DISP5_OUTER_W * 0.5 - DISP5_M3_INSET), sy * (DISP5_OUTER_H * 0.5 - DISP5_M3_INSET), 0.5 * DISP5_M3_HOLE_DIA, cradle_z0 - 1.0, cradle_z1 + 1.0, neg_col)
    nm = bake_boolean_object(cradle, None, neg_col, "Pi5_Touch2_Front_Display_Cradle_Mesh")
    cradle.data.materials.append(mat)
    return cradle, nm


# ==============================================================================
# 6. MAIN UNIFIED EXECUTION
# ==============================================================================
def build_all():
    setup_millimeter_scene()
    root_col = reset_collection(ROOT_COLLECTION)

    array_col = bpy.data.collections.new("01_Camera_Array_13Part")
    plate_col = bpy.data.collections.new("02_Central_Standoff_Plate")
    enc_col = bpy.data.collections.new("03_PiZero2WH_Enclosures_And_Shrouds")
    rhomb_col = bpy.data.collections.new("04_Front_Three_Rhombus_Plates")
    rear_col = bpy.data.collections.new("05_Rear_Enclosure_And_Pi5_Mount")
    for c in (array_col, plate_col, enc_col, rhomb_col, rear_col):
        root_col.children.link(c)

    hub_mat = get_or_create_material("Chassis_CenterHub", (0.12, 0.14, 0.16, 1.0), 0.55)
    arm_mat = get_or_create_material("Chassis_ParallelArm", (0.17, 0.20, 0.23, 1.0), 0.52)
    diag_mat = get_or_create_material("Chassis_DiagonalArm", (0.22, 0.27, 0.32, 1.0), 0.50)
    cam_mat = get_or_create_material("Chassis_Cam3Holder", (0.28, 0.35, 0.42, 1.0), 0.48)
    mat_plate_a = get_or_create_material("StandoffPlate_Crossbar", (0.20, 0.30, 0.42, 1.0), 0.45)
    mat_plate_b = get_or_create_material("StandoffPlate_Backplate", (0.26, 0.38, 0.52, 1.0), 0.45)
    mat_enc = get_or_create_material("PiZero2WH_Enclosure", (0.12, 0.42, 0.30, 1.0), 0.42)
    mat_shroud = get_or_create_material("FlatTop_Pyramid_Shroud", (0.34, 0.26, 0.46, 1.0), 0.42)
    mat_shell = get_or_create_material("Mat_Rear_Rhombus_Shell", (0.16, 0.19, 0.23, 1.0), 0.45)
    mat_ball = get_or_create_material("Mat_Large_BallJoint", (0.78, 0.36, 0.12, 1.0), 0.35)
    mat_pi5 = get_or_create_material("Mat_Pi5_StockCase_Shroud", (0.20, 0.24, 0.28, 1.0), 0.45)
    mat_cradle = get_or_create_material("Mat_Display5_Cradle", (0.12, 0.14, 0.17, 1.0), 0.40)

    is_exp = (DISPLAY_MODE.upper() == "EXPLODED")
    plate_exp_z = 12.0 if is_exp else 0.0
    enc_exp_z = 16.0 if is_exp else 0.0

    hub_pos_col, hub_neg_col = make_temp_pair(array_col, "CenterHub")
    hub_obj = add_camera_station("Center_HQ_Cam", make_station_matrix(0.0, 0.0, 0.0), HQ_W, HQ_H, HQ_CORNER_R, get_hq_hole_offsets(), HQ_STANDOFF_H, HQ_STANDOFF_OD, HQ_SCREW_ID, HQ_WINDOW_W, HQ_WINDOW_H, (array_col, hub_pos_col), hub_neg_col, True)
    hub_obj.name = "FaceScan_Center_HQ_Hub"

    left_cw = (CAM3_SCREW_CW_DEG + 180) % 360 if MIRROR_LEFT_CAM3_FFC_INWARD else CAM3_SCREW_CW_DEG
    station_configs = [
        ("Right_Cam3",  "Right",       CAMERA_SPACING_X,  0.0,              CAM3_ARC_Z_X,  0.0,              CAM3_YAW_DEG_X,   'X',  1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_X),
        ("Left_Cam3",   "Left",       -CAMERA_SPACING_X,  0.0,              CAM3_ARC_Z_X,  0.0,             -CAM3_YAW_DEG_X,   'X', -1.0, left_cw,           KNEE_RUN_X),
        ("Top_Cam3",    "Top_Cam3",    0.0,               CAMERA_SPACING_Y, CAM3_ARC_Z_Y, -CAM3_PITCH_DEG_Y, 0.0,              'Y',  1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_Y),
        ("Bottom_Cam3", "Bottom_Cam3", 0.0,              -CAMERA_SPACING_Y, CAM3_ARC_Z_Y,  CAM3_PITCH_DEG_Y, 0.0,              'Y', -1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_Y),
    ]

    total_nm = 0
    arm_shroud_cutouts = []

    for name, shroud_tag, cx, cy, cz, rx, ry, axis, dir_s, cw_deg, knee_run in station_configs:
        c3_w, c3_h, c3_win_w, c3_win_h, cam3_holes = get_cam3_station_spec(cw_deg)
        pad_mat = make_station_matrix(cx, cy, cz, rx, ry)
        pad_span = c3_w if axis == 'X' else c3_h
        tilt_rad = math.radians(abs(ry if axis == 'X' else rx))
        pad_inner_world = (cx if axis == 'X' else cy) - dir_s * (0.5 * pad_span * math.cos(tilt_rad))
        hq_edge = dir_s * (HQ_W / 2.0 if axis == 'X' else HQ_H / 2.0)
        arm_outer_end = pad_inner_world - dir_s * knee_run

        add_center_square_lap_rung(name, hq_edge, dir_s, axis, hub_pos_col, hub_neg_col)
        _, last_rung_info, pi_zero_center_u, nm_arm = build_split_parallel_ladder_arm(name, hq_edge, arm_outer_end, axis, array_col, arm_mat)
        _, nm_diag = build_split_diagonal_arm(name, pad_mat, arm_outer_end, dir_s, axis, pad_span, last_rung_info, array_col, diag_mat)
        _, nm_cam = build_split_cam3_holder(name, pad_mat, c3_w, c3_h, c3_win_w, c3_win_h, cam3_holes, dir_s, axis, pad_span, array_col, cam_mat)
        total_nm += nm_arm + nm_diag + nm_cam

        enc_rot_z = 0.0 if axis == 'X' else 0.5 * math.pi
        enc_x, enc_y = (pi_zero_center_u, 0.0) if axis == 'X' else (0.0, pi_zero_center_u)
        _, nm_e = build_pi_zero_enclosure(f"PiZero2WH_Enclosure_{name}", enc_col, mat_enc, (enc_x, enc_y, BASE_THICKNESS + enc_exp_z), enc_rot_z)
        total_nm += nm_e

        _, (bl, bw, _, _), nm_s = build_flat_top_pyramid_shroud(
            f"Flat_Top_Pyramid_Shroud_{shroud_tag}", enc_col, mat_shroud, (enc_x, enc_y, BASE_THICKNESS + enc_exp_z), ARM_SHROUD_H, enc_rot_z
        )
        total_nm += nm_s
        cut_x = (bl if axis == 'X' else bw) + 2.0 * SHROUD_CLEARANCE_PAD
        cut_y = (bw if axis == 'X' else bl) + 2.0 * SHROUD_CLEARANCE_PAD
        arm_shroud_cutouts.append((enc_x, enc_y, cut_x, cut_y, BASE_THICKNESS + ARM_SHROUD_H + 1.0))

    nm_hub = bake_boolean_object(hub_obj, hub_pos_col, hub_neg_col, "FaceScan_Center_HQ_Hub_Mesh")
    hub_obj.data.materials.append(hub_mat)
    total_nm += nm_hub

    _, _, bp_outer_z, nm_cp = build_central_standoff_plate(plate_col, BASE_THICKNESS, plate_exp_z, mat_plate_a, mat_plate_b)
    total_nm += nm_cp

    center_z = bp_outer_z + 2.0 * plate_exp_z + enc_exp_z
    _, nm_ce = build_pi_zero_enclosure("PiZero2WH_Enclosure_Center_HQ", enc_col, mat_enc, (0.0, 0.0, center_z), 0.0)
    _, _, nm_cs = build_flat_top_pyramid_shroud("Flat_Top_Pyramid_Shroud_Center", enc_col, mat_shroud, (0.0, 0.0, center_z), CENTER_SHROUD_H, 0.0)
    total_nm += nm_ce + nm_cs

    _, _, _, outer_edge_holes, nm_rhomb = build_three_rhombus_plates(rhomb_col)
    total_nm += nm_rhomb

    shell, nm_sh = build_rear_rhombus_enclosure(rear_col, mat_shell, outer_edge_holes, arm_shroud_cutouts)
    adapter, nm_ad = build_ball_joint_adapter(rear_col, mat_ball)
    shroud, nm_p5 = build_pi5_stock_case_shroud_with_socket(rear_col, mat_pi5)
    cradle, nm_cr = build_display5_front_cradle(rear_col, mat_cradle)
    total_nm += nm_sh + nm_ad + nm_p5 + nm_cr

    if is_exp:
        adapter.location.z = EXPLODE_OFFSET_MM
        shroud.location.z = EXPLODE_OFFSET_MM * 2.0
        cradle.location.z = EXPLODE_OFFSET_MM * 3.0

    print(f"[Complete] Collection='{ROOT_COLLECTION}' | Mode={DISPLAY_MODE} | Total non-manifold edges={total_nm}")


if __name__ == "__main__":
    build_all()