import bpy
import bmesh
import math
from mathutils import Euler, Matrix, Vector

# ==============================================================================
# 1. USER PARAMETERS (ALL DIMENSIONS IN MILLIMETERS)
# ==============================================================================

# Optimal Face-Scanning Asymmetric Cruciform Geometry (600 mm Working Distance)
#   -Z is the subject-facing (front) optical direction; target sits at (0, 0, -600 mm)
TARGET_WORKING_DISTANCE = 600.0

CAMERA_SPACING_X = 160.0           # ±160.0 mm Left/Right Cam3 center-to-center from HQ (320 mm baseline)
CAMERA_SPACING_Y = 125.0           # ±125.0 mm Top/Bottom Cam3 center-to-center from HQ (250 mm baseline)

CAM3_YAW_DEG_X = 15.0              # 15.0 deg inward yaw on Left/Right Cam3 (30 deg total convergence)
CAM3_PITCH_DEG_Y = 12.0            # 12.0 deg inward pitch on Top/Bottom Cam3 (24 deg total convergence)

CAM3_ARC_Z_X = -22.0               # -22.0 mm forward (-Z) arc offset on Left/Right Cam3 pads
CAM3_ARC_Z_Y = -13.0               # -13.0 mm forward (-Z) arc offset on Top/Bottom Cam3 pads

KNEE_RUN_X = 20.0                  # Horizontal run of diagonal section on ±X arms
KNEE_RUN_Y = 14.0                  # Vertical run of diagonal section on ±Y arms

# --- Shared Camera Standoff Specifications (Retained: Exact Ø2.50 mm Camera Holes) ---
CAMERA_STANDOFF_H = 3.0            # Consistent 3.0 mm standoff height across all cameras
CAMERA_STANDOFF_WALL = 2.0         # Consistent 2.0 mm radial wall thickness on all standoffs

# --- Raspberry Pi Camera Module 3 (x4 Identical Portrait Holders — Camera Holes Unchanged) ---
CAM3_W = 25.0                      # Official PCB width (used for exact camera hole coordinates)
CAM3_H = 24.0                      # Official PCB height (used for exact camera hole coordinates)
CAM3_PAD_OUTER_W = 36.0            # Expanded holder body width matching 36.0 mm widened arms
CAM3_PAD_OUTER_H = 36.0            # Expanded holder body height (all 4 holders remain identical)
CAM3_CORNER_R = 2.0                # Rounded pad corner radius (mm)
CAM3_TOP_EDGE_INSET = 2.0          # Official 2.0 mm inset from top edge (y = +10.00 mm unrotated)
CAM3_SIDE_INSET = 2.0              # Official 2.0 mm inset from side edges (21.00 mm pitch, x = ±10.50 mm)
CAM3_BOTTOM_REF = "FROM_TOP"       # "FROM_TOP" -> 14.5 mm (12.5 mm pitch); "FROM_BOTTOM" -> 9.5 mm
CAM3_BOTTOM_FROM_TOP = 14.5        # Official 14.5 mm from top edge (y = -2.50 mm unrotated)
CAM3_BOTTOM_FROM_BOTTOM = 9.5      # Official 9.5 mm from FFC ribbon edge
CAM3_SCREW_CW_DEG = 90             # Identical 90 deg CW portrait orientation for ALL 4 Cam3 holders
MIRROR_LEFT_CAM3_FFC_INWARD = False
CAM3_ROTATE_PAD_WITH_SCREWS = True

CAM3_M2_NOMINAL_DIA = 2.5          # Retained exact 2.50 mm camera standoff hole diameter
CAM3_SCREW_RADIAL_CLEARANCE = 0.00
CAM3_STANDOFF_H = CAMERA_STANDOFF_H                                           # 3.00 mm tall (-Z)
CAM3_SCREW_ID = CAM3_M2_NOMINAL_DIA + 2.0 * CAM3_SCREW_RADIAL_CLEARANCE       # 2.50 mm exact bore
CAM3_STANDOFF_WALL = CAMERA_STANDOFF_WALL                                     # 2.00 mm wall thickness
CAM3_STANDOFF_OD = CAM3_SCREW_ID + 2.0 * CAM3_STANDOFF_WALL                   # 6.50 mm outer diameter
CAM3_WINDOW_W = 13.6               # Retained hollow window width (becomes 12.6 x 13.6 mm at 90 deg CW)
CAM3_WINDOW_H = 12.6               # Retained hollow window height

# --- Cam3 Holder Right-Side Corner Holes (Top-Right & Bottom-Right of Cam3 Standoffs) ---
ENABLE_CAM3_RIGHT_CORNER_HOLES = True
CAM3_CORNER_HOLE_DIA = 2.50        # Exact Ø2.50 mm through-holes on top-right & bottom-right corners
CAM3_CORNER_HOLE_EDGE_INSET = 3.0  # Centroids 3.0 mm inward from both edges -> (+15.0, ±15.0) mm

# --- Raspberry Pi High Quality Camera (x1 Split Center Square — Sharp 90 deg Corners) ---
HQ_W = 38.0
HQ_H = 38.0
HQ_CORNER_R = 0.0                  # Sharp 90-degree corners between the 4 overlapping bases
HQ_EDGE_INSET = 4.0                # Retained exact 30.0 x 30.0 mm pitch (±15.00, ±15.00 mm)

HQ_M25_NOMINAL_DIA = 2.5           # Retained exact 2.50 mm camera standoff hole diameter
HQ_SCREW_RADIAL_CLEARANCE = 0.00
HQ_STANDOFF_H = CAMERA_STANDOFF_H                                             # 3.00 mm tall (-Z)
HQ_SCREW_ID = HQ_M25_NOMINAL_DIA + 2.0 * HQ_SCREW_RADIAL_CLEARANCE            # 2.50 mm exact bore
HQ_STANDOFF_WALL = CAMERA_STANDOFF_WALL                                       # 2.00 mm wall thickness
HQ_STANDOFF_OD = HQ_SCREW_ID + 2.0 * HQ_STANDOFF_WALL                         # 6.50 mm outer diameter
HQ_WINDOW_W = 22.0
HQ_WINDOW_H = 22.0

# --- Expanded Flat 4.0 mm Parallel Ladder Arms ---
BASE_THICKNESS = 4.0               # Uniform 4.0 mm height across all 13 array parts (Z = 0.0..4.0 mm)
LADDER_OUTER_W = 36.0              # Full 36.0 mm outer arm & lap-rung width
LADDER_RAIL_W = 3.0                # 3.0 mm side rails -> 30.0 mm wide inner channel between lap joints
LADDER_FLUSH_RUNG_LEN = 7.0        # 7.0 mm rung length along arm axis
LADDER_FILL_DEPTH = BASE_THICKNESS # 4.0 mm full flush depth (Z = 0.0..4.0 mm)

# --- Raspberry Pi Zero 2 WH Enclosure Corner Hole Specification ---
PI_ZERO_LENGTH = 65.0              # Official Pi Zero 2 WH PCB length (mm)
PI_ZERO_WIDTH = 30.0               # Official Pi Zero 2 WH PCB width (mm)
PI_ZERO_CORNER_INSET = 3.5         # Official 3.5 mm corner inset -> 58.0 x 23.0 mm hole pitch
PI_ZERO_PITCH_ALONG = PI_ZERO_LENGTH - 2.0 * PI_ZERO_CORNER_INSET  # 58.00 mm longitudinal pitch
PI_ZERO_PITCH_ACROSS = PI_ZERO_WIDTH - 2.0 * PI_ZERO_CORNER_INSET  # 23.00 mm transverse pitch (±11.50 mm)
ARM_PI_ZERO_HOLE_DIA = 2.75        # Ø2.75 mm matching Pi Zero 2 WH enclosure corner bores (M2.5 clearance)

# --- Full-Width Overlapping Lap-Joint Specifications (Identical 36.0 mm Width on Both Halves) ---
LAP_RUNG_WIDTH = LADDER_OUTER_W    # 36.0 mm full-width complete overlap on all 12 lap joints
CENTER_LAP_RUNG_LEN = 7.0          # 7.0 x 36.0 x 2.0 mm outward lap rung on all 4 sides of HQ Hub
CAM3_LAP_RUNG_LEN = 7.0            # 7.0 x 36.0 x 2.0 mm inward lap rung on all 4 Cam3 Holders
DIAGONAL_BASE_FILL_LEN = 5.0       # Fills the 30.0 mm gap 5.0 mm up the diagonal arms (4.0 mm tall)
LAP_JOINT_THICKNESS = 2.0          # 2.0 mm + 2.0 mm flush lap-joint overlap (4.0 mm total thickness)
JOINT_SCREW_HOLE_DIA = 2.50        # Matching Ø2.50 mm screw holes on all 12 lap joints (at ±11.50 mm)

# --- Parallel Arm Height Control (Ribs Disabled -> Exact 4.0 mm Height) ---
ENABLE_RAIL_STIFFENER_RIBS = False
RAIL_STIFFENER_H = 3.5
RAIL_STIFFENER_SIDE = "-Z"

# --- Scene Layout & Export Options ---
#   "ASSEMBLED" -> All 13 split parts seated flush in exact working position
#   "EXPLODED"  -> Separates Parallel Arms (+15 mm), Diagonal Arms (+30 mm), Cam3 Holders (+45 mm)
SPLIT_DISPLAY_MODE = "ASSEMBLED"
EXPLODE_OFFSET_MM = 15.0

SCREW_HOLES_THROUGH_BASE = True
APPLY_BOOLEANS = True
SHOW_GHOST_PCBS = True
CIRCLE_SEGS = 48


# ==============================================================================
# 2. GEOMETRY & HOLE COORDINATE HELPERS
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
                        space.clip_end = 5000.0


def reset_collection(name):
    if bpy.context.object and bpy.context.object.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')

    if name in bpy.data.collections:
        col = bpy.data.collections[name]
        for sub in list(col.children):
            for obj in list(sub.objects):
                mesh = obj.data if obj.type == 'MESH' else None
                bpy.data.objects.remove(obj, do_unlink=True)
                if mesh and mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            bpy.data.collections.remove(sub)
        for obj in list(col.objects):
            mesh = obj.data if obj.type == 'MESH' else None
            bpy.data.objects.remove(obj, do_unlink=True)
            if mesh and mesh.users == 0:
                bpy.data.meshes.remove(mesh)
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
    if rgba[3] < 1.0:
        if hasattr(mat, "surface_render_method"):
            try:
                mat.surface_render_method = 'BLENDED'
            except Exception:
                pass
        try:
            mat.blend_method = 'BLEND'
        except AttributeError:
            pass
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        if "Base Color" in bsdf.inputs:
            bsdf.inputs["Base Color"].default_value = rgba
        if "Roughness" in bsdf.inputs:
            bsdf.inputs["Roughness"].default_value = roughness
        if "Alpha" in bsdf.inputs:
            bsdf.inputs["Alpha"].default_value = rgba[3]
    return mat


def rounded_rect_pts_2d(cx, cy, width, height, corner_r, corner_segs=12):
    hw = width / 2.0
    hh = height / 2.0
    r = max(0.0, min(corner_r, hw - 0.01, hh - 0.01))

    if r <= 1e-5:
        return [
            (cx + hw, cy + hh),
            (cx - hw, cy + hh),
            (cx - hw, cy - hh),
            (cx + hw, cy - hh),
        ]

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
            pts.append((acx + r * math.cos(ang), acy + r * math.sin(ang)))
    return pts


def circle_pts_2d(cx, cy, radius, segs=CIRCLE_SEGS):
    return [
        (
            cx + radius * math.cos(2.0 * math.pi * i / segs),
            cy + radius * math.sin(2.0 * math.pi * i / segs),
        )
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

    sx = (CAM3_W / 2.0) - CAM3_SIDE_INSET          # 10.50 mm (21.0 mm pitch)
    top_y = (CAM3_H / 2.0) - CAM3_TOP_EDGE_INSET   # +10.00 mm
    if CAM3_BOTTOM_REF.upper() == "FROM_BOTTOM":
        bot_y = -(CAM3_H / 2.0) + CAM3_BOTTOM_FROM_BOTTOM
    else:
        bot_y = (CAM3_H / 2.0) - CAM3_BOTTOM_FROM_TOP  # -2.50 mm (12.5 mm pitch)

    base_holes = [(-sx, top_y), (sx, top_y), (-sx, bot_y), (sx, bot_y)]
    rot_holes = [rotate_2d_clockwise(dx, dy, cw) for (dx, dy) in base_holes]

    if cw in (90, 270):
        return CAM3_PAD_OUTER_W, CAM3_PAD_OUTER_H, CAM3_WINDOW_H, CAM3_WINDOW_W, rot_holes
    return CAM3_PAD_OUTER_W, CAM3_PAD_OUTER_H, CAM3_WINDOW_W, CAM3_WINDOW_H, rot_holes


def get_hq_hole_offsets():
    sx = (HQ_W / 2.0) - HQ_EDGE_INSET  # ±15.00 mm (30.0 x 30.0 mm pitch)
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


# ==============================================================================
# 3. COMPONENT BUILDERS (HQ HUB, PARALLEL ARMS, DIAGONAL ARMS & CAM3 HOLDERS)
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
    bore_h = (
        (BASE_THICKNESS + standoff_h + 2.0)
        if SCREW_HOLES_THROUGH_BASE
        else (standoff_h + 1.5)
    )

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
    """Adds a full-width 7.0 x 36.0 x 2.0 mm outward lap rung (Z = 2.0..4.0 mm) to the HQ Hub."""
    rung_w = LAP_RUNG_WIDTH  # Full 36.0 mm width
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
        height=BASE_THICKNESS - LAP_JOINT_THICKNESS,          # Z = 2.0 .. 4.0 mm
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
    """
    Builds a standalone 4.0 mm tall, 36.0 mm wide parallel ladder arm:
      - Full-height (4.0 mm) side rails run strictly between the two lap-joint zones
        (`inner_u1` to `outer_u0`), leaving the upper Z = 2.0..4.0 mm pocket completely
        clear across the full 36.0 mm width at both ends.
      - Inner & Outer lap rungs span the full 36.0 mm width (7.0 x 36.0 x 2.0 mm at Z = 0.0..2.0)
        so they completely overlap the mating HQ Hub and Diagonal Arm lap rungs.
    """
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
    rail_offset = 0.5 * (LADDER_OUTER_W - LADDER_RAIL_W)      # 16.50 mm
    inner_gap = LADDER_OUTER_W - 2.0 * LADDER_RAIL_W          # 30.00 mm
    cross_span = inner_gap + 2.0                              # 32.00 mm (embeds 1.0 mm into each rail)

    # 1. Parallel 4.0 mm-tall Side Rails (Between Lap-Joint Zones)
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
            create_prism_object(
                f"{name}_RailRib_{side_idx}", rpts, rib_z0, RAIL_STIFFENER_H + 0.5, pos_col
            )

        # Clean 1.0 mm internal weld tabs (Z = 0.0..2.0 mm) tying lap rungs into rail bottoms
        for end_tag, weld_u in (("InnerWeld", inner_u1 + dir_s * 0.5), ("OuterWeld", outer_u0 - dir_s * 0.5)):
            if axis == 'X':
                wpts = rounded_rect_pts_2d(weld_u, perp_pos, 1.5, LADDER_RAIL_W, corner_r=0.0)
            else:
                wpts = rounded_rect_pts_2d(perp_pos, weld_u, LADDER_RAIL_W, 1.5, corner_r=0.0)
            create_prism_object(
                f"{name}_{end_tag}_{side_idx}", wpts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col
            )

    # 2. Full-Width Inner 2.0 mm Lap-Joint Rung (7.0 x 36.0 x 2.0 mm at Z = 0.0..2.0 mm)
    if axis == 'X':
        in_pts = rounded_rect_pts_2d(inner_mid, 0.0, CENTER_LAP_RUNG_LEN, LAP_RUNG_WIDTH, corner_r=0.0)
    else:
        in_pts = rounded_rect_pts_2d(0.0, inner_mid, LAP_RUNG_WIDTH, CENTER_LAP_RUNG_LEN, corner_r=0.0)

    create_prism_object(
        f"{name}_InnerLapRung_2p0mm", in_pts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col
    )
    add_arm_rung_holes(
        name, "InnerLap", axis, inner_mid, neg_col,
        hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0
    )

    # 3. Full-Width Outer 2.0 mm Lap-Joint Rung (7.0 x 36.0 x 2.0 mm at Z = 0.0..2.0 mm)
    if axis == 'X':
        out_pts = rounded_rect_pts_2d(outer_mid, 0.0, LADDER_FLUSH_RUNG_LEN, LAP_RUNG_WIDTH, corner_r=0.0)
    else:
        out_pts = rounded_rect_pts_2d(0.0, outer_mid, LAP_RUNG_WIDTH, LADDER_FLUSH_RUNG_LEN, corner_r=0.0)

    create_prism_object(
        f"{name}_OuterLapRung_2p0mm", out_pts, z_bottom=0.0, height=LAP_JOINT_THICKNESS, collection=pos_col
    )
    add_arm_rung_holes(
        name, "OuterLap", axis, outer_mid, neg_col,
        hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0
    )
    last_rung_info = (outer_u0, outer_u1, outer_mid)

    # 4. Interior 4.0 mm Pi Zero 2 WH Enclosure Mounting Rungs (58.0 x 23.0 mm pitch)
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

    for r_idx, r_mid in enumerate(rung_centers, start=1):
        if axis == 'X':
            f_pts = rounded_rect_pts_2d(r_mid, 0.0, LADDER_FLUSH_RUNG_LEN, cross_span, corner_r=0.0)
        else:
            f_pts = rounded_rect_pts_2d(0.0, r_mid, cross_span, LADDER_FLUSH_RUNG_LEN, corner_r=0.0)

        create_prism_object(
            f"{name}_PiZeroRung_{r_idx}", f_pts, z_bottom=0.0, height=LADDER_FILL_DEPTH, collection=pos_col
        )
        add_arm_rung_holes(
            name, f"PiZeroRung{r_idx}", axis, r_mid, neg_col,
            hole_dia=ARM_PI_ZERO_HOLE_DIA, z_bot=-1.0, z_top=BASE_THICKNESS + 1.0
        )

    nm_edges = bake_boolean_object(arm_obj, pos_col, neg_col, f"{name}_ParallelArm_Mesh")
    arm_obj.data.materials.append(material)
    return arm_obj, last_rung_info, nm_edges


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
    """
    Builds a standalone 36.0 mm wide, 4.0 mm tall Diagonal Arm Bridge with full-width
    36.0 mm x 2.0 mm overlapping lap rungs on BOTH ends:
      - Inner end: 7.0 x 36.0 x 2.0 mm lap rung (Z = 2.0..4.0 mm) welded into the
        4.0 mm tall diagonal base bridge.
      - Diagonal side rails terminate cleanly at `u_lap_start` (leaving local Z = 2.0..4.0
        completely open across all 36.0 mm for the Cam3 Holder's lap rung).
      - Outer end: 7.0 x 36.0 x 2.0 mm lap rung (local Z = 0.0..2.0 mm) welded into
        the bottom halves of the diagonal side rails.
    """
    pos_col = bpy.data.collections.new(f"_{name}_DiagPos")
    neg_col = bpy.data.collections.new(f"_{name}_DiagNeg")
    root_col.children.link(pos_col)
    root_col.children.link(neg_col)

    rail_offset = 0.5 * (LADDER_OUTER_W - LADDER_RAIL_W)      # 16.50 mm
    half_rw = 0.5 * LADDER_RAIL_W                             # 1.50 mm
    half_full_w = 0.5 * LAP_RUNG_WIDTH                        # 18.00 mm (36.0 mm full width)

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

    # 1. Two Diagonal Side Rails (Stop cleanly at `u_lap_start` so outer lap joint is full 36.0 mm)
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

        # Clean internal weld bridge (local Z = 0.0..2.0 mm) tying rail bottom into outer lap rung
        sec_r0 = flat_sec(arm_end, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        sec_r1 = tilted_sec(u_lap_start, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        sec_r_back = [lerp_vec(a, b, 0.85) for a, b in zip(sec_r0, sec_r1)]
        sec_r_into = tilted_sec(u_lap_start + dir_s * 1.0, p0, p1, 0.0, LAP_JOINT_THICKNESS)
        create_lofted_sections_object(
            f"{name}_OuterRailWeld_{side_idx}", [sec_r_back, sec_r1, sec_r_into], pos_col
        )

    # 2. Inner Solid 4.0 mm Diagonal Base Bridge (Full 36.0 mm across, 5.0 mm up slope)
    c_start = Vector(flat_sec(arm_end, 0.0, 0.0)[0])
    c_knee_end = Vector(tilted_sec(u_lap_start, 0.0, 0.0)[0])
    diag_len = max(1e-3, (c_knee_end - c_start).length)
    t_base = min(0.85, DIAGONAL_BASE_FILL_LEN / diag_len)

    sec_base_0 = flat_sec(arm_end, -half_full_w, half_full_w, 0.0, BASE_THICKNESS)
    sec_base_1_full = tilted_sec(u_lap_start, -half_full_w, half_full_w, 0.0, BASE_THICKNESS)
    sec_base_end = [lerp_vec(a, b, t_base) for a, b in zip(sec_base_0, sec_base_1_full)]
    create_lofted_sections_object(f"{name}_DiagonalBase_4mm", [sec_base_0, sec_base_end], pos_col)

    # 3. Full-Width Inner 2.0 mm Lap-Joint Rung (7.0 x 36.0 x 2.0 mm at Z = 2.0..4.0 mm)
    mount_u0, mount_u1, mount_mid = last_rung_info
    lap_u_in = mount_u0 if abs(mount_u0 - arm_end) > abs(mount_u1 - arm_end) else mount_u1

    t_weld = 0.35 * t_base
    sec_lap_in = flat_sec(lap_u_in, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    sec_lap_mid = flat_sec(arm_end, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS)
    sec_lap_tilted_full = tilted_sec(
        u_lap_start, -half_full_w, half_full_w, LAP_JOINT_THICKNESS, BASE_THICKNESS
    )
    sec_lap_weld = [lerp_vec(a, b, t_weld) for a, b in zip(sec_lap_mid, sec_lap_tilted_full)]
    create_lofted_sections_object(
        f"{name}_InnerLapRung_2p0mm", [sec_lap_in, sec_lap_mid, sec_lap_weld], pos_col
    )

    add_arm_rung_holes(
        name, "InnerDiagLap", axis, mount_mid, neg_col,
        hole_dia=JOINT_SCREW_HOLE_DIA, z_bot=LAP_JOINT_THICKNESS - 1.0, z_top=BASE_THICKNESS + 1.0
    )

    # 4. Full-Width Outer 2.0 mm Lap-Joint Rung (7.0 x 36.0 x 2.0 mm at local Z = 0.0..2.0 mm)
    if axis == 'X':
        out_pts = rounded_rect_pts_2d(u_lap_mid, 0.0, CAM3_LAP_RUNG_LEN, LAP_RUNG_WIDTH, corner_r=0.0)
    else:
        out_pts = rounded_rect_pts_2d(0.0, u_lap_mid, LAP_RUNG_WIDTH, CAM3_LAP_RUNG_LEN, corner_r=0.0)

    create_prism_object(
        f"{name}_OuterLapRung_2p0mm",
        out_pts,
        z_bottom=0.0,
        height=LAP_JOINT_THICKNESS,                           # local Z = 0.0 .. 2.0 mm
        collection=pos_col,
        transform_mat=pad_mat,
    )

    add_arm_rung_holes(
        name, "OuterDiagLap", axis, u_lap_mid, neg_col,
        hole_dia=JOINT_SCREW_HOLE_DIA,
        z_bot=-1.0,
        z_top=BASE_THICKNESS + 1.0,
        transform_mat=pad_mat,
    )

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

    # Top-Right & Bottom-Right Corner Through-Holes (Ø2.50 mm, 3.0 mm from both edges)
    if ENABLE_CAM3_RIGHT_CORNER_HOLES:
        cx_right = (c3_w / 2.0) - CAM3_CORNER_HOLE_EDGE_INSET  # +15.00 mm
        cy_edge = (c3_h / 2.0) - CAM3_CORNER_HOLE_EDGE_INSET   # ±15.00 mm
        corner_coords = [
            ("TopRight",    cx_right,  cy_edge),
            ("BottomRight", cx_right, -cy_edge),
        ]
        for corner_tag, hx, hy in corner_coords:
            c_pts = circle_pts_2d(hx, hy, CAM3_CORNER_HOLE_DIA / 2.0)
            create_prism_object(
                f"{name}_CornerHole_{corner_tag}",
                c_pts,
                z_bottom=-1.0,
                height=BASE_THICKNESS + 2.0,
                collection=neg_col,
                transform_mat=pad_mat,
            )

    # Full-Width Inward 7.0 x 36.0 x 2.0 mm Overlapping Lap Rung (local Z = 2.0 .. 4.0 mm)
    rung_w = LAP_RUNG_WIDTH                                   # Full 36.0 mm width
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

    create_prism_object(
        f"{name}_Cam3LapRung_2p0mm",
        pts,
        z_bottom=LAP_JOINT_THICKNESS,
        height=BASE_THICKNESS - LAP_JOINT_THICKNESS,          # local Z = 2.0 .. 4.0 mm
        collection=pos_col,
        transform_mat=pad_mat,
    )

    add_arm_rung_holes(
        name, "Cam3Lap", axis, hole_mid, neg_col,
        hole_dia=JOINT_SCREW_HOLE_DIA,
        z_bot=LAP_JOINT_THICKNESS - 1.0,
        z_top=BASE_THICKNESS + 1.0,
        transform_mat=pad_mat,
    )

    nm_edges = bake_boolean_object(cam_obj, pos_col, neg_col, f"{name}_Cam3Holder_Mesh")
    cam_obj.data.materials.append(material)
    return cam_obj, nm_edges


# ==============================================================================
# 4. MAIN ASSEMBLY PIPELINE (1 HQ HUB + 4 PARALLEL + 4 DIAGONAL + 4 CAM3 = 13 PARTS)
# ==============================================================================

def build_modular_13part_face_scan_array():
    setup_millimeter_scene()

    root_col = reset_collection("Five_Camera_FaceScan_13Part_Array")
    hub_pos_col = bpy.data.collections.new("_CenterHub_Positive")
    hub_neg_col = bpy.data.collections.new("_CenterHub_Negative")
    root_col.children.link(hub_pos_col)
    root_col.children.link(hub_neg_col)

    hub_mat = get_or_create_material("Chassis_CenterHub_PLA_CF", (0.12, 0.14, 0.16, 1.0), roughness=0.55)
    arm_mat = get_or_create_material("Chassis_ParallelArm_PLA_CF", (0.17, 0.20, 0.23, 1.0), roughness=0.52)
    diag_mat = get_or_create_material("Chassis_DiagonalArm_PLA_CF", (0.22, 0.27, 0.32, 1.0), roughness=0.50)
    cam_mat = get_or_create_material("Chassis_Cam3Holder_PLA_CF", (0.28, 0.35, 0.42, 1.0), roughness=0.48)

    hq_holes = get_hq_hole_offsets()
    hq_mat = make_station_matrix(0.0, 0.0, 0.0, 0.0, 0.0)

    # 1. Central Raspberry Pi High Quality Camera Hub (4.0 mm tall, sharp 90 deg corners)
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
        pos_target_col=(root_col, hub_pos_col),
        neg_target_col=hub_neg_col,
        return_base_separately=True,
    )
    hub_obj.name = "FaceScan_Center_HQ_Hub"

    # 2. Build 4 Outward HQ Lap Rungs + 4 Parallel Arms + 4 Diagonal Arms + 4 Cam3 Holders
    left_cw = (CAM3_SCREW_CW_DEG + 180) % 360 if MIRROR_LEFT_CAM3_FFC_INWARD else CAM3_SCREW_CW_DEG

    station_configs = [
        ("Right_Cam3",   CAMERA_SPACING_X,  0.0,               CAM3_ARC_Z_X,  0.0,               CAM3_YAW_DEG_X,   'X',  1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_X),
        ("Left_Cam3",   -CAMERA_SPACING_X,  0.0,               CAM3_ARC_Z_X,  0.0,              -CAM3_YAW_DEG_X,   'X', -1.0, left_cw,           KNEE_RUN_X),
        ("Top_Cam3",     0.0,               CAMERA_SPACING_Y,  CAM3_ARC_Z_Y, -CAM3_PITCH_DEG_Y,  0.0,              'Y',  1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_Y),
        ("Bottom_Cam3",  0.0,              -CAMERA_SPACING_Y,  CAM3_ARC_Z_Y,  CAM3_PITCH_DEG_Y,  0.0,              'Y', -1.0, CAM3_SCREW_CW_DEG, KNEE_RUN_Y),
    ]

    parallel_arm_objs = []
    diagonal_arm_objs = []
    cam3_holder_objs = []
    ghost_cam3_records = []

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

        arm_obj, last_rung_info, nm_arm = build_split_parallel_ladder_arm(
            name=name,
            inner_coord=hq_edge,
            outer_coord=arm_outer_end,
            axis=axis,
            root_col=root_col,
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
            root_col=root_col,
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
            root_col=root_col,
            material=cam_mat,
        )

        if SPLIT_DISPLAY_MODE.upper() == "EXPLODED":
            arm_shift = dir_s * EXPLODE_OFFSET_MM
            diag_shift = dir_s * (2.0 * EXPLODE_OFFSET_MM)
            cam_shift = dir_s * (3.0 * EXPLODE_OFFSET_MM)
            arm_obj.location = (arm_shift, 0.0, 0.0) if axis == 'X' else (0.0, arm_shift, 0.0)
            diag_obj.location = (diag_shift, 0.0, 0.0) if axis == 'X' else (0.0, diag_shift, 0.0)
            cam_obj.location = (cam_shift, 0.0, 0.0) if axis == 'X' else (0.0, cam_shift, 0.0)

        parallel_arm_objs.append((arm_obj, nm_arm))
        diagonal_arm_objs.append((diag_obj, nm_diag))
        cam3_holder_objs.append((cam_obj, nm_cam))
        ghost_cam3_records.append((name, pad_mat, cw_deg, axis, dir_s))

    # 3. Bake Central HQ Camera Hub
    nm_hub = bake_boolean_object(hub_obj, hub_pos_col, hub_neg_col, "FaceScan_Center_HQ_Hub_Mesh")
    hub_obj.data.materials.append(hub_mat)

    print(
        f"[FaceScan 13-Part Modular Array — 4.0 mm / Full-Width Lap Joints] Built 13 watertight parts:\n"
        f"  1x Center HQ Hub    : {hub_obj.name} (sharp 90 deg corners, non-manifold={nm_hub})\n"
        f"  4x Parallel Arms    : {', '.join(f'{o.name}={nm}' for o, nm in parallel_arm_objs)}\n"
        f"  4x Diagonal Arms    : {', '.join(f'{o.name}={nm}' for o, nm in diagonal_arm_objs)}\n"
        f"  4x Cam3 Holders     : {', '.join(f'{o.name}={nm}' for o, nm in cam3_holder_objs)}\n"
        f"  Lap Joints (12 tot) : Full-width 7.0 x {LAP_RUNG_WIDTH:.1f} x {LAP_JOINT_THICKNESS:.1f} mm "
        f"(complete flush overlap, Ø{JOINT_SCREW_HOLE_DIA:.2f} mm holes @ ±{PI_ZERO_PITCH_ACROSS/2:.2f} mm)"
    )

    # 4. Optional Non-Printable Reference Ghost PCBs
    if SHOW_GHOST_PCBS:
        pcb_col = bpy.data.collections.new("Reference_PCB_Proxies_DoNotExport")
        root_col.children.link(pcb_col)
        pcb_mat = get_or_create_material("Pi_PCB_Preview", (0.08, 0.52, 0.24, 0.45), roughness=0.3)

        hq_pcb = create_prism_object(
            f"Ref_Pi_HQ_PCB_{HQ_W:.0f}x{HQ_H:.0f}mm",
            rounded_rect_pts_2d(0.0, 0.0, HQ_W, HQ_H, 2.8),
            z_bottom=-HQ_STANDOFF_H - 1.6,
            height=1.6,
            collection=pcb_col,
            transform_mat=hq_mat,
        )
        hq_pcb.data.materials.append(pcb_mat)
        hq_pcb.hide_render = True

        pcb_w = CAM3_H if CAM3_SCREW_CW_DEG in (90, 270) else CAM3_W
        pcb_h = CAM3_W if CAM3_SCREW_CW_DEG in (90, 270) else CAM3_H
        for name, pad_mat, cw_deg, axis, dir_s in ghost_cam3_records:
            c_pcb = create_prism_object(
                f"Ref_{name}_PCB_{pcb_w:.0f}x{pcb_h:.0f}mm_{cw_deg}CW",
                rounded_rect_pts_2d(0.0, 0.0, pcb_w, pcb_h, CAM3_CORNER_R),
                z_bottom=-CAM3_STANDOFF_H - 1.2,
                height=1.2,
                collection=pcb_col,
                transform_mat=pad_mat,
            )
            if SPLIT_DISPLAY_MODE.upper() == "EXPLODED":
                cam_shift = dir_s * (3.0 * EXPLODE_OFFSET_MM)
                c_pcb.location = (cam_shift, 0.0, 0.0) if axis == 'X' else (0.0, cam_shift, 0.0)
            c_pcb.data.materials.append(pcb_mat)
            c_pcb.hide_render = True

    bpy.ops.object.select_all(action='DESELECT')
    hub_obj.select_set(True)
    for group in (parallel_arm_objs, diagonal_arm_objs, cam3_holder_objs):
        for o, _ in group:
            o.select_set(True)
    bpy.context.view_layer.objects.active = hub_obj


if __name__ == "__main__":
    build_modular_13part_face_scan_array()

