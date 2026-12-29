import bpy
import bmesh
import math

# ==============================================================================
# PARAMETRIC CONFIGURATION (ALL DIMENSIONS IN MILLIMETERS)
# ==============================================================================
# Overall Protector Dimensions
#   X = Width along the Pi Zero 2 WH -Y side wall (60.0 mm base + 2.0 mm +X extension = 62.0 mm)
#   Y = Depth / thickness (4.0 mm base + 2.0 mm added to both sides = 8.0 mm)
#   Z = Length / height matching the 14.0 mm 3-piece enclosure height (14.0 mm)
BASE_WIDTH_X = 60.0                 # Original 60.0 mm span (X = -30.0 .. +30.0 mm)
EXTEND_POS_X = 2.0                  # +2.0 mm extension on the +X side closest to micro-USB ports
X_MIN = -(BASE_WIDTH_X / 2.0)       # -30.0 mm
X_MAX = (BASE_WIDTH_X / 2.0) + EXTEND_POS_X  # +32.0 mm (total width = 62.0 mm)

BASE_DEPTH_Y = 4.0                  # Original 4.0 mm depth
DEPTH_ADD_PER_SIDE = 2.0            # +2.0 mm added to both sides of the 4.0 mm depth
PROTECTOR_DEPTH_Y = BASE_DEPTH_Y + 2.0 * DEPTH_ADD_PER_SIDE  # 8.0 mm (Y = 0.0 .. 8.0 mm)

PROTECTOR_LENGTH_Z = 14.0           # 14.0 mm tall (Z = 0.0 .. 14.0 mm)

# Zero-Gap Split Plane (5.0 mm from the edge closest to the micro-USB ports, Z = 0.0)
Z_SPLIT = 5.0                       # Lower Half: Z = 0.0..5.0 mm | Upper Half: Z = 5.0..14.0 mm

# Micro-USB Pair Cutout Dimensions & Corner Fills (Unchanged X/Z Locations)
CUTOUT_WIDTH_X = 10.0               # 10.0 mm wide per micro-USB port
CUTOUT_LENGTH_Z = 6.0               # 6.0 mm tall per micro-USB port
MARGIN_NEAR_PORTS_Z = 3.0           # 3.0 mm from Z = 0.0 edge
MARGIN_FAR_PORTS_Z = 5.0            # 5.0 mm from Z = 14.0 edge
CENTER_FILL_BETWEEN_PORTS = 2.0     # 2.0 mm solid fill between the two micro-USB cutouts
CUTOUT_CORNER_FILL = 1.0            # 1.0 mm out from each corner in both directions (45° corner fill)

# Official Pi Zero 2 WH Micro-USB Pair Midpoint (Origin at PCB Center)
#   USB Data Cutout  = X [+4.2, +14.2] mm
#   Solid Fill       = X [+14.2, +16.2] mm (2.0 mm)
#   USB Power Cutout = X [+16.2, +26.2] mm -> 5.8 mm from extended +X edge (+32.0 mm)
USB_PAIR_MIDPOINT_X = 0.5 * ((-32.5 + 41.4) + (-32.5 + 54.0))  # +15.2 mm

# Vertical M3 Clamping Screw Holes (Ø3.5 mm through both halves along Z)
SCREW_HOLE_DIA = 3.5                # 3.5 mm diameter M3 clearance holes
SECOND_HOLE_DIST_FROM_EXT_EDGE = 32.0  # 32.0 mm from the new +X extended edge (+32.0 mm -> X = 0.0 mm)

# Scene Layout Mode:
#   "ASSEMBLED" -> Upper & Lower halves seated flush at Z = 5.0 mm (0.00 mm gap)
#   "EXPLODED"  -> Vertically separated to inspect split seam & chamfered cutouts
#   "PRINT_BED" -> Both halves laid flat on Z = 0 (split faces up) for support-free printing
LAYOUT_MODE = "ASSEMBLED"
APPLY_BOOLEANS = True
CIRCLE_SEGMENTS = 48
COLLECTION_NAME = "PiZero2WH_MicroUSB_Protector"


# ==============================================================================
# SCENE & 2-MANIFOLD BMESH HELPERS
# ==============================================================================
def configure_millimeter_scene():
    """Set Blender scene units so 1 Blender Unit = 1.0 mm for 1:1 STL export."""
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 0.001
    scene.unit_settings.length_unit = 'MILLIMETERS'

    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                for space in area.spaces:
                    if space.type == 'VIEW_3D':
                        space.clip_start = 0.1
                        space.clip_end = 5000.0
                        if hasattr(space, "overlay"):
                            space.overlay.grid_scale = 0.001


def get_or_reset_collection(name):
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
    else:
        col = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(col)
    return col


def get_or_create_material(name, rgba, roughness=0.55):
    mat = bpy.data.materials.get(name)
    if mat is None:
        mat = bpy.data.materials.new(name=name)
        mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        if "Roughness" in bsdf.inputs:
            bsdf.inputs["Roughness"].default_value = roughness
    mat.diffuse_color = rgba
    return mat


def create_box(name, x0, x1, y0, y1, z0, z1, collection):
    """Create a closed 2-manifold axis-aligned box."""
    xa, xb = min(x0, x1), max(x0, x1)
    ya, yb = min(y0, y1), max(y0, y1)
    za, zb = min(z0, z1), max(z0, z1)

    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()
    v = [
        bm.verts.new((xa, ya, za)), bm.verts.new((xb, ya, za)),
        bm.verts.new((xb, yb, za)), bm.verts.new((xa, yb, za)),
        bm.verts.new((xa, ya, zb)), bm.verts.new((xb, ya, zb)),
        bm.verts.new((xb, yb, zb)), bm.verts.new((xa, yb, zb)),
    ]
    bm.faces.new([v[0], v[3], v[2], v[1]])
    bm.faces.new([v[4], v[5], v[6], v[7]])
    bm.faces.new([v[0], v[1], v[5], v[4]])
    bm.faces.new([v[1], v[2], v[6], v[5]])
    bm.faces.new([v[2], v[3], v[7], v[6]])
    bm.faces.new([v[3], v[0], v[4], v[7]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def create_chamfered_y_prism(name, x0, x1, y0, y1, z0, z1, corner_fill, collection):
    """
    Create a closed 2-manifold prism extruded along Y whose XZ profile has
    1.0 mm x 1.0 mm 45-degree corner chamfers (leaving all 4 cutout corners filled).
    """
    xa, xb = min(x0, x1), max(x0, x1)
    ya, yb = min(y0, y1), max(y0, y1)
    za, zb = min(z0, z1), max(z0, z1)
    c = max(0.0, min(corner_fill, 0.45 * (xb - xa), 0.45 * (zb - za)))

    if c <= 1e-5:
        return create_box(name, xa, xb, ya, yb, za, zb, collection)

    # 8-point CCW profile in XZ plane
    xz_pts = [
        (xa + c, za),
        (xb - c, za),
        (xb,     za + c),
        (xb,     zb - c),
        (xb - c, zb),
        (xa + c, zb),
        (xa,     zb - c),
        (xa,     za + c),
    ]

    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()
    front = [bm.verts.new((x, ya, z)) for (x, z) in xz_pts]
    back = [bm.verts.new((x, yb, z)) for (x, z) in xz_pts]
    n = len(xz_pts)

    bm.faces.new(front)
    bm.faces.new(list(reversed(back)))
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([front[i], back[i], back[j], front[j]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def create_z_cylinder(name, cx, cy, z0, z1, radius, collection, segs=CIRCLE_SEGMENTS):
    """Create a closed 2-manifold cylinder aligned along the Z-axis."""
    za, zb = min(z0, z1), max(z0, z1)
    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()

    bot = [
        bm.verts.new((cx + radius * math.cos(2.0 * math.pi * i / segs),
                      cy + radius * math.sin(2.0 * math.pi * i / segs), za))
        for i in range(segs)
    ]
    top = [
        bm.verts.new((cx + radius * math.cos(2.0 * math.pi * i / segs),
                      cy + radius * math.sin(2.0 * math.pi * i / segs), zb))
        for i in range(segs)
    ]
    bm.faces.new(list(reversed(bot)))
    bm.faces.new(top)
    for i in range(segs):
        j = (i + 1) % segs
        bm.faces.new([bot[i], bot[j], top[j], top[i]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def apply_boolean_stage(target_obj, operation, operand_col):
    if len(operand_col.objects) == 0:
        bpy.data.collections.remove(operand_col)
        return

    mod = target_obj.modifiers.new(name=f"Bool_{operation}", type='BOOLEAN')
    mod.operation = operation
    mod.operand_type = 'COLLECTION'
    mod.collection = operand_col
    if hasattr(mod, "solver"):
        solvers = {item.identifier for item in mod.bl_rna.properties["solver"].enum_items}
        if "EXACT" in solvers:
            mod.solver = "EXACT"
    if hasattr(mod, "use_self"):
        mod.use_self = True

    bpy.context.view_layer.update()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    new_mesh = bpy.data.meshes.new_from_object(target_obj.evaluated_get(depsgraph))

    old_mesh = target_obj.data
    target_obj.modifiers.clear()
    target_obj.data = new_mesh
    if old_mesh and old_mesh.users == 0:
        bpy.data.meshes.remove(old_mesh)

    for o in list(operand_col.objects):
        m = o.data
        bpy.data.objects.remove(o, do_unlink=True)
        if m and m.users == 0:
            bpy.data.meshes.remove(m)
    bpy.data.collections.remove(operand_col)


def finalize_mesh(obj, mesh_name):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-4)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    non_manifold = sum(1 for e in bm.edges if not e.is_manifold)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.name = mesh_name
    obj.data.update()
    return non_manifold


# ==============================================================================
# BUILD ONE HALF OF THE ZERO-GAP SPLIT MICRO-USB PROTECTOR
# ==============================================================================
def build_protector_half(name, z_bot, z_top, usb_bounds, hole_xs, root_col, material):
    neg_col = bpy.data.collections.new(f"_{name}_Cuts")
    root_col.children.link(neg_col)

    part_obj = create_box(
        name, X_MIN, X_MAX, 0.0, PROTECTOR_DEPTH_Y, z_bot, z_top, root_col
    )

    # 1. Two Micro-USB Port Cutouts with 1.0 x 1.0 mm 45-Degree Filled Corners
    cut_z0 = MARGIN_NEAR_PORTS_Z
    cut_z1 = cut_z0 + CUTOUT_LENGTH_Z
    for p_name, px0, px1 in usb_bounds:
        create_chamfered_y_prism(
            f"Cutout_{p_name}",
            px0,
            px1,
            -1.0,
            PROTECTOR_DEPTH_Y + 1.0,
            cut_z0,
            cut_z1,
            CUTOUT_CORNER_FILL,
            neg_col,
        )

    # 2. Two Vertical Ø3.5 mm M3 Clamping Screw Holes (Centered in the 8.0 mm Depth)
    hole_y = PROTECTOR_DEPTH_Y / 2.0  # 4.0 mm
    hole_r = SCREW_HOLE_DIA / 2.0     # 1.75 mm
    for idx, hx in enumerate(hole_xs, start=1):
        create_z_cylinder(
            f"M3_Hole_{idx}",
            hx,
            hole_y,
            z_bot - 1.0,
            z_top + 1.0,
            hole_r,
            neg_col,
        )

    if APPLY_BOOLEANS:
        apply_boolean_stage(part_obj, 'DIFFERENCE', neg_col)
        non_manifold = finalize_mesh(part_obj, f"{name}_Mesh")
    else:
        neg_col.hide_viewport = True
        non_manifold = 0

    part_obj.data.materials.append(material)
    return part_obj, non_manifold


# ==============================================================================
# MAIN GENERATOR
# ==============================================================================
def create_micro_usb_protector():
    expected_z = MARGIN_NEAR_PORTS_Z + CUTOUT_LENGTH_Z + MARGIN_FAR_PORTS_Z
    if abs(expected_z - PROTECTOR_LENGTH_Z) > 1e-6:
        raise ValueError(
            f"Vertical margins + cutout ({expected_z:.2f} mm) must equal PROTECTOR_LENGTH_Z "
            f"({PROTECTOR_LENGTH_Z:.2f} mm)."
        )

    configure_millimeter_scene()
    col = get_or_reset_collection(COLLECTION_NAME)

    lower_mat = get_or_create_material("TPU_MicroUSB_Lower", (0.22, 0.48, 0.66, 1.0), roughness=0.55)
    upper_mat = get_or_create_material("TPU_MicroUSB_Upper", (0.14, 0.36, 0.52, 1.0), roughness=0.55)

    # Fixed Micro-USB Cutout Bounds (Unchanged X Locations)
    half_fill = CENTER_FILL_BETWEEN_PORTS / 2.0  # 1.0 mm
    usb_data_x0 = USB_PAIR_MIDPOINT_X - half_fill - CUTOUT_WIDTH_X   # +4.2 mm
    usb_data_x1 = USB_PAIR_MIDPOINT_X - half_fill                    # +14.2 mm
    usb_pwr_x0 = USB_PAIR_MIDPOINT_X + half_fill                     # +16.2 mm
    usb_pwr_x1 = USB_PAIR_MIDPOINT_X + half_fill + CUTOUT_WIDTH_X    # +26.2 mm

    usb_bounds = [
        ("USB_Data", usb_data_x0, usb_data_x1),
        ("USB_Power", usb_pwr_x0, usb_pwr_x1),
    ]

    # Two Ø3.5 mm M3 Screw Hole X-Centers:
    #   Hole 1: Halfway between USB Power cutout edge (+26.2 mm) and extended +X edge (+32.0 mm) -> +29.1 mm
    #   Hole 2: 32.0 mm from the extended +X edge (+32.0 mm) -> 0.0 mm
    hole1_x = 0.5 * (usb_pwr_x1 + X_MAX)                             # +29.1 mm
    hole2_x = X_MAX - SECOND_HOLE_DIST_FROM_EXT_EDGE                 #  0.0 mm
    hole_xs = (hole1_x, hole2_x)

    # Zero-Gap Split at Z = 5.0 mm (5.0 mm from the Z = 0.0 edge closest to the ports)
    lower_obj, nm_low = build_protector_half(
        "PiZero2WH_MicroUSB_Protector_Lower", 0.0, Z_SPLIT, usb_bounds, hole_xs, col, lower_mat
    )
    upper_obj, nm_up = build_protector_half(
        "PiZero2WH_MicroUSB_Protector_Upper", Z_SPLIT, PROTECTOR_LENGTH_Z, usb_bounds, hole_xs, col, upper_mat
    )

    if LAYOUT_MODE == "PRINT_BED":
        # Both halves laid flat on Z = 0 with mating split faces pointing upward
        lower_obj.location = (0.0, -(PROTECTOR_DEPTH_Y + 4.0), 0.0)
        lower_obj.rotation_euler = (0.0, 0.0, 0.0)

        upper_obj.location = (0.0, 4.0, PROTECTOR_LENGTH_Z)
        upper_obj.rotation_euler = (math.pi, 0.0, 0.0)
    elif LAYOUT_MODE == "EXPLODED":
        lower_obj.location = (0.0, 0.0, 0.0)
        upper_obj.location = (0.0, 0.0, 8.0)
    else:  # "ASSEMBLED"
        lower_obj.location = (0.0, 0.0, 0.0)
        upper_obj.location = (0.0, 0.0, 0.0)

    bpy.ops.object.select_all(action='DESELECT')
    lower_obj.select_set(True)
    upper_obj.select_set(True)
    bpy.context.view_layer.objects.active = upper_obj

    print(
        f"[Done] Generated Split Micro-USB Pair Protector "
        f"({X_MAX - X_MIN:.1f} W x {PROTECTOR_LENGTH_Z:.1f} H x {PROTECTOR_DEPTH_Y:.1f} D mm)\n"
        f"  X-Span / +X Margin     : X = {X_MIN:.1f}..+{X_MAX:.1f} mm "
        f"(USB Power cutout to +X edge = {X_MAX - usb_pwr_x1:.1f} mm)\n"
        f"  Zero-Gap Split Plane   : Z = {Z_SPLIT:.1f} mm across full {X_MAX - X_MIN:.1f} mm width\n"
        f"  Micro-USB Cutouts      : 2x {CUTOUT_WIDTH_X:.1f} x {CUTOUT_LENGTH_Z:.1f} mm "
        f"with {CUTOUT_CORNER_FILL:.1f} x {CUTOUT_CORNER_FILL:.1f} mm corner fills\n"
        f"  M3 Screw Holes (Ø{SCREW_HOLE_DIA:.1f}) : X = +{hole1_x:.1f} mm & X = {hole2_x:.1f} mm "
        f"(centered at Y = {PROTECTOR_DEPTH_Y / 2.0:.1f} mm)\n"
        f"  Non-manifold edges     : Lower={nm_low}, Upper={nm_up}"
    )


if __name__ == "__main__":
    create_micro_usb_protector()