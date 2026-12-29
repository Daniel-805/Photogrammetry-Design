import bpy
import bmesh
import math

# ==============================================================================
# PARAMETRIC CONFIGURATION (ALL DIMENSIONS IN MILLIMETERS)
# ==============================================================================
# External Protector Envelope (Meets >= 25 mm wide x 14 mm tall x 4 mm deep)
#   X = Depth protruding outward from the +X end wall of the Pi Zero 2 WH enclosure
#   Y = Width across the flat +X ribbon end of the enclosure
#   Z = Height matching the 14.0 mm assembled 3-piece enclosure (4.0 Backplate + 10.0 Middle)
PROTECTOR_WIDTH_Y = 25.0          # 25.0 mm wide (Y = -12.5 .. +12.5 mm)
PROTECTOR_HEIGHT_Z = 14.0         # 14.0 mm tall (Z = 0.0 .. 14.0 mm)
PROTECTOR_DEPTH_X = 12.0          # 12.0 mm deep (>= 4.0 mm; fits 4x Ø3.5 mm Z-axis corner bores cleanly)

# True Zero-Gap Split Plane: 9.0 mm from the top edge (Z = 14.0 mm) closest to the enclosure screws
SPLIT_FROM_SCREW_EDGE = 9.0       # -> Z_SPLIT = 14.0 - 9.0 = 5.0 mm (Upper = 9.0 mm, Lower = 5.0 mm)
Z_SPLIT = PROTECTOR_HEIGHT_Z - SPLIT_FROM_SCREW_EDGE

# Screw Hole Diameter (All 2 Enclosure-Alignment Holes + 4 Corner Clamping Holes)
SCREW_HOLE_DIA = 3.5              # 3.5 mm diameter

# Exact Enclosure +X End Standoff Alignment (From 3-Piece Pi Zero 2 WH Enclosure Script)
ENCLOSURE_BACKPLATE_H = 4.0       # 2.0 mm base + 2.0 mm backplate wall
ENCLOSURE_MIDDLE_H = 10.0         # 10.0 mm middle enclosure wall
ENCLOSURE_END_STANDOFF_DROP = 3.55  # 3.55 mm below Middle Enclosure top rim
ENCLOSURE_HOLE_Y_OFFSET = 5.0     # Y = ±5.00 mm (10.0 mm inset from 30.0 mm Pi width)
ENCLOSURE_HOLE_Z = ENCLOSURE_BACKPLATE_H + ENCLOSURE_MIDDLE_H - ENCLOSURE_END_STANDOFF_DROP  # 10.45 mm

# Four Corner Clamping Screw Holes (Vertical Z-Axis; Bolts Upper & Lower Halves Together)
CORNER_INSET_X = 3.25             # X = 3.25 mm and 8.75 mm (1.50 mm edge margin, 2.00 mm between holes)
CORNER_INSET_Y = 3.25             # Y = ±9.25 mm (1.50 mm edge margin, 0.75 mm clear of X-bores)

# Scene Layout Mode:
#   "ASSEMBLED" -> Upper & Lower halves flush at Z = 5.00 mm (0.00 mm gap across entire split)
#   "EXPLODED"  -> Vertically separated to inspect mating faces
#   "PRINT_BED" -> Both halves laid flat on Z = 0 for support-free 3D printing
LAYOUT_MODE = "ASSEMBLED"
APPLY_BOOLEANS = True
CIRCLE_SEGMENTS = 48
COLLECTION_NAME = "PiZero2WH_22Pin_Cable_Protector"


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


def create_x_cylinder(name, x0, x1, cy, cz, radius, collection, segs=CIRCLE_SEGMENTS):
    """Create a closed 2-manifold cylinder aligned along the X-axis."""
    xa, xb = min(x0, x1), max(x0, x1)
    mesh = bpy.data.meshes.new(f"{name}_Mesh")
    bm = bmesh.new()

    ra = [
        bm.verts.new((xa, cy + radius * math.cos(2.0 * math.pi * i / segs),
                      cz + radius * math.sin(2.0 * math.pi * i / segs)))
        for i in range(segs)
    ]
    rb = [
        bm.verts.new((xb, cy + radius * math.cos(2.0 * math.pi * i / segs),
                      cz + radius * math.sin(2.0 * math.pi * i / segs)))
        for i in range(segs)
    ]
    bm.faces.new(list(reversed(ra)))
    bm.faces.new(rb)
    for i in range(segs):
        j = (i + 1) % segs
        bm.faces.new([ra[i], ra[j], rb[j], rb[i]])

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
# BUILD ONE HALF OF THE ZERO-GAP SPLIT CABLE PROTECTOR
# ==============================================================================
def build_protector_half(name, z_bot, z_top, include_enclosure_holes, root_col, material):
    neg_col = bpy.data.collections.new(f"_{name}_Cuts")
    root_col.children.link(neg_col)

    half_y = PROTECTOR_WIDTH_Y / 2.0
    hole_r = SCREW_HOLE_DIA / 2.0

    # Completely solid mating half (0.00 mm gap along Z = Z_SPLIT)
    part_obj = create_box(
        name, 0.0, PROTECTOR_DEPTH_X, -half_y, half_y, z_bot, z_top, root_col
    )

    # 1. Four Vertical Corner Clamping Screw Holes (Ø3.5 mm along Z)
    corner_xs = (CORNER_INSET_X, PROTECTOR_DEPTH_X - CORNER_INSET_X)
    corner_ys = (-(half_y - CORNER_INSET_Y), half_y - CORNER_INSET_Y)
    idx = 1
    for cx in corner_xs:
        for cy in corner_ys:
            create_z_cylinder(
                f"CornerHole_{idx}", cx, cy, z_bot - 1.0, z_top + 1.0, hole_r, neg_col
            )
            idx += 1

    # 2. Two Horizontal Enclosure-Alignment Screw Holes (Ø3.5 mm along X at Y = ±5.0, Z = 10.45 mm)
    if include_enclosure_holes:
        for s_idx, cy in enumerate((-ENCLOSURE_HOLE_Y_OFFSET, ENCLOSURE_HOLE_Y_OFFSET), start=1):
            create_x_cylinder(
                f"EnclosureAlignHole_{s_idx}",
                -1.0,
                PROTECTOR_DEPTH_X + 1.0,
                cy,
                ENCLOSURE_HOLE_Z,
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
def create_pi_zero2wh_cable_protector():
    if PROTECTOR_DEPTH_X < 2.0 * SCREW_HOLE_DIA + 2.0:
        raise ValueError("PROTECTOR_DEPTH_X is too thin for 4x Ø3.5 mm vertical corner screw holes.")

    configure_millimeter_scene()
    col = get_or_reset_collection(COLLECTION_NAME)

    upper_mat = get_or_create_material("TPU_Protector_Upper", (0.14, 0.36, 0.52, 1.0), roughness=0.55)
    lower_mat = get_or_create_material("TPU_Protector_Lower", (0.22, 0.48, 0.66, 1.0), roughness=0.55)

    # True zero-gap split at Z = 5.00 mm (9.0 mm from the top edge Z = 14.0 mm)
    lower_obj, nm_low = build_protector_half(
        "PiZero2WH_CableProtector_Lower", 0.0, Z_SPLIT, False, col, lower_mat
    )
    upper_obj, nm_up = build_protector_half(
        "PiZero2WH_CableProtector_Upper", Z_SPLIT, PROTECTOR_HEIGHT_Z, True, col, upper_mat
    )

    if LAYOUT_MODE == "PRINT_BED":
        lower_obj.location = (0.0, -(PROTECTOR_WIDTH_Y / 2.0) - 4.0, 0.0)
        lower_obj.rotation_euler = (0.0, 0.0, 0.0)

        upper_obj.location = (0.0, (PROTECTOR_WIDTH_Y / 2.0) + 4.0, PROTECTOR_HEIGHT_Z)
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
        f"[Done] Generated Zero-Gap 2-Piece Cable Protector ({PROTECTOR_WIDTH_Y:.1f} W x "
        f"{PROTECTOR_HEIGHT_Z:.1f} H x {PROTECTOR_DEPTH_X:.1f} D mm)\n"
        f"  True Split Plane       : Z = {Z_SPLIT:.2f} mm (0.00 mm gap; {SPLIT_FROM_SCREW_EDGE:.1f} mm from top edge)\n"
        f"  Enclosure Align Holes  : 2x Ø{SCREW_HOLE_DIA:.2f} mm at Y = ±{ENCLOSURE_HOLE_Y_OFFSET:.2f} mm, "
        f"Z = {ENCLOSURE_HOLE_Z:.2f} mm\n"
        f"  Corner Clamping Holes  : 4x Ø{SCREW_HOLE_DIA:.2f} mm along Z\n"
        f"  Non-manifold edges     : Lower={nm_low}, Upper={nm_up}"
    )


if __name__ == "__main__":
    create_pi_zero2wh_cable_protector()
    