"""Build the lightweight web scene and OBJ import parts from the checked-out USD files."""
from array import array
from collections import defaultdict
from functools import lru_cache
import json
import math
from pathlib import Path
import re
import struct
import sys

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

BASE = Path(__file__).resolve().parents[1]
REPO = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else BASE.parents[1]
PUBLIC = BASE.parent / "frontend" / "public"
MODELS = PUBLIC / "models"
SCENE = PUBLIC / "scene"
EXPERIENCE_EXPORTS = BASE / "exports" / "3dexperience"
MAP = "isaacpjt/fab_scene/fab_practice_sector_dual.usd"
GOALS = "isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml"
ROBOT = "isaacpjt/amr_arm/robot.usda"
POD = "isaacpjt/scenarios/integration_1st/assets/foup/foup_custom.usda"
SENSORS = "isaacpjt/amr_arm/config/sensors.json"
ROBOT_CONFIG = "isaacpjt/amr_arm/config/robot.json"
FALLBACK = (0.42, 0.50, 0.54)
CUBE_FACES = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5),
              (2, 3, 7, 6), (3, 0, 4, 7)]


def geometry(shape, cylinder_sides=14):
    if isinstance(shape, UsdGeom.Mesh):
        points = shape.GetPointsAttr().Get()
        indices = shape.GetFaceVertexIndicesAttr().Get()
        holes = set(shape.GetHoleIndicesAttr().Get() or ())
        offset = 0
        faces = []
        for number, count in enumerate(shape.GetFaceVertexCountsAttr().Get()):
            if number not in holes:
                faces.append(tuple(indices[offset:offset + count]))
            offset += count
        return points, faces
    if isinstance(shape, UsdGeom.Cube):
        n = shape.GetSizeAttr().Get() / 2
        points = [(-n,-n,-n), (n,-n,-n), (n,n,-n), (-n,n,-n),
                  (-n,-n,n), (n,-n,n), (n,n,n), (-n,n,n)]
        return points, CUBE_FACES
    if isinstance(shape, (UsdGeom.Sphere, UsdGeom.Capsule)):
        radius = shape.GetRadiusAttr().Get()
        height = shape.GetHeightAttr().Get() if isinstance(shape, UsdGeom.Capsule) else 0
        axis = shape.GetAxisAttr().Get() if isinstance(shape, UsdGeom.Capsule) else "Z"
        rings = []
        for half in range(2):
            center = (half - .5) * height
            for ring in range(1 if half and not height else 0, 9):
                latitude = (half - 1 + ring / 8) * math.pi / 2
                rings.append((center + radius * math.sin(latitude), radius * math.cos(latitude)))
        sides = 32
        points = []
        for z, width in rings:
            for i in range(sides):
                angle = math.tau * i / sides
                x, y = width * math.cos(angle), width * math.sin(angle)
                points.append((z,x,y) if axis == "X" else (y,z,x) if axis == "Y" else (x,y,z))
        faces = []
        for ring_start in range(0, len(points) - sides, sides):
            for i in range(sides):
                j = (i + 1) % sides
                faces.append((ring_start + i, ring_start + j, ring_start + j + sides, ring_start + i + sides))
        return points, faces
    radius, height = shape.GetRadiusAttr().Get(), shape.GetHeightAttr().Get()
    axis = shape.GetAxisAttr().Get()
    sides = cylinder_sides
    points = []
    for z in (-height / 2, height / 2):
        for i in range(sides):
            angle = i * math.tau / sides
            x, y = radius * math.cos(angle), radius * math.sin(angle)
            points.append((z,x,y) if axis == "X" else (y,z,x) if axis == "Y" else (x,y,z))
    faces = [tuple(reversed(range(sides))), tuple(range(sides, sides * 2))]
    for i in range(sides):
        j = (i + 1) % sides
        faces.append((i, j, j + sides, i + sides))
    return points, faces


def read_scene(stage, group_for, cell, exclude_root=None, round_shapes=False):
    transform_cache = UsdGeom.XformCache()
    batches = {}
    shape_types = {"Mesh": UsdGeom.Mesh, "Cube": UsdGeom.Cube, "Cylinder": UsdGeom.Cylinder}
    if round_shapes:
        shape_types.update(Sphere=UsdGeom.Sphere, Capsule=UsdGeom.Capsule)

    @lru_cache
    def material_color(path):
        for shader in stage.GetPrimAtPath(path).GetChildren():
            if not shader.IsA(UsdShade.Shader):
                continue
            shader = UsdShade.Shader(shader)
            for key in ("diffuseColor", "diffuse_color_constant", "baseColor"):
                parameter = shader.GetInput(key)
                rgb = parameter.Get() if parameter else None
                if rgb is not None:
                    return tuple(round(float(c), 4) for c in rgb)
        return None

    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if exclude_root and prim.GetPath().HasPrefix(exclude_root):
            continue
        shape_type = shape_types.get(prim.GetTypeName())
        if not shape_type:
            continue
        shape = shape_type(prim)
        if shape.ComputeVisibility() == UsdGeom.Tokens.invisible or shape.ComputePurpose() not in ("default", "render"):
            continue
        mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        color = material_color(mat.GetPath()) if mat else None
        authored_color = shape.GetDisplayColorAttr().Get()
        if color is None:
            color = tuple(authored_color[0]) if authored_color else FALLBACK
        bucket = (group_for(str(prim.GetPath())), color)
        vertices, indices, existing = batches.setdefault(bucket, ([], [], {}))
        xform = transform_cache.GetLocalToWorldTransform(prim)
        points, faces = geometry(shape, cylinder_sides=32 if round_shapes else 14)
        reverse = (shape.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded) != (xform.GetDeterminant() < 0)
        remap = []
        for point in points:
            xyz = tuple(xform.Transform(Gf.Vec3d(*point)))
            key = tuple(round(value / cell) for value in xyz)
            vertex = existing.get(key)
            if vertex is None:
                vertex = len(vertices)
                existing[key] = vertex
                vertices.append(xyz)
            remap.append(vertex)
        for face in faces:
            if len(face) < 3:
                continue
            anchor = remap[face[0]]
            for a, b in zip(face[1:], face[2:]):
                a, b = remap[a], remap[b]
                if len({anchor, a, b}) == 3:
                    indices.extend((anchor,b,a) if reverse else (anchor,a,b))
    return {key: (points, indices) for key, (points, indices, _) in batches.items() if indices}


def write_glb(path, batches, textured=()):
    binary = bytearray()
    doc = dict(asset={"version":"2.0","generator":"FAB USD visual export"}, scene=0,
               scenes=[{"nodes":[]}], nodes=[], meshes=[], materials=[], accessors=[], bufferViews=[])
    groups = defaultdict(list)
    colors = {}

    def buffer_view(data, target=None):
        binary.extend(b"\0" * (-len(binary) % 4))
        start = len(binary)
        binary.extend(data)
        view_id = len(doc["bufferViews"])
        view = dict(buffer=0, byteOffset=start, byteLength=len(data))
        if target is not None:
            view["target"] = target
        doc["bufferViews"].append(view)
        return view_id

    def accessor(values, kind, target, bounds=None):
        size = {"VEC2": 2, "VEC3": 3, "SCALAR": 1}[kind]
        view_id = buffer_view(values.tobytes(), target)
        item = dict(bufferView=view_id, componentType=5125 if kind == "SCALAR" else 5126,
                    count=len(values)//size, type=kind)
        if bounds:
            item.update(min=bounds[0], max=bounds[1])
        doc["accessors"].append(item)
        return len(doc["accessors"])-1

    for (group, color), (points, indices) in batches.items():
        if color not in colors:
            colors[color] = len(doc["materials"])
            doc["materials"].append({"pbrMetallicRoughness": {
                "baseColorFactor": [*color,1], "metallicFactor":0.05, "roughnessFactor":0.78},
                "doubleSided":True})
        web = [(x,z,-y) for x,y,z in points]
        bounds = [[method(axis) for axis in zip(*web)] for method in (min,max)]
        groups[group].append({"attributes":{"POSITION":accessor(array("f",(v for p in web for v in p)), "VEC3",34962,bounds)},
                              "indices":accessor(array("I",indices), "SCALAR",34963), "material":colors[color]})
    @lru_cache
    def texture(path, image, mime):
        images = doc.setdefault("images", [])
        textures = doc.setdefault("textures", [])
        textures.append({"source":len(images)})
        images.append({"name":path, "bufferView":buffer_view(image), "mimeType":mime})
        return {"index":len(textures) - 1}

    for name, points, uv, maps, metallic in textured:
        web = [Gf.Vec3f(x,z,-y) for x,y,z in points]
        normal = Gf.Cross(web[1] - web[0], web[2] - web[0]).GetNormalized()
        bounds = [[method(axis) for axis in zip(*web)] for method in (min,max)]
        material = {
            "name":name, "doubleSided":True, "normalTexture":texture(*maps["normal"]),
            "pbrMetallicRoughness":{
                "baseColorTexture":texture(*maps["diffuseColor"]),
                "metallicRoughnessTexture":texture(*maps["roughness"]),
                "metallicFactor":metallic, "roughnessFactor":1,
            },
        }
        groups["Pod"].append({
            "attributes":{
                "POSITION":accessor(array("f", (value for point in web for value in point)), "VEC3", 34962, bounds),
                "NORMAL":accessor(array("f", list(normal) * 4), "VEC3", 34962),
                "TEXCOORD_0":accessor(array("f", (value for u,v in uv for value in (u,1-v))), "VEC2", 34962),
            },
            "indices":accessor(array("I", [0,1,2,0,2,3]), "SCALAR", 34963),
            "material":len(doc["materials"]),
        })
        doc["materials"].append(material)

    for group, primitives in groups.items():
        doc["scenes"][0]["nodes"].append(len(doc["nodes"]))
        doc["nodes"].append(dict(name=group,mesh=len(doc["meshes"]),extras={"assetId":group}))
        doc["meshes"].append(dict(name=group,primitives=primitives))
    binary.extend(b"\0" * (-len(binary) % 4))
    doc["buffers"] = [{"byteLength":len(binary)}]
    data = json.dumps(doc,separators=(",",":")).encode()
    data += b" " * (-len(data) % 4)
    with path.open("wb") as output:
        output.write(struct.pack("<4sIIII",b"glTF",2,28+len(data)+len(binary),len(data),0x4E4F534A))
        output.write(data)
        output.write(struct.pack("<II",len(binary),0x004E4942))
        output.write(binary)


def write_obj(path, chunks):
    material_path = path.with_suffix(".mtl")
    with path.open("w") as obj, material_path.open("w") as mtl:
        obj.write(f"# FAB USD geometry. Axes: Z up. Distance: metres.\nmtllib {material_path.name}\n")
        offset = 1
        for i, ((group, rgb), (points, indices)) in enumerate(chunks):
            if i:
                mtl.write("\n")
            mtl.write(f"newmtl m{i}\nKd {rgb[0]:.4f} {rgb[1]:.4f} {rgb[2]:.4f}\n")
            obj.write(f"o {group}_{i}\nusemtl m{i}\n")
            obj.writelines(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x,y,z in points)
            obj.writelines(f"f {a+offset} {b+offset} {c+offset}\n" for a,b,c in zip(indices[0::3],indices[1::3],indices[2::3]))
            offset += len(points)


def export_arm_rig(stage):
    arm = json.loads((REPO / ROBOT_CONFIG).read_text())["arm"]["joint_names"]
    order = ["arm_mount", *arm, "adapter_mount", "gripper_mount", "gripper_stroke_joint"]
    cache = UsdGeom.XformCache()
    joints = []

    def flatten(matrix):
        return [float(value) for row in matrix for value in row]

    def joint_to_body(rotation, position):
        rotation = Gf.Quatd(rotation.GetReal(), Gf.Vec3d(rotation.GetImaginary()))
        return Gf.Matrix4d().SetRotate(Gf.Rotation(rotation)).SetTranslateOnly(Gf.Vec3d(position))

    for name in order:
        prim = stage.GetPrimAtPath(f"/FABMOVER/Manipulator/joints/{name}")
        joint = UsdPhysics.Joint(prim)
        a = joint.GetBody0Rel().GetTargets()[0]
        b = joint.GetBody1Rel().GetTargets()[0]
        revolute = UsdPhysics.RevoluteJoint(prim)
        prismatic = UsdPhysics.PrismaticJoint(prim)
        dof = revolute or prismatic
        axis = dof.GetAxisAttr().Get() if dof else "Z"
        local_a = joint_to_body(joint.GetLocalRot0Attr().Get(), joint.GetLocalPos0Attr().Get())
        local_b = joint_to_body(joint.GetLocalRot1Attr().Get(), joint.GetLocalPos1Attr().Get())
        bind = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(b))
        joints.append(dict(parent=a.name, child=b.name, a=flatten(local_a), b_inverse=flatten(local_b.GetInverse()),
                           bind_inverse=flatten(bind.GetInverse()), axis=axis,
                           channel=arm.index(name) if revolute else len(arm) if prismatic else None,
                           type="rotation" if revolute else "translation" if prismatic else "fixed"))
    (SCENE / "arm-rig.json").write_text(json.dumps(joints,separators=(",",":"))+"\n")
    return {joint["child"] for joint in joints if joint["type"] != "fixed" or joint["child"] != "arm_base_link_inertia"}


def camera_views(sensors):
    labels = {"camera_front": "전방", "camera_rear": "후방", "camera_grasp_Gemini2": "손목"}
    views = []
    for camera in sensors["cameras"]:
        camera_id = camera["id"]
        streams = camera["streams"]
        if "color" in streams:
            stream = streams["color"]
            parent = "base_link"
            transform = stream["base_T_optical"]
            aperture = stream["resolution"][1]
            focal = stream["K"][1][1]
            near = .045
        else:
            stream = streams["Stream_rgb"]
            parent = camera["parent_frame"]
            transform = stream["parent_T_ROS_optical"]
            aperture = stream["native_vertical_aperture"]
            focal = stream["native_focal_length"]
            near = stream["native_clipping_range"][0]
        views.append(dict(id=camera_id, label=labels.get(camera_id, camera_id), parent=parent,
                          transform=transform, vfov=math.degrees(2 * math.atan(aperture / (2 * focal))),
                          near=near))
    return views


def main():
    for directory in (MODELS, SCENE, EXPERIENCE_EXPORTS):
        directory.mkdir(parents=True, exist_ok=True)

    goals = re.findall(r"^  (\w+):.*?kind: (\w+), prim: ([^,}]+)", (REPO / GOALS).read_text(), flags=re.M)
    if not goals:
        raise ValueError(f"No facility IDs in {REPO / GOALS}")
    floor = Usd.Stage.Open(str(REPO / MAP))
    bboxes = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    transforms = UsdGeom.XformCache()
    bounds = bboxes.ComputeWorldBound(floor.GetPrimAtPath("/World/Floor/Slab")).ComputeAlignedRange()
    facilities = []
    by_path = {}
    for name, kind, path in goals:
        prim = floor.GetPrimAtPath(path)
        if not prim:
            raise ValueError(f"Missing facility USD prim: {path}")
        by_path[path] = name
        box = bboxes.ComputeWorldBound(prim).ComputeAlignedRange()
        low, high = box.GetMin(), box.GetMax()
        info = dict(id=name,kind=kind,prim=path,anchor=[(low[0]+high[0])/2,(low[1]+high[1])/2,high[2]+.12])
        if kind in ("todo","done"):
            info["slots"] = {}
            info["slot_yaws"] = {}
            for i in range(8):
                slot = f"Slot_{i}"
                slot_prim = floor.GetPrimAtPath(f"{path}/{slot}")
                if not slot_prim:
                    raise ValueError(f"Missing slot USD prim: {path}/{slot}")
                matrix = transforms.GetLocalToWorldTransform(slot_prim)
                point = matrix.ExtractTranslation()
                axis = matrix.TransformDir(Gf.Vec3d(1,0,0))
                info["slots"][slot] = [point[0],point[1],point[2] + .004]
                info["slot_yaws"][slot] = math.atan2(axis[1],axis[0])
        elif kind == "tool":
            prefix = "IO" if name == "tool5" else "LP"
            info["ports"] = {}
            for role,index in (("input",1),("output",0)):
                port = f"{prefix}{index}"
                plate = floor.GetPrimAtPath(f"{path}/{port}/Plate")
                if not plate:
                    raise ValueError(f"Missing port plate: {path}/{port}")
                plate_bounds = bboxes.ComputeWorldBound(plate).ComputeAlignedRange()
                center = plate_bounds.GetMidpoint()
                info["ports"][role] = dict(id=port, point=[center[0],center[1],plate_bounds.GetMax()[2] + .004],
                                          yaw=math.atan2(center[1]-info["anchor"][1],center[0]-info["anchor"][0]))
        facilities.append(info)

    def group_for(path):
        if path.startswith(("/World/Walls/", "/World/Door/")):
            return "map-enclosure"
        while path:
            if path in by_path:
                return by_path[path]
            path = path.rpartition("/")[0]
        return "map-structure"

    robot_stage = Usd.Stage.Open(str(REPO / ROBOT))
    articulated_links = export_arm_rig(robot_stage)

    def robot_group(path):
        parts = path.split("/")
        if parts[2:4] == ["Manipulator", "links"] and len(parts) >= 5 and parts[4] in articulated_links:
            return parts[4]
        return "FABMOVER"

    for name, source, stage, get_group, cell in (
        ("fab-dual", MAP, floor, group_for, .0005),
        ("fabmover", ROBOT, robot_stage, robot_group, .004),
        ("pod", POD, Usd.Stage.Open(str(REPO / POD)), lambda p:"Pod", .0005),
    ):
        batches = read_scene(stage,get_group,cell,exclude_root="/World/FOUPs" if name == "fab-dual" else None)
        write_glb(MODELS / f"{name}.glb", batches)
        obj_groups = defaultdict(list)
        for item in batches.items():
            obj_groups["FABMOVER" if name == "fabmover" else item[0][0]].append(item)
        for group, chunks in obj_groups.items():
            write_obj(EXPERIENCE_EXPORTS / f"{group}.obj", chunks)
        print(f"{source}: {sum(len(indices)//3 for _,indices in batches.values()):,} exported triangles")

    sensors = json.loads((REPO / SENSORS).read_text())
    (SCENE / "layout.json").write_text(json.dumps(dict(
        profile="dual", sources=[MAP,ROBOT,POD,GOALS,SENSORS],
        floor=[list(bounds.GetMin()),list(bounds.GetMax())], facilities=facilities,
        cameras=camera_views(sensors)), indent=2)+"\n")


if __name__ == "__main__":
    main()
