#!/usr/bin/env python3
"""Generate a self-contained run directory. Gazebo and the sensor fixture use its same plan."""
import argparse
import json
import math
from pathlib import Path
import shutil
import sys
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / "src/patrol_mission"
sys.path.insert(0, str(PACKAGE / "src"))
from patrol_mission import arena
from patrol_mission.parameters import config, qr_heading, whole


def tag(parent, tagname, text=None, **attrs):
    child = ET.SubElement(parent, tagname, attrs)
    if text is not None:
        child.text = str(text)
    return child


def values(*numbers):
    return " ".join("%.12g" % v for v in numbers)


def model(world, name, x, y, z=0., yaw=0., moving=False):
    m = tag(world, "model", name=name)
    tag(m, "pose", values(x, y, z, 0, 0, yaw))
    tag(m, "static", "false" if moving else "true")
    link = tag(m, "link", name="body")
    if moving:
        tag(link, "kinematic", "true")
        tag(link, "gravity", "false")
    return link


def part(link, name, xyz, color, *, size=None, mesh=None, scale=(1, 1, 1), solid=True):
    """Walls, posts and legs use identical box dimensions in the GUI and ODE."""
    for kind in (("collision", "visual") if solid else ("visual",)):
        item = tag(link, kind, name=name+"_"+kind)
        tag(item, "pose", values(*xyz, 0, 0, 0))
        geometry = tag(item, "geometry")
        if mesh:
            node = tag(geometry, "mesh")
            tag(node, "uri", mesh.as_uri())
            tag(node, "scale", values(*scale))
        else:
            if min(size) <= 0:
                raise ValueError(name+" 尺寸应为正数")
            tag(tag(geometry, "box"), "size", values(*size))
        if kind == "collision":
            continue
        material = tag(item, "material")
        if isinstance(color, str):
            script = tag(material, "script")
            tag(script, "uri", (mesh.parent/"materials").as_uri())
            tag(script, "uri", (mesh.parent/"textures").as_uri())
            tag(script, "name", "V9/"+color)
        else:
            tag(material, "ambient", values(*color, 1))
            tag(material, "diffuse", values(*(.70*c for c in color), 1))


def decal(link, key, width, height, image, assets):
    if not cv2.imwrite(str(assets/"textures"/(key+".png")), image):
        raise OSError("Cannot write texture " + key)
    with (assets/"materials"/"field.material").open("a") as fp:
        fp.write("""material V9/%s
{
  technique
  {
    pass
    {
      lighting off
      cull_hardware none
      cull_software none
      texture_unit
      {
        texture %s.png
        tex_address_mode clamp
        filtering anisotropic
        max_anisotropy 8
      }
    }
  }
}
""" % (key, key))
    part(link, key, (0, 0, height), key, mesh=assets/"tile.dae", scale=(width, width, 1), solid=False)


def carpet(plan):
    """9 by 9 tiles, 600 mm pitch. The inside edge of the tape bounds [0,5]^2."""
    mat = np.full((2160, 2160, 3), (234, 228, 216), np.uint8)

    def xy(x, y):
        return round(80+400*x), round(2080-400*y)

    pub = plan["public"]
    walls = pub["walls"]
    a, b = (xy(walls[k]["x"], 0)[0] for k in ("left", "right"))
    mat[80:2080, 80:a] = (236, 208, 165)
    mat[80:2080, a:b] = (188, 229, 250)
    mat[80:2080, b:2080] = (213, 234, 181)
    for center in pub["circles"].values():
        cv2.circle(mat, xy(*center), 200, (226, 246, 206), -1)
        for angle in range(0, 360, 15):
            cv2.ellipse(mat, xy(*center), (200, 200), 0, angle, angle+10, (96, 109, 10), 6)
    pads = [("start", "H", 120, (164, 91, 20))]
    for n in range(0, 2160, 240):
        cv2.line(mat, (n, 0), (n, 2159), (176, 165, 148), 2)
        cv2.line(mat, (0, n), (2159, n), (176, 165, 148), 2)
    for edge in range(4):
        mat[60:80, 60:2100] = (56, 43, 28)
        for i in range(65, 2080, 52):
            cv2.fillConvexPoly(mat, np.int32([(i, 60), (i+26, 60), (i+11, 79), (i-15, 79)]),
                               (29, 192, 247))
        mat = cv2.rotate(mat, cv2.ROTATE_90_CLOCKWISE)
    for key, letter, radius, color in pads:
        x, y = xy(*pub[key])
        cv2.circle(mat, (x, y), radius, color, -1, cv2.LINE_AA)
        cv2.circle(mat, (x, y), radius-13, (250, 250, 250), 3, cv2.LINE_AA)
        font = cv2.FONT_HERSHEY_DUPLEX
        scale = radius / 27
        (w, h), _ = cv2.getTextSize(letter, font, scale, 10)
        cv2.putText(mat, letter, (x-w//2, y+h//2), font, scale, (255, 255, 255), 10, cv2.LINE_AA)
    return mat


def objects(world, plan, assets, run):
    from patrol_mission.scene import Scene, board_prints, _texture, _target, LABELS
    if "fixed" in plan:
        prints = board_prints(plan)
        prints.update({label: _target(_texture(i)) for i, label in enumerate(LABELS)})
    else:
        prints = Scene(run/"templates", plan=plan).prints
    pub = plan["public"]
    for name, wall in pub["walls"].items():
        # Four solid boxes, leaving the entire 1 x 1 m opening free.
        bottom, center = wall["south_y"], wall["door_y"]
        link = model(world, "wall_"+name, wall["x"], center)
        for label, a, b in (("south", bottom-center, -.50), ("north", .50, bottom+3.40-center)):
            if b-a > 1e-8:
                part(link, label, (0, (a+b)/2, .75), (.58, .68, .73), size=(.052, b-a, 1.50))
        key = "start" if name == "left" else "landing"
        h = plan["fixed"]["doors"][key][2] if "fixed" in plan else .75
        for label, a, b in (("sill", 0., h-.50), ("lintel", h+.50, 1.50)):
            if b-a > 1e-8:
                part(link, label, (0, 0, (a+b)/2), (.20, .36, .44), size=(.052, 1., b-a))
    decal(model(world, "task_qr", *pub["qr"]), "task_qr", .60, .002,
          prints["task_qr"], assets)
    for name, center in plan["markers"].items():
        decal(model(world, "marker_"+name, *center), "marker_"+name, .40, .002,
              prints["aruco"], assets)
    for name, center in plan["targets"].items():
        # 240 pixels across the outer ring, plus the 8 px margin on each side.
        decal(model(world, "target_"+name, *center), name, .64, .002, prints[name], assets)
    link = model(world, "rail", *pub["rail_center"])
    for i, offset in enumerate((-.22, .22)):
        part(link, "guide_%d" % i, (offset, 0, .006), (.22, .28, .33), size=(.03, 1.5, .012))
    link = model(world, "target_person", *arena.person(plan, 0.), plan["person_z"], moving="fixed" not in plan)
    part(link, "board", (0, 0, -.008), (.86, .86, .86), size=(.64, .64, .016))
    decal(link, "person", .64, .001, prints["person"], assets)


def generate(directory, plan, base):
    run = Path(directory).resolve()
    gui = config("simulator")["gui"]
    geometry = ["[geometry]"]
    for key in ("x", "y", "width", "height"):
        value = whole(gui[key], "gui."+key, 0 if key in ("x", "y") else 100, 32768)
        geometry.append(f"{key}={value}")
    (run/".gazebo").mkdir(parents=True, exist_ok=True)
    (run/".gazebo/gui.ini").write_text("\n".join(geometry)+"\n")
    tree = ET.parse(base)
    world = tree.find("world")
    if world is None:
        raise ValueError("基础 world 中缺少 <world>")
    assets = run/"assets"
    for part_dir in ("textures", "materials"):
        (assets/part_dir).mkdir(parents=True)
    shutil.copyfile(PACKAGE/"worlds/tile.dae", assets/"tile.dae")
    decal(model(world, "field_mat", 2.5, 2.5), "carpet", 5.4, 0., carpet(plan), assets)
    for i, (x, y) in enumerate(plan["pillars"], 1):
        link = model(world, "T%d" % i, x, y)
        side = plan["pillar_sides"][i-1] if "fixed" in plan else .2
        part(link, "post", (0, 0, .90), (.21, .30, .39), size=(side, side, 1.8))
    objects(world, plan, assets, run)
    names = [m.get("name") for m in world.findall("model")]
    if len(set(names)) != len(names):
        raise ValueError("基础 world 存在同名模型")
    # Use readable XML for direct inspection of each generated model.
    from xml.dom import minidom
    xml = minidom.parseString(ET.tostring(tree.getroot(), encoding="utf-8"))
    lines = xml.toprettyxml(indent="  ", encoding="utf-8").splitlines()
    (run/"patrol.world").write_bytes(b"\n".join(row for row in lines if row.strip())+b"\n")
    # Visual flight gets the public map only. Fixed flight uses its own surveyed layout.
    (run/"scene.json").write_text(json.dumps(plan, indent=2, allow_nan=False)+"\n")
    (run/"public.yaml").write_text(yaml.safe_dump(arena.flight_parameters(plan), sort_keys=False))
    if "fixed" in plan:
        from patrol_mission.fixed import FixedMission
        from patrol_mission.parameters import simulated
        cfg = simulated(arena.flight_parameters(plan), config("simulator"), run/"templates")
        route = FixedMission(cfg["mission"], cfg["fixed"]).snapshot()
        (run/"fixed_route.yaml").write_text(yaml.safe_dump(route, sort_keys=False))
    field = plan["public"]
    (run/"spawn.txt").write_text(values(*field["start"], qr_heading(field))+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--objects", type=Path)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--task")
    args = parser.parse_args()
    try:
        plan, base = arena.load(args.config, args.objects, args.task, args.seed)
        generate(args.directory, plan, base)
        if "fixed" in plan:
            print("生成场地", args.directory/"patrol.world", "航点表", args.directory/"fixed_route.yaml")
        else:
            print("生成场地", args.directory/"patrol.world", " 方案", plan["task"], "种子", plan["seed"])
    except (ValueError, TypeError, KeyError, OSError, ET.ParseError, yaml.YAMLError) as e:
        sys.exit("场地生成失败  " + str(e))
