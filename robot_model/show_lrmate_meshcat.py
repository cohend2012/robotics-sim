import time
import numpy as np
import meshcat
import meshcat.geometry as g
import meshcat.transformations as tf
from urchin import URDF

URDF_PATH = r"C:\Users\16024\CLionProjects\maptesting\robot_model\lrmate200id_manual.urdf"

Q_SOL_DEG = [0, 20, 40, 0, 30, 0]
JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

MESH_SCALE = 1000.0


def make_axes(length=0.12):
    pts = np.array([
        [0.0, 0.0, 0.0], [length, 0.0, 0.0],
        [0.0, 0.0, 0.0], [0.0, length, 0.0],
        [0.0, 0.0, 0.0], [0.0, 0.0, length],
    ], dtype=float)

    return g.LineSegments(
        g.PointsGeometry(position=pts.T),
        g.LineBasicMaterial(linewidth=3)
    )


def add_sphere(vis, path, radius=0.025):
    vis[path].set_object(
        g.Sphere(radius),
        g.MeshPhongMaterial(color=0x3366FF)
    )


def set_trimesh(vis, path, mesh):
    verts = np.asarray(mesh.vertices, dtype=float) * MESH_SCALE
    faces = np.asarray(mesh.faces, dtype=np.int32)

    mins = verts.min(axis=0)
    maxs = verts.max(axis=0)
    print(f"{path} bbox min={mins}, max={maxs}")

    geom = g.TriangularMeshGeometry(verts, faces)
    mat = g.MeshPhongMaterial(
        color=0xE5C100,
        shininess=60
    )
    vis[path].set_object(geom, mat)


def make_ground(size=2.0, z=0.0):
    pts = np.array([
        [-size, -size, z], [ size, -size, z],
        [ size, -size, z], [ size,  size, z],
        [ size,  size, z], [-size,  size, z],
        [-size,  size, z], [-size, -size, z],
    ], dtype=float).T

    return g.LineSegments(
        g.PointsGeometry(position=pts),
        g.LineBasicMaterial(linewidth=2)
    )


def main():
    robot = URDF.load(URDF_PATH)

    q_sol = np.deg2rad(Q_SOL_DEG)
    q_map = {name: float(val) for name, val in zip(JOINT_NAMES, q_sol)}

    vis = meshcat.Visualizer().open()
    vis.delete()

    vis["world/axes"].set_object(make_axes(0.2))
    vis["world/ground"].set_object(make_ground(size=1.5, z=0.0))

    visual_fk = robot.visual_trimesh_fk(q_map)
    print("visual count:", len(visual_fk))

    mesh_loaded = 0
    for i, (mesh, T) in enumerate(visual_fk.items()):
        path = f"robot_mesh/mesh_{i}"
        set_trimesh(vis, path, mesh)
        vis[path].set_transform(T)
        mesh_loaded += 1

    print("mesh_loaded:", mesh_loaded)

    link_fk = robot.link_fk(q_map)
    print("link count:", len(link_fk))

    pts = []

    base_T = None
    for link_obj, T in link_fk.items():
        if getattr(link_obj, "name", "") == "base_link":
            base_T = T
            break

    if base_T is None:
        base_T = np.eye(4)

    pts.append(base_T[:3, 3])

    for joint_name in JOINT_NAMES:
        child_name = robot.joint_map[joint_name].child
        for link_obj, T in link_fk.items():
            if getattr(link_obj, "name", None) == child_name:
                pts.append(T[:3, 3])
                break

    pts = np.array(pts, dtype=float)
    print("Skeleton points:\n", pts)

    vis["robot_skel/line"].set_object(
        g.Line(
            g.PointsGeometry(position=pts.T),
            g.LineBasicMaterial(linewidth=6)
        )
    )

    for i, p in enumerate(pts):
        path = f"robot_skel/joint_{i}"
        add_sphere(vis, path, radius=0.025)
        T_joint = np.eye(4)
        T_joint[:3, 3] = p
        vis[path].set_transform(T_joint)

    ee_child = robot.joint_map["joint_6"].child
    T_ee = None
    for link_obj, T in link_fk.items():
        if getattr(link_obj, "name", None) == ee_child:
            T_ee = T
            break

    if T_ee is not None:
        vis["ee_axes"].set_object(make_axes(0.12))
        vis["ee_axes"].set_transform(T_ee)
        print("EE position:", T_ee[:3, 3])

    vis["/Cameras/default"].set_transform(
        tf.translation_matrix([1.8, -1.6, 1.2])
    )

    print("Joint solution (deg):", Q_SOL_DEG)
    print("Open MeshCat at: http://127.0.0.1:7000/static/")
    print("Press Ctrl+C to exit")

    while True:
        time.sleep(0.5)


if __name__ == "__main__":
    main()