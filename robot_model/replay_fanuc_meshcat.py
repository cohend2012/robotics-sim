import csv
import time
import numpy as np
import meshcat
import meshcat.geometry as g
import meshcat.transformations as tf
from urchin import URDF

URDF_PATH = r"C:\Users\16024\CLionProjects\maptesting\robot_model\lrmate200id_manual.urdf"
CSV_PATH = r"C:\Users\16024\CLionProjects\maptesting\cmake-build-debug\robot_trajectory.csv"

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


def set_trimesh(vis, path, mesh):
    verts = np.asarray(mesh.vertices, dtype=float) * MESH_SCALE
    faces = np.asarray(mesh.faces, dtype=np.int32)
    geom = g.TriangularMeshGeometry(verts, faces)
    mat = g.MeshPhongMaterial(color=0xE5C100, shininess=60)
    vis[path].set_object(geom, mat)


def load_csv(csv_path):
    rows = []
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({
                "time": float(row["time"]),
                "q": np.array([
                    float(row["q1"]),
                    float(row["q2"]),
                    float(row["q3"]),
                    float(row["q4"]),
                    float(row["q5"]),
                    float(row["q6"]),
                ], dtype=float),
                "xyz": np.array([
                    float(row["x"]),
                    float(row["y"]),
                    float(row["z"]),
                ], dtype=float),
            })
    return rows


def main():
    robot = URDF.load(URDF_PATH)
    rows = load_csv(CSV_PATH)

    if not rows:
        raise RuntimeError("CSV trajectory is empty")

    vis = meshcat.Visualizer().open()
    vis.delete()

    vis["world/axes"].set_object(make_axes(0.2))
    vis["/Cameras/default"].set_transform(tf.translation_matrix([2.0, -2.0, 1.5]))

    q0_map = {name: 0.0 for name in JOINT_NAMES}
    visual_fk = robot.visual_trimesh_fk(q0_map)

    mesh_paths = []
    for i, (mesh, T) in enumerate(visual_fk.items()):
        path = f"robot_mesh/mesh_{i}"
        set_trimesh(vis, path, mesh)
        mesh_paths.append(path)

    vis["ee_axes"].set_object(make_axes(0.12))

    print("Open MeshCat at: http://127.0.0.1:7000/static/")
    print("Replaying trajectory... Ctrl+C to stop")

    try:
        for k, row in enumerate(rows):
            q_map = {name: float(val) for name, val in zip(JOINT_NAMES, row["q"])}

            visual_fk = robot.visual_trimesh_fk(q_map)
            for i, (_, T) in enumerate(visual_fk.items()):
                vis[mesh_paths[i]].set_transform(T)

            link_fk = robot.link_fk(q_map)
            ee_child = robot.joint_map["joint_6"].child
            T_ee = None
            for link_obj, T in link_fk.items():
                if getattr(link_obj, "name", None) == ee_child:
                    T_ee = T
                    break

            if T_ee is not None:
                vis["ee_axes"].set_transform(T_ee)

            if k < len(rows) - 1:
                dt = rows[k + 1]["time"] - row["time"]
                time.sleep(max(0.0, dt))
            else:
                time.sleep(0.5)

    except KeyboardInterrupt:
        print("Stopped.")


if __name__ == "__main__":
    main()