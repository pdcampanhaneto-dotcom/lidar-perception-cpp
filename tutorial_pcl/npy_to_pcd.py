import numpy as np
from pathlib import Path

data_dir = Path.home() / "eracing/ros2_ws/data"

for file in data_dir.rglob("*.npy"):

	points = np.load(file)

	n = len(points)

	output = file.with_suffix(".pcd")

	header = (
        	"# .PCD v0.7 - Point Cloud Data file format\n"
        	"VERSION 0.7\n"
        	"FIELDS x y z\n"
        	"SIZE 4 4 4\n"
        	"TYPE F F F\n"
        	"COUNT 1 1 1\n"
        	f"WIDTH {n}\n"
        	"HEIGHT 1\n"
        	"VIEWPOINT 0 0 0 1 0 0 0\n"
        	f"POINTS {n}\n"
        	"DATA ascii\n"
    	)

	with open(output, "w") as f:
		f.write(header)
		np.savetxt(f, points[:, :3], fmt="%.8f")

	print(f"{file.name} -> {output.name}: {n} pontos")
