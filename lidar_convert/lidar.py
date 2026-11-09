import laspy
import numpy as np
import open3d as o3d

las1 = laspy.read("./sample data/2018_scan.las")  
las2 = laspy.read("./sample data/2022_scan.laz")

arr1 = np.column_stack((las1.x, las1.y, las1.z))
arr2 = np.column_stack((las2.x, las2.y, las2.z))

pcd1 = o3d.geometry.PointCloud()
pcd1.points = o3d.utility.Vector3dVector(arr1)
pcd2 = o3d.geometry.PointCloud()
pcd2.points = o3d.utility.Vector3dVector(arr2)

pcd1.paint_uniform_color([1, 0, 0]) 
pcd2.paint_uniform_color([0, 1, 0])

o3d.visualization.draw_geometries([pcd1,pcd2], window_name="Point Clouds", width=800, height=600)  
