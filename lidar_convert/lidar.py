import laspy
import numpy as np
import open3d as o3d

#read the two .las files 
las1 = laspy.read("./sample data/2018_scan.las")  
las2 = laspy.read("./sample data/2022_scan.laz")

#store the .las files into arrays
arr1 = np.column_stack((las1.x, las1.y, las1.z))
arr2 = np.column_stack((las2.x, las2.y, las2.z))

#create point clouds from each array
pcd1 = o3d.geometry.PointCloud()
pcd1.points = o3d.utility.Vector3dVector(arr1)
pcd2 = o3d.geometry.PointCloud()
pcd2.points = o3d.utility.Vector3dVector(arr2)

#make each array a different color
#this is not needed for the distance calculation but it lets users visually see
pcd1.paint_uniform_color([1, 0, 0]) 
pcd2.paint_uniform_color([0, 1, 0])

#visualize the two point clouds 
o3d.visualization.draw_geometries([pcd1,pcd2], window_name="Point Clouds", width=800, height=600)  

#calculate the distances and store their indices 
dists = pcd1.compute_point_cloud_distance(pcd2)
dists = np.asarray(dists)
ind = np.where(dists > 0.5)[0]

#store the points that are greater apart into an array 
issues = np.asarray(pcd1.points)[ind]
