# -*- coding: utf-8 -*-
# @Time    : 2024/12/17 16:53
# @Author  : sjh
# @Site    : 
# @File    : integrate.py
# @Comment :
import open3d as o3d
import os, sys
import numpy as np
import open3d as o3d
import time
pyexample_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(pyexample_path)
from open3d_example import *
def integrate_rgb_frames_for_fragment(color_files, depth_files, fragment_id,
                                      n_fragments, pose_graph_name, intrinsic,
                                      config=1):
    pose_graph = o3d.io.read_pose_graph(pose_graph_name)
    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=3.0 / 512.0,
        sdf_trunc=0.04,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    for i in range(len(pose_graph.nodes)):
        i_abs = fragment_id * 100 + i
        print(
            "Fragment %03d / %03d :: integrate rgbd frame %d (%d of %d)." %
            (fragment_id, n_fragments - 1, i_abs, i + 1, len(pose_graph.nodes)))
        rgbd = read_rgbd_image(color_files[i_abs], depth_files[i_abs], False,
                               config)
        pose = pose_graph.nodes[i].pose
        volume.integrate(rgbd, intrinsic, np.linalg.inv(pose))
    mesh = volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()
    return mesh
def run_posegraph_optimization(pose_graph_name, pose_graph_optimized_name,
                               max_correspondence_distance,
                               preference_loop_closure):
    # to display messages from o3d.pipelines.registration.global_optimization
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Debug)
    method = o3d.pipelines.registration.GlobalOptimizationLevenbergMarquardt()
    criteria = o3d.pipelines.registration.GlobalOptimizationConvergenceCriteria(
    )
    option = o3d.pipelines.registration.GlobalOptimizationOption(
        max_correspondence_distance=max_correspondence_distance,
        edge_prune_threshold=0.25,
        preference_loop_closure=preference_loop_closure,
        reference_node=0)
    pose_graph = o3d.io.read_pose_graph(pose_graph_name)
    o3d.pipelines.registration.global_optimization(pose_graph, method, criteria,
                                                   option)
    o3d.io.write_pose_graph(pose_graph_optimized_name, pose_graph)
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
def optimize_posegraph_for_fragment(path_dataset=1, fragment_id=1, config=1):
    pose_graph_name = r'E:\project2024\Open3D-main\Open3D\data\sim\resize\fragments/fragment_000.json'
    pose_graph_optimized_name = r'E:\project2024\Open3D-main\Open3D\data\sim\resize\fragments/posegraph_optimized.json'
    run_posegraph_optimization(pose_graph_name, pose_graph_optimized_name,
            max_correspondence_distance = 3.0,
            preference_loop_closure = 0.1)

optimize_posegraph_for_fragment()
[color_files, depth_files] = get_rgbd_file_lists(r'E:\project2024\Open3D-main\Open3D\data\sim\resize')
n_files = len(color_files)

intrinsic = o3d.io.read_pinhole_camera_intrinsic(r'E:\project2024\Open3D-main\Open3D\examples\python\reconstruction_system\config\camera_intrinsic_orbbec.json')
mesh = integrate_rgb_frames_for_fragment(
        color_files, depth_files, 0, 1,
        r'E:\project2024\Open3D-main\Open3D\data\sim\resize\fragments\fragment_optimized_000.json',
        intrinsic, 1)
pcd = o3d.geometry.PointCloud()
pcd.points = mesh.vertices
pcd.colors = mesh.vertex_colors
pcd_name = 'output.ply'

o3d.io.write_point_cloud(pcd_name,
                         pcd,
                         format='auto',
                         write_ascii=False,
                         compressed=True)