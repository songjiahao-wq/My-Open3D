import open3d as o3d
import numpy as np
import yaml
import time

def transform_to_world(pcd,  Rot, T):
    """
    将点云从相机坐标系转换到世界坐标系
    """
    extrinsic = np.eye(4)
    extrinsic[:3,:3] = Rot
    extrinsic[:3, 3] = T
    # 求逆矩阵，得到从相机坐标系到世界坐标系的变换
    extr_inv = np.linalg.inv(extrinsic)
    # 提取旋转矩阵和平移向量
    R = extr_inv[:3, :3]  # 旋转矩阵
    T = extr_inv[:3, 3]  # 平移向量

    # 对点云进行旋转
    pcd_rotated = copy.deepcopy(pcd).rotate(R, center=(0, 0, 0))  # 旋转点云
    pcd_transformed = pcd_rotated.translate(T)  # 平移点云
    return pcd_transformed

def transform_to_cam1(pcd, Rot_21, T_21):
    """
    将点云从相机坐标系转换到世界坐标系
    """
    transformation_matrix = np.eye(4)
    transformation_matrix[:3, :3] = Rot_21


    transformation_matrix[:3, 3] = np.array( [0, 0, 0])

    # 创建一个点云对象，假设你已经有一个点云对象 `pcd`
    pcd.transform(transformation_matrix)
    return pcd
def remove_outliers_radius(pcd, nb_points=32, radius=0.05):
    """
    使用半径滤波去除异常值。
    :param pcd: 输入点云（Open3D点云对象）
    :param nb_points: 邻域内最少点数
    :param radius: 邻域半径
    :return: 去除异常值后的点云
    """
    # 半径滤波
    cl, ind = pcd.remove_radius_outlier(nb_points=nb_points, radius=radius)
    # 提取内点
    inlier_cloud = pcd.select_by_index(ind)
    return inlier_cloud
# 读取外参
def read_rgbd_image(color_file, depth_file, convert_rgb_to_intensity, config=None):
    color = o3d.io.read_image(color_file)
    depth = o3d.io.read_image(depth_file)
    rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(
        color,
        depth,
        depth_scale=1000,
        depth_trunc=3.0,
        convert_rgb_to_intensity=convert_rgb_to_intensity)
    return rgbd_image

# 加载相机内参
intrinsic = o3d.io.read_pinhole_camera_intrinsic("config/camera_intrinsic_kinect.json")
# intrinsic2 = o3d.io.read_pinhole_camera_intrinsic("config/camera_intrinsic_kinect.json")
# 读取点云数据
source_rgbd_image = read_rgbd_image(r"\\DS218\tmp\sjh\3dRGB-DEPTH\kinect\sjh\4\resize/color/0.jpg",
                                    r"\\DS218\tmp\sjh\3dRGB-DEPTH\kinect\sjh\4\resize/depth/0.png", True)
# target_rgbd_image = read_rgbd_image("../data/3/cam2/resize/color/frame_0178.jpg", "../data/3/cam2/resize/depth/frame_0178.png", True)


source_pcd = o3d.geometry.PointCloud.create_from_rgbd_image(source_rgbd_image, intrinsic)
# target_pcd = o3d.geometry.PointCloud.create_from_rgbd_image(target_rgbd_image, intrinsic2)
o3d.visualization.draw_geometries([source_pcd])
