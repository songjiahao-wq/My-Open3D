import time
import open3d as o3d
import numpy as np


def visualize_point_cloud(source, target, threshold=0.05, icp_iteration=100000, save_image=False):
    """
    可视化并更新点云的配准过程

    :param source: 源点云（source）
    :param target: 目标点云（target）
    :param threshold: ICP配准的阈值
    :param icp_iteration: ICP算法迭代次数
    :param save_image: 是否保存每次配准过程中的图像
    """
    # 创建可视化窗口
    vis = o3d.visualization.Visualizer()
    vis.create_window()
    vis.add_geometry(source)
    vis.add_geometry(target)

    # 估计法线
    source.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
    target.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
    # 记录起始时间
    last_time = time.time()
    # ICP配准过程
    for i in range(icp_iteration):
        print(i)
        # 注册ICP
        reg_p2l = o3d.pipelines.registration.registration_icp(
            source, target, threshold, np.identity(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=1)
        )

        # 应用变换
        source.transform(reg_p2l.transformation)

        # 更新可视化
        vis.update_geometry(source)
        vis.poll_events()
        vis.update_renderer()

        # 如果设置了保存图像，则保存每次配准后的图像
        if save_image:
            vis.capture_screen_image(f"temp_{i:04d}.jpg")

        # 实现非阻塞延时
        while time.time() - last_time < 0.1:
            vis.poll_events()
            vis.update_renderer()
        last_time = time.time()

    vis.destroy_window()


def main():
    # 读取点云数据
    source_raw = o3d.io.read_point_cloud("data/pcd_data/test1.pcd")
    target_raw = o3d.io.read_point_cloud("data/pcd_data/test2.pcd")

    # 下采样
    source = source_raw.voxel_down_sample(voxel_size=0.02)
    target = target_raw.voxel_down_sample(voxel_size=0.02)

    # 对源点云和目标点云应用初步变换
    trans = [[0.862, 0.011, -0.507, 0.0],
             [-0.139, 0.967, -0.215, 0.7],
             [0.487, 0.255, 0.835, -1.4],
             [0.0, 0.0, 0.0, 1.0]]
    source.transform(trans)

    flip_transform = [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]]
    source.transform(flip_transform)
    target.transform(flip_transform)

    # 调用可视化函数
    visualize_point_cloud(source, target, threshold=0.05, icp_iteration=100, save_image=False)


if __name__ == "__main__":
    main()
