import numpy as np

def calculate_transformation_matrix(camera_points, robot_points):
    """
    计算从相机坐标系到机械臂坐标系的变换矩阵 (R, t)。
    使用SVD方法进行点集配准。

    Args:
        camera_points (np.array): 相机坐标系下的点集 (N, 3)。
        robot_points (np.array): 机械臂坐标系下的点集 (N, 3)。

    Returns:
        np.array: 4x4的齐次变换矩阵 T_camera_to_robot。
    """
    if camera_points.shape != robot_points.shape or camera_points.shape[1] != 3:
        raise ValueError("输入点集的形状必须相同且为 (N, 3)。")

    num_points = camera_points.shape[0]
    if num_points < 3:
        raise ValueError("至少需要3个点才能计算变换矩阵。")

    # 1. 计算质心
    camera_centroid = np.mean(camera_points, axis=0)
    robot_centroid = np.mean(robot_points, axis=0)

    # 2. 去中心化
    camera_centered = camera_points - camera_centroid
    robot_centered = robot_points - robot_centroid

    # 3. 计算协方差矩阵 H
    H = camera_centered.T @ robot_centered

    # 4. SVD分解
    U, S, Vt = np.linalg.svd(H)

    # 5. 计算旋转矩阵 R
    R = Vt.T @ U.T

    # 6. 处理可能的反射 (确保是右手坐标系)
    if np.linalg.det(R) < 0:
        print("检测到反射，修正旋转矩阵。")
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    # 7. 计算平移向量 t
    t = robot_centroid - R @ camera_centroid

    # 8. 构建4x4齐次变换矩阵
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t

    return T

if __name__ == "__main__":
    camera_points = np.array([
        [58.8, 48.9, 247.0],   # 点1
        [81.9, 43.1, 353.0],   # 点2
        [46.8, 119.0, 344.0],   # 点3
        [76.7, 88.5, 295.0],   # 点4
        [97.7, 85.0, 373.0],   # 点5
        [-53.0, 95.5, 327.0],  # 点6
        [-55.5, 101.7, 391.0], # 点7
        [35.7, 90.5, 397.0],   # 点8
        [241.8, 70.1, 403.0],  # 点9
        [148.7, 80.6, 448.0]   # 点10
    ])
    
    robot_points = np.array([
        [-290.9, 32.3, -393.5],   # 点1
        [-282.9, 34.2, -486.1],   # 点2
        [-243.4, 78.5, -472.3],   # 点3
        [-255.0, 159.1, -441.1],  # 点4
        [-255.1, -41.3, -498.3],  # 点5
        [-255.4, 135.5, -437.0],  # 点6
        [-252.4, 157.7, -506.3],  # 点7
        [-252.4, 44.1, -516.9],   # 点8
        [-243.4, -203.0, -532.2], # 点9
        [-248.5, -73.6, -560.1]   # 点10
    ])

    print("开始计算从相机到机械臂的变换矩阵 (包含异常点剔除)...")
    try:
        # 第一次计算：使用所有点
        print("\n--- 第一次计算 (使用所有点) ---")
        initial_transformation_matrix = calculate_transformation_matrix(camera_points, robot_points)
        
        initial_errors = []
        for i in range(len(camera_points)):
            camera_homo = np.append(camera_points[i], 1)
            robot_predicted_homo = initial_transformation_matrix @ camera_homo
            robot_predicted = robot_predicted_homo[:3]
            error = np.linalg.norm(robot_points[i] - robot_predicted)
            initial_errors.append(error)
            print(f"点{i+1:2d}: 初始误差{error:6.2f}mm")
        
        initial_mean_error = np.mean(initial_errors)
        initial_std_error = np.std(initial_errors)
        initial_max_error = np.max(initial_errors)
        print(f"\n初始平均误差: {initial_mean_error:6.2f}mm")
        print(f"初始最大误差: {initial_max_error:6.2f}mm")
        print(f"初始误差标准差: {initial_std_error:6.2f}mm")

        # 异常点剔除
        threshold = initial_mean_error + 2 * initial_std_error # 阈值设定为平均误差 + 2倍标准差
        print(f"\n--- 异常点剔除 ---")
        print(f"异常点剔除阈值: {threshold:6.2f}mm")
        
        filtered_camera_points = []
        filtered_robot_points = []
        outlier_indices = []

        for i, error in enumerate(initial_errors):
            if error <= threshold:
                filtered_camera_points.append(camera_points[i])
                filtered_robot_points.append(robot_points[i])
            else:
                outlier_indices.append(i + 1) # 记录异常点索引
        
        filtered_camera_points = np.array(filtered_camera_points)
        filtered_robot_points = np.array(filtered_robot_points)

        if len(outlier_indices) > 0:
            print(f"已剔除异常点 (索引): {outlier_indices}")
            print(f"剩余点数: {len(filtered_camera_points)}")
        else:
            print("未检测到异常点。")
            
        if len(filtered_camera_points) < 3:
            print("剔除异常点后，剩余点数不足3个，无法重新计算。使用初始变换矩阵。")
            final_transformation_matrix = initial_transformation_matrix
            final_errors = initial_errors
            final_mean_error = initial_mean_error
            final_max_error = initial_max_error
        else:
            # 第二次计算：使用剔除异常点后的点
            print("\n--- 第二次计算 (剔除异常点后) ---")
            final_transformation_matrix = calculate_transformation_matrix(filtered_camera_points, filtered_robot_points)
            
            final_errors = []
            for i in range(len(filtered_camera_points)):
                camera_homo = np.append(filtered_camera_points[i], 1)
                robot_predicted_homo = final_transformation_matrix @ camera_homo
                robot_predicted = robot_predicted_homo[:3]
                error = np.linalg.norm(filtered_robot_points[i] - robot_predicted)
                final_errors.append(error)
                print(f"点{i+1:2d} (过滤后): 误差{error:6.2f}mm") # 注意这里打印的是过滤后的点索引

            final_mean_error = np.mean(final_errors)
            final_max_error = np.max(final_errors)
            print(f"\n最终平均误差: {final_mean_error:6.2f}mm")
            print(f"最终最大误差: {final_max_error:6.2f}mm")

        print("\n计算得到的最终从相机到机械臂的变换矩阵 T_camera_to_robot:")
        for row in final_transformation_matrix:
            print("   [{:10.6f}, {:10.6f}, {:10.6f}, {:10.2f}]".format(row[0], row[1], row[2], row[3]))

    except ValueError as e:
        print(f"计算错误: {e}")
