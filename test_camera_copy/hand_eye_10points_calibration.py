#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
10点手眼标定变换矩阵计算脚本
确保使用所有10个标定点进行计算
"""
import numpy as np
import math

def calculate_10point_hand_eye_transformation():
    """使用10个标定点计算手眼标定变换矩阵"""
    print("🎯 10点手眼标定变换矩阵计算")
    print("=" * 60)
    
    # 你的10个标定点数据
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
    
    # 验证数据点数量
    num_camera_points = len(camera_points)
    num_robot_points = len(robot_points)
    print(f"📊 数据验证:")
    print(f"   相机坐标点数量: {num_camera_points}")
    print(f"   机械臂坐标点数量: {num_robot_points}")
    
    if num_camera_points != 10 or num_robot_points != 10:
        print("❌ 错误：标定点数量不是10个！")
        return None, None
    
    if num_camera_points != num_robot_points:
        print("❌ 错误：相机和机械臂的标定点数量不匹配！")
        return None, None
    
    print("✅ 数据验证通过，确实使用10个标定点")
    
    print(f"\n📋 所有10个标定点数据:")
    for i in range(num_camera_points):
        print(f"点{i+1:2d}: 相机({camera_points[i,0]:7.1f}, {camera_points[i,1]:7.1f}, {camera_points[i,2]:7.1f}) → 机械臂({robot_points[i,0]:8.1f}, {robot_points[i,1]:7.1f}, {robot_points[i,2]:8.1f})")
    
    # 方法1: 简单平移偏移分析（使用全部10个点）
    print(f"\n📐 方法1: 简单平移偏移分析 (使用全部{num_camera_points}个点)")
    offsets = robot_points - camera_points
    mean_offset = np.mean(offsets, axis=0)
    offset_std = np.std(offsets, axis=0)
    
    print(f"所有{num_camera_points}个点的偏移值:")
    for i in range(num_camera_points):
        print(f"点{i+1:2d}: ({offsets[i,0]:7.1f}, {offsets[i,1]:7.1f}, {offsets[i,2]:7.1f})")
    
    print(f"\n统计结果 (基于{num_camera_points}个点):")
    print(f"平均偏移: ({mean_offset[0]:7.1f}, {mean_offset[1]:7.1f}, {mean_offset[2]:7.1f})")
    print(f"标准差:   ({offset_std[0]:7.1f}, {offset_std[1]:7.1f}, {offset_std[2]:7.1f})")
    
    # 验证简单偏移的精度（使用全部10个点）
    print(f"\n🧪 简单偏移验证 (使用全部{num_camera_points}个点):")
    errors = []
    for i in range(num_camera_points):
        predicted = camera_points[i] + mean_offset
        actual = robot_points[i]
        error = np.linalg.norm(actual - predicted)
        errors.append(error)
        print(f"点{i+1:2d}: 误差{error:6.1f}mm")
    
    mean_error = np.mean(errors)
    max_error = np.max(errors)
    min_error = np.min(errors)
    print(f"\n简单偏移法精度统计:")
    print(f"   平均误差: {mean_error:6.1f}mm")
    print(f"   最大误差: {max_error:6.1f}mm")
    print(f"   最小误差: {min_error:6.1f}mm")
    
    # 方法2: 完整变换矩阵计算（使用全部10个点的SVD方法）
    print(f"\n📊 方法2: 完整变换矩阵计算 (使用全部{num_camera_points}个点的SVD)")
    
    # 计算中心点（使用全部10个点）
    camera_center = np.mean(camera_points, axis=0)
    robot_center = np.mean(robot_points, axis=0)
    
    print(f"质心计算 (基于{num_camera_points}个点):")
    print(f"相机质心: ({camera_center[0]:7.1f}, {camera_center[1]:7.1f}, {camera_center[2]:7.1f})")
    print(f"机械臂质心: ({robot_center[0]:8.1f}, {robot_center[1]:7.1f}, {robot_center[2]:8.1f})")
    
    # 去中心化（使用全部10个点）
    camera_centered = camera_points - camera_center
    robot_centered = robot_points - robot_center
    
    print(f"\n去中心化数据预览:")
    for i in range(min(3, num_camera_points)):
        print(f"点{i+1}: 相机({camera_centered[i,0]:7.1f}, {camera_centered[i,1]:7.1f}, {camera_centered[i,2]:7.1f}) → 机械臂({robot_centered[i,0]:8.1f}, {robot_centered[i,1]:7.1f}, {robot_centered[i,2]:8.1f})")
    print("...")
    
    # 使用SVD计算旋转矩阵（基于全部10个点）
    print(f"\n🔧 SVD分解计算 (基于{num_camera_points}×3矩阵):")
    H = camera_centered.T @ robot_centered
    print(f"协方差矩阵H形状: {H.shape}")
    
    U, S, Vt = np.linalg.svd(H)
    print(f"SVD奇异值: {S}")
    
    R = Vt.T @ U.T
    
    # 确保是右手坐标系
    det_R = np.linalg.det(R)
    print(f"旋转矩阵行列式: {det_R:.6f}")
    
    if det_R < 0:
        print("⚠️ 检测到左手坐标系，修正为右手坐标系")
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
        print(f"修正后行列式: {np.linalg.det(R):.6f}")
    
    # 计算平移向量
    t = robot_center - R @ camera_center
    
    # 构建4x4齐次变换矩阵
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    
    print(f"\n🔄 旋转矩阵 R:")
    for i in range(3):
        print(f"   [{R[i,0]:9.6f} {R[i,1]:9.6f} {R[i,2]:9.6f}]")
    
    print(f"\n➡️ 平移向量 t:")
    print(f"   [{t[0]:9.1f} {t[1]:9.1f} {t[2]:9.1f}]")
    
    print(f"\n📋 完整变换矩阵 T:")
    for i in range(4):
        if i < 3:
            print(f"   [{T[i,0]:9.6f} {T[i,1]:9.6f} {T[i,2]:9.6f} {T[i,3]:10.1f}]")
        else:
            print(f"   [{T[i,0]:9.1f} {T[i,1]:9.1f} {T[i,2]:9.1f} {T[i,3]:10.1f}]")
    
    # 计算旋转角度
    sy = math.sqrt(R[0,0]**2 + R[1,0]**2)
    singular = sy < 1e-6
    
    if not singular:
        x_angle = math.atan2(R[2,1], R[2,2])
        y_angle = math.atan2(-R[2,0], sy)
        z_angle = math.atan2(R[1,0], R[0,0])
    else:
        x_angle = math.atan2(-R[1,2], R[1,1])
        y_angle = math.atan2(-R[2,0], sy)
        z_angle = 0
    
    print(f"\n🔄 欧拉角 (XYZ顺序):")
    print(f"   绕X轴: {math.degrees(x_angle):8.2f}°")
    print(f"   绕Y轴: {math.degrees(y_angle):8.2f}°")
    print(f"   绕Z轴: {math.degrees(z_angle):8.2f}°")
    
    # 验证完整变换精度（使用全部10个点）
    print(f"\n🧪 完整变换验证 (使用全部{num_camera_points}个点):")
    transform_errors = []
    for i in range(num_camera_points):
        # 应用变换
        camera_homo = np.append(camera_points[i], 1)
        robot_predicted_homo = T @ camera_homo
        robot_predicted = robot_predicted_homo[:3]
        
        actual = robot_points[i]
        error = np.linalg.norm(actual - robot_predicted)
        transform_errors.append(error)
        
        print(f"点{i+1:2d}: 误差{error:6.2f}mm")
    
    transform_mean_error = np.mean(transform_errors)
    transform_max_error = np.max(transform_errors)
    transform_min_error = np.min(transform_errors)
    
    print(f"\n完整变换法精度统计:")
    print(f"   平均误差: {transform_mean_error:6.2f}mm")
    print(f"   最大误差: {transform_max_error:6.2f}mm")
    print(f"   最小误差: {transform_min_error:6.2f}mm")
    
    # 结论和建议
    print(f"\n🎯 方法对比和建议:")
    print(f"   简单偏移法:  平均误差 {mean_error:6.1f}mm, 最大误差 {max_error:6.1f}mm")
    print(f"   完整变换法:  平均误差 {transform_mean_error:6.2f}mm, 最大误差 {transform_max_error:6.2f}mm")
    
    if transform_max_error < max_error:
        print(f"✅ 推荐使用完整变换矩阵 (精度更高)")
        recommended_method = "transform"
    else:
        print(f"✅ 推荐使用简单平移偏移 (精度更高)")
        recommended_method = "offset"
    
    # 输出代码
    print(f"\n💻 推荐方法的Python代码:")
    
    if recommended_method == "offset":
        print(f"# 简单平移偏移方法 (基于{num_camera_points}个标定点)")
        print(f"def camera_to_robot_simple(camera_x, camera_y, camera_z):")
        print(f"    robot_x = camera_x + ({mean_offset[0]:7.1f})")
        print(f"    robot_y = camera_y + ({mean_offset[1]:7.1f})")  
        print(f"    robot_z = camera_z + ({mean_offset[2]:7.1f})")
        print(f"    return robot_x, robot_y, robot_z")
    
    print(f"\n# 完整变换矩阵方法 (基于{num_camera_points}个标定点)")
    print(f"import numpy as np")
    print(f"")
    print(f"# 手眼标定变换矩阵 (10点SVD计算)")
    print(f"T_camera_to_robot = np.array([")
    for i in range(4):
        if i < 3:
            print(f"    [{T[i,0]:11.6f}, {T[i,1]:11.6f}, {T[i,2]:11.6f}, {T[i,3]:11.1f}]{',' if i < 3 else ''}")
        else:
            print(f"    [{T[i,0]:11.1f}, {T[i,1]:11.1f}, {T[i,2]:11.1f}, {T[i,3]:11.1f}]")
    print(f"])")
    print(f"")
    print(f"def camera_to_robot_transform(camera_x, camera_y, camera_z):")
    print(f"    \"\"\"使用完整变换矩阵进行坐标转换\"\"\"")
    print(f"    camera_homo = np.array([camera_x, camera_y, camera_z, 1])")
    print(f"    robot_homo = T_camera_to_robot @ camera_homo")
    print(f"    return robot_homo[0], robot_homo[1], robot_homo[2]")
    
    # 测试示例
    print(f"\n🧪 测试示例:")
    test_camera = [100, 50, 300]
    
    # 使用简单偏移
    test_robot_simple = [test_camera[0] + mean_offset[0], 
                        test_camera[1] + mean_offset[1], 
                        test_camera[2] + mean_offset[2]]
    
    # 使用完整变换
    test_camera_homo = np.array([test_camera[0], test_camera[1], test_camera[2], 1])
    test_robot_transform = T @ test_camera_homo
    
    print(f"输入相机坐标: ({test_camera[0]}, {test_camera[1]}, {test_camera[2]})")
    print(f"简单偏移结果: ({test_robot_simple[0]:7.1f}, {test_robot_simple[1]:7.1f}, {test_robot_simple[2]:7.1f})")
    print(f"完整变换结果: ({test_robot_transform[0]:7.1f}, {test_robot_transform[1]:7.1f}, {test_robot_transform[2]:7.1f})")
    
    return mean_offset, T

if __name__ == "__main__":
    print("🚀 开始计算10点手眼标定变换矩阵...")
    print("确保使用所有10个标定点进行精确计算\n")
    
    mean_offset, transform_matrix = calculate_10point_hand_eye_transformation()
    
    if mean_offset is not None and transform_matrix is not None:
        print("\n✅ 10点手眼标定计算完成！")
        print("✅ 已确认使用了所有10个标定点")
    else:
        print("\n❌ 计算失败！")