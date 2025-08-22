#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import numpy as np
import math

def calculate_hand_eye_transformation():
    """计算手眼标定变换矩阵"""
    print("🎯 手眼标定变换矩阵计算")
    print("=" * 60)
    
    # 你的10个标定点数据
    camera_points = np.array([
        [58.8, 48.9, 247.0],   # 点1
        [81.9, 43.1, 353.0],   # 点2
        [46.8, 119.0, 344.0],   # 点3
        [76.7, 88.5, 295.0],
        [97.7, 85.0, 373.0],
        [-53.0, 95.5, 327.0],
        [-55.5, 101.7, 391.0],
        [35.7, 90.5, 397.0],
        [241.8, 70.1, 403.0],
        [148.7, 80.6, 448.0]
    ])
    
    robot_points = np.array([
        [-290.9, 32.3, -393.5],   # 点1
        [-282.9, 34.2, -486.1],   # 点2
        [-243.4, 78.5, -472.3],   # 点3
        [-255.0, 159.1, -441.1],
        [-255.1, -41.3, -498.3],
        [-255.4, 135.5, -437.0],
        [-252.4, 157.7, -506.3],
        [-252.4, 44.1, -516.9],
        [-243.4, -203.0, -532.2],
        [-248.5, -73.6, -560.1]
    ])
    
    num_points = len(camera_points)
    print(f"📋 标定点数量: {num_points}")
    print("\n输入数据预览:")
    for i in range(min(5, num_points)):
        print(f"点{i+1}: 相机({camera_points[i,0]:6.1f}, {camera_points[i,1]:6.1f}, {camera_points[i,2]:6.1f}) → 机械臂({robot_points[i,0]:7.1f}, {robot_points[i,1]:6.1f}, {robot_points[i,2]:7.1f})")
    if num_points > 5:
        print("...")
    
    # 方法1: 简单平移偏移分析
    print(f"\n📐 方法1: 简单平移偏移分析")
    offsets = robot_points - camera_points
    mean_offset = np.mean(offsets, axis=0)
    offset_std = np.std(offsets, axis=0)
    
    print(f"平均偏移: ({mean_offset[0]:7.1f}, {mean_offset[1]:7.1f}, {mean_offset[2]:7.1f})")
    print(f"标准差:   ({offset_std[0]:7.1f}, {offset_std[1]:7.1f}, {offset_std[2]:7.1f})")
    
    # 验证简单偏移的精度
    print(f"\n🧪 简单偏移验证:")
    errors = []
    for i in range(num_points):
        predicted = camera_points[i] + mean_offset
        actual = robot_points[i]
        error = np.linalg.norm(actual - predicted)
        errors.append(error)
        if i < 5:  # 只显示前5个
            print(f"点{i+1}: 误差{error:.1f}mm")
    
    mean_error = np.mean(errors)
    max_error = np.max(errors)
    print(f"平均误差: {mean_error:.1f}mm")
    print(f"最大误差: {max_error:.1f}mm")
    
    # 方法2: 完整变换矩阵计算 (使用最小二乘法)
    print(f"\n📊 方法2: 完整变换矩阵计算")
    
    # 计算中心点
    camera_center = np.mean(camera_points, axis=0)
    robot_center = np.mean(robot_points, axis=0)
    
    print(f"相机中心: ({camera_center[0]:6.1f}, {camera_center[1]:6.1f}, {camera_center[2]:6.1f})")
    print(f"机械臂中心: ({robot_center[0]:7.1f}, {robot_center[1]:6.1f}, {robot_center[2]:7.1f})")
    
    # 去中心化
    camera_centered = camera_points - camera_center
    robot_centered = robot_points - robot_center
    
    # 使用SVD计算旋转矩阵
    H = camera_centered.T @ robot_centered
    U, S, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    
    # 确保是右手坐标系
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    
    # 计算平移向量
    t = robot_center - R @ camera_center
    
    # 构建4x4齐次变换矩阵
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    
    print(f"\n🔄 旋转矩阵 R:")
    for i in range(3):
        print(f"   [{R[i,0]:8.5f} {R[i,1]:8.5f} {R[i,2]:8.5f}]")
    
    print(f"\n➡️ 平移向量 t:")
    print(f"   [{t[0]:8.1f} {t[1]:8.1f} {t[2]:8.1f}]")
    
    print(f"\n📋 完整变换矩阵 T:")
    for i in range(4):
        if i < 3:
            print(f"   [{T[i,0]:8.5f} {T[i,1]:8.5f} {T[i,2]:8.5f} {T[i,3]:9.1f}]")
        else:
            print(f"   [{T[i,0]:8.1f} {T[i,1]:8.1f} {T[i,2]:8.1f} {T[i,3]:9.1f}]")
    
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
    
    print(f"\n🔄 旋转角度:")
    print(f"   绕X轴: {math.degrees(x_angle):7.2f}°")
    print(f"   绕Y轴: {math.degrees(y_angle):7.2f}°")
    print(f"   绕Z轴: {math.degrees(z_angle):7.2f}°")
    
    # 验证完整变换精度
    print(f"\n🧪 完整变换验证:")
    transform_errors = []
    for i in range(num_points):
        # 应用变换
        camera_homo = np.append(camera_points[i], 1)
        robot_predicted_homo = T @ camera_homo
        robot_predicted = robot_predicted_homo[:3]
        
        actual = robot_points[i]
        error = np.linalg.norm(actual - robot_predicted)
        transform_errors.append(error)
        
        if i < 5:  # 只显示前5个
            print(f"点{i+1}: 误差{error:.2f}mm")
    
    transform_mean_error = np.mean(transform_errors)
    transform_max_error = np.max(transform_errors)
    print(f"平均误差: {transform_mean_error:.2f}mm")
    print(f"最大误差: {transform_max_error:.2f}mm")
    
    # 结论和建议
    print(f"\n🎯 最终结果:")
    
    if max_error < transform_max_error:
        print(f"✅ 推荐使用简单平移偏移 (精度: {max_error:.1f}mm)")
        print(f"\n💻 简单平移变换代码:")
        print(f"def camera_to_robot(camera_x, camera_y, camera_z):")
        print(f"    robot_x = camera_x + ({mean_offset[0]:.1f})")
        print(f"    robot_y = camera_y + ({mean_offset[1]:.1f})")  
        print(f"    robot_z = camera_z + ({mean_offset[2]:.1f})")
        print(f"    return robot_x, robot_y, robot_z")
        
    else:
        print(f"✅ 推荐使用完整变换矩阵 (精度: {transform_max_error:.2f}mm)")
    
    print(f"\n💻 完整变换矩阵代码:")
    print(f"import numpy as np")
    print(f"")
    print(f"# 手眼标定变换矩阵")
    print(f"T_camera_to_robot = np.array([")
    for i in range(4):
        if i < 3:
            print(f"    [{T[i,0]:10.6f}, {T[i,1]:10.6f}, {T[i,2]:10.6f}, {T[i,3]:10.1f}]{',' if i < 3 else ''}")
        else:
            print(f"    [{T[i,0]:10.1f}, {T[i,1]:10.1f}, {T[i,2]:10.1f}, {T[i,3]:10.1f}]")
    print(f"])")
    print(f"")
    print(f"def camera_to_robot_transform(camera_x, camera_y, camera_z):")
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
    print(f"简单偏移结果: ({test_robot_simple[0]:.1f}, {test_robot_simple[1]:.1f}, {test_robot_simple[2]:.1f})")
    print(f"完整变换结果: ({test_robot_transform[0]:.1f}, {test_robot_transform[1]:.1f}, {test_robot_transform[2]:.1f})")
    
    return mean_offset, T

if __name__ == "__main__":
    print("开始计算手眼标定变换矩阵...")
    mean_offset, transform_matrix = calculate_hand_eye_transformation()
    print("\n✅ 计算完成！")