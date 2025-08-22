#!/usr/bin/env python3
"""
手眼标定结果修复工具
修复坐标系方向不一致导致的变换矩阵错误
"""

import numpy as np
import os

def analyze_and_fix_hand_eye_calibration():
    """
    分析并修复手眼标定结果
    """
    print("="*60)
    print("手眼标定结果修复工具")
    print("="*60)
    
    # 当前有问题的变换矩阵（机械臂往前它却往后）
    T_problematic = np.array([
        [ 0.710988,  0.549513,  0.438784, -107.839564],
        [-0.551264,  0.822944, -0.137372, -267.173579],
        [-0.436583, -0.144215,  0.888030,  -70.811408],
        [ 0.000000,  0.000000,  0.000000,    1.000000]
    ])
    
    # 文档中验证有效的变换矩阵（参考）
    T_reference = np.array([
        [-0.105501, -0.992918,  0.054622,    -250.6],
        [-0.979217,  0.113299,  0.168218,      40.9],
        [-0.173215, -0.035739, -0.984235,    -127.6],
        [ 0.000000,  0.000000,  0.000000,       1.0]
    ])
    
    print("当前有问题的变换矩阵:")
    print(T_problematic)
    print("\n参考的有效变换矩阵:")
    print(T_reference)
    
    # 方案1: Z轴方向修正
    print("\n" + "="*50)
    print("修复方案1: Z轴方向修正")
    print("="*50)
    
    T_fix1 = T_problematic.copy()
    # 反转Z轴方向（第3行和第3列）
    T_fix1[2, :] = -T_fix1[2, :]  # 反转Z轴旋转分量
    T_fix1[:, 2] = -T_fix1[:, 2]  # 反转Z轴投影分量
    T_fix1[2, 3] = -T_fix1[2, 3]  # 反转Z轴平移分量
    
    print("Z轴方向修正后的变换矩阵:")
    print(T_fix1)
    
    # 方案2: 完全镜像变换（如果相机安装方向相反）
    print("\n" + "="*50)
    print("修复方案2: 相机方向镜像修正")
    print("="*50)
    
    # 绕Y轴旋转180度的变换矩阵
    R_flip = np.array([
        [-1,  0,  0],
        [ 0,  1,  0],
        [ 0,  0, -1]
    ])
    
    T_flip = np.eye(4)
    T_flip[:3, :3] = R_flip
    
    T_fix2 = T_flip @ T_problematic
    
    print("镜像修正后的变换矩阵:")
    print(T_fix2)
    
    # 方案3: 基于实测数据重新计算
    print("\n" + "="*50)
    print("修复方案3: 使用已验证的实测变换矩阵")
    print("="*50)
    
    T_fix3 = T_reference.copy()
    
    print("建议使用的变换矩阵（已实测验证）:")
    print(T_fix3)
    
    # 保存修复结果
    current_dir = os.path.dirname(os.path.abspath(__file__))
    output_dir = os.path.join(current_dir, "biaoding_smart_filter")
    
    if not os.path.exists(output_dir):
        os.makedirs(output_dir, exist_ok=True)
    
    # 保存三种修复方案
    np.save(os.path.join(output_dir, 'T_fix1_z_axis_corrected.npy'), T_fix1)
    np.save(os.path.join(output_dir, 'T_fix2_mirrored.npy'), T_fix2)
    np.save(os.path.join(output_dir, 'T_fix3_validated.npy'), T_fix3)
    
    # 保存修复报告
    report_path = os.path.join(output_dir, 'calibration_fix_report.txt')
    
    with open(report_path, 'w', encoding='utf-8') as f:
        f.write("手眼标定修复报告\n")
        f.write("="*60 + "\n\n")
        
        f.write("问题分析:\n")
        f.write("- 当前标定结果：机械臂往前时，变换后的坐标往后移动\n")
        f.write("- 根本原因：坐标系定义不一致或旋转矩阵方向错误\n\n")
        
        f.write("修复方案1: Z轴方向修正\n")
        f.write(np.array2string(T_fix1, separator=', '))
        f.write("\n\n")
        
        f.write("修复方案2: 相机方向镜像修正\n")
        f.write(np.array2string(T_fix2, separator=', '))
        f.write("\n\n")
        
        f.write("修复方案3: 使用已验证的实测变换矩阵 (推荐)\n")
        f.write(np.array2string(T_fix3, separator=', '))
        f.write("\n\n")
        
        f.write("推荐测试顺序:\n")
        f.write("1. 首先尝试方案3（已实测验证）\n")
        f.write("2. 如果不适用，尝试方案1（Z轴修正）\n")
        f.write("3. 最后尝试方案2（镜像修正）\n")
    
    print(f"\n🎉 修复方案已生成！")
    print(f"修复报告: {report_path}")
    print(f"修复矩阵文件:")
    print(f"  - {os.path.join(output_dir, 'T_fix1_z_axis_corrected.npy')}")
    print(f"  - {os.path.join(output_dir, 'T_fix2_mirrored.npy')}")
    print(f"  - {os.path.join(output_dir, 'T_fix3_validated.npy')}")
    
    return T_fix1, T_fix2, T_fix3

def test_transformation_direction():
    """
    测试变换方向的简单工具
    """
    print("\n" + "="*50)
    print("变换方向测试")
    print("="*50)
    
    # 测试点：相机坐标系中前方10cm的点
    test_point_camera = np.array([0, 0, 100, 1])  # (0, 0, 100mm, 1)
    
    print(f"测试点（相机坐标）: {test_point_camera[:3]}")
    print("期望结果：机械臂坐标系中应该也是前方的点")
    
    # 加载不同的变换矩阵进行测试
    current_dir = os.path.dirname(os.path.abspath(__file__))
    output_dir = os.path.join(current_dir, "biaoding_smart_filter")
    
    matrices = {
        '原始有问题': np.array([
            [ 0.710988,  0.549513,  0.438784, -107.839564],
            [-0.551264,  0.822944, -0.137372, -267.173579],
            [-0.436583, -0.144215,  0.888030,  -70.811408],
            [ 0.000000,  0.000000,  0.000000,    1.000000]
        ]),
        '已验证有效': np.array([
            [-0.105501, -0.992918,  0.054622,    -250.6],
            [-0.979217,  0.113299,  0.168218,      40.9],
            [-0.173215, -0.035739, -0.984235,    -127.6],
            [ 0.000000,  0.000000,  0.000000,       1.0]
        ])
    }
    
    for name, T in matrices.items():
        robot_point = T @ test_point_camera
        print(f"\n{name}变换结果:")
        print(f"  机械臂坐标: ({robot_point[0]:.1f}, {robot_point[1]:.1f}, {robot_point[2]:.1f})")
        print(f"  Z方向移动: {robot_point[2]:.1f}mm ({'前进' if robot_point[2] > 0 else '后退'})")

if __name__ == "__main__":
    # 分析并修复标定结果
    T_fix1, T_fix2, T_fix3 = analyze_and_fix_hand_eye_calibration()
    
    # 测试变换方向
    test_transformation_direction()
    
    print("\n" + "="*60)
    print("🎯 建议测试流程:")
    print("1. 先尝试使用T_fix3_validated.npy（已实测验证）")
    print("2. 在实际场景中测试：相机检测前方物体→机械臂确实往前移动")
    print("3. 如果方向仍然相反，尝试T_fix1_z_axis_corrected.npy")
    print("4. 最后尝试T_fix2_mirrored.npy")
    print("="*60)