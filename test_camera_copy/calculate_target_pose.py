#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
计算机械臂要到达物体的完整位姿
"""

import numpy as np
import cv2

def calculate_target_pose():
    """计算机械臂要到达物体的完整位姿"""
    
    # 新标定的相机到机械臂末端变换矩阵 (方法0)
    T_cam2gripper = np.array([
        [ 0.99878281,  0.01828112,  0.04581166, -0.03413313],
        [-0.0169267,   0.99941313, -0.02978047,  0.0530811 ],
        [-0.0463292,   0.02896878,  0.99850609,  0.30938637],
        [ 0.0,         0.0,         0.0,         1.0        ]
    ])
    
    # 物体在相机坐标系中的3D坐标 (转换为米)
    object_in_camera = np.array([0.0822, 0.0995, 0.298, 1.0])  # [x, y, z, 1]
    
    print("物体在相机坐标系中的位置: [82.2, 99.5, 298.0] mm")
    print("使用的手眼标定变换矩阵:")
    print(T_cam2gripper)
    
    # 将物体坐标从相机坐标系转换到机械臂末端坐标系
    object_in_gripper = T_cam2gripper @ object_in_camera
    
    print(f"\n物体在机械臂末端坐标系中的位置:")
    print(f"[{object_in_gripper[0]:.6f}, {object_in_gripper[1]:.6f}, {object_in_gripper[2]:.6f}] 米")
    print(f"[{object_in_gripper[0]*1000:.1f}, {object_in_gripper[1]*1000:.1f}, {object_in_gripper[2]*1000:.1f}] 毫米")
    
    # 现在我们需要计算机械臂末端要到达的位姿
    # 假设当前机械臂末端在某个位置 T_base2gripper_current
    # 我们需要计算 T_base2gripper_target，使得机械臂末端能接触到物体
    
    print(f"\n" + "="*70)
    print("机械臂目标位姿计算")
    print("="*70)
    
    # 目标位置：物体位置 (在机械臂末端坐标系中)
    target_position = object_in_gripper[:3]
    
    # 目标姿态：这里我们假设保持当前的抓取姿态
    # 在实际应用中，你可能需要根据物体方向调整姿态
    
    print("方案1: 机械臂末端移动到物体位置")
    print("目标位置相对于当前末端位置的偏移:")
    print(f"  X方向: {target_position[0]*1000:+.1f} mm")
    print(f"  Y方向: {target_position[1]*1000:+.1f} mm") 
    print(f"  Z方向: {target_position[2]*1000:+.1f} mm")
    
    # 如果你有当前机械臂末端的位姿，我们可以计算绝对位姿
    print(f"\n方案2: 如果你提供当前机械臂末端位姿 T_base2gripper_current")
    print("我可以计算出绝对目标位姿 T_base2gripper_target")
    
    # 抓取方向建议
    print(f"\n抓取方向分析:")
    print(f"物体距离机械臂末端: {np.linalg.norm(target_position)*1000:.1f} mm")
    
    # 转换为欧拉角（如果机械臂需要）
    rotation_matrix = T_cam2gripper[:3, :3]
    try:
        rvec, _ = cv2.Rodrigues(rotation_matrix)
        euler_angles = rvec.flatten() * 180.0 / np.pi
        print(f"相机到末端的旋转关系 (度): [{euler_angles[0]:.2f}, {euler_angles[1]:.2f}, {euler_angles[2]:.2f}]")
    except:
        print("旋转角度计算失败")
    
    return target_position

def calculate_with_current_pose():
    """如果提供当前位姿，计算目标位姿"""
    print(f"\n" + "="*70)
    print("完整位姿计算示例")
    print("="*70)
    
    # 示例：假设当前机械臂末端位姿 (需要你提供实际值)
    print("请提供当前机械臂末端位姿:")
    print("格式: [x, y, z, rx, ry, rz] 或 4x4变换矩阵")
    print("")
    print("示例计算 (假设当前位姿):")
    
    # 假设当前机械臂末端在基座标系中的位姿
    current_pose_example = np.array([
        [1, 0, 0, 0.5],    # 假设在X=500mm
        [0, 1, 0, 0.0],    # Y=0mm  
        [0, 0, 1, 0.3],    # Z=300mm
        [0, 0, 0, 1.0]
    ])
    
    print("假设当前末端位姿 (基座标系):")
    print(current_pose_example)
    
    # 物体在末端坐标系中的位置
    object_offset = np.array([0.0634, 0.1423, 0.6060, 1.0])
    
    # 计算目标位姿
    target_pose = current_pose_example.copy()
    target_pose[:3, 3] = target_pose[:3, 3] + current_pose_example[:3, :3] @ object_offset[:3]
    
    print("\n计算得到的目标位姿 (基座标系):")
    print(target_pose)
    print(f"目标位置: [{target_pose[0,3]*1000:.1f}, {target_pose[1,3]*1000:.1f}, {target_pose[2,3]*1000:.1f}] mm")

if __name__ == "__main__":
    target_pos = calculate_target_pose()
    calculate_with_current_pose()
    
    print(f"\n" + "="*70)
    print("总结:")
    print("="*70)
    print("1. 物体在机械臂末端坐标系中的偏移:")
    print(f"   [{target_pos[0]*1000:+.1f}, {target_pos[1]*1000:+.1f}, {target_pos[2]*1000:+.1f}] mm")
    print("")
    print("2. 要验证标定准确性，请:")
    print("   - 记录当前机械臂末端位姿")
    print("   - 让机械臂按上述偏移量移动") 
    print("   - 检查是否能准确到达物体位置")
    print("")
    print("3. 如果需要完整的绝对位姿计算，请提供当前机械臂末端位姿")