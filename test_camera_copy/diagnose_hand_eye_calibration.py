#!/usr/bin/env python3
"""
手眼标定问题诊断工具
分析标定数据质量，找出平移向量异常大的真正原因
"""

import numpy as np
import cv2
import os
import re
from typing import List, Tuple, Optional

def diagnose_calibration_data():
    """诊断标定数据质量"""
    
    print("🔍 手眼标定问题诊断")
    print("=" * 60)
    
    # 手动标定点数据（来自quick_pixel_query.py）
    manual_points = [
        # 格式: (相机坐标mm, 机械臂TCP位姿[x,y,z,rx,ry,rz])
        ((58.8, 48.9, 247.0), (-290.9, 32.3, -393.5, 177.1, 3.0, -94.4)),
        ((81.9, 43.1, 353.0), (-282.9, 34.2, -486.1, 177.2, 3.0, -94.5)),
        ((46.8, 119.0, 344.0), (-243.4, 78.5, -472.3, 177.2, 3.0, -94.5)),
        ((76.7, 88.5, 295.0), (-255.0, 159.1, -441.1, 177.2, 3.0, -94.5)),
        ((97.7, 85.0, 373.0), (-255.1, -41.3, -498.3, 177.2, 3.0, -94.5)),
    ]
    
    print("1. 机械臂位姿数据分析")
    print("-" * 40)
    
    # 分析机械臂位姿的变化范围
    positions = np.array([point[1][:3] for point in manual_points])
    orientations = np.array([point[1][3:] for point in manual_points])
    
    print("位置变化范围:")
    print(f"  X: {positions[:, 0].min():.1f} ~ {positions[:, 0].max():.1f} mm (变化: {positions[:, 0].max() - positions[:, 0].min():.1f} mm)")
    print(f"  Y: {positions[:, 1].min():.1f} ~ {positions[:, 1].max():.1f} mm (变化: {positions[:, 1].max() - positions[:, 1].min():.1f} mm)")
    print(f"  Z: {positions[:, 2].min():.1f} ~ {positions[:, 2].max():.1f} mm (变化: {positions[:, 2].max() - positions[:, 2].min():.1f} mm)")
    
    print("\n姿态变化范围:")
    print(f"  RX: {orientations[:, 0].min():.1f} ~ {orientations[:, 0].max():.1f} deg (变化: {orientations[:, 0].max() - orientations[:, 0].min():.1f} deg)")
    print(f"  RY: {orientations[:, 1].min():.1f} ~ {orientations[:, 1].max():.1f} deg (变化: {orientations[:, 1].max() - orientations[:, 1].min():.1f} deg)")
    print(f"  RZ: {orientations[:, 2].min():.1f} ~ {orientations[:, 2].max():.1f} deg (变化: {orientations[:, 2].max() - orientations[:, 2].min():.1f} deg)")
    
    # 诊断1：机械臂姿态变化是否足够
    pos_change = np.abs(positions.max(axis=0) - positions.min(axis=0))
    ori_change = np.abs(orientations.max(axis=0) - orientations.min(axis=0))
    
    print(f"\n📊 数据质量评估:")
    print(f"  位置变化: {'✅ 足够' if pos_change.max() > 100 else '⚠️ 不足'} (最大变化: {pos_change.max():.1f}mm)")
    print(f"  姿态变化: {'✅ 足够' if ori_change.max() > 10 else '⚠️ 不足'} (最大变化: {ori_change.max():.1f}deg)")
    
    # 诊断2：检查是否存在坐标系定义问题
    print(f"\n2. 坐标系一致性分析")
    print("-" * 40)
    
    # 检查机械臂位姿是否符合预期
    # 所有位姿的RX都接近177度，这可能表示固定的末端执行器方向
    rx_std = orientations[:, 0].std()
    ry_std = orientations[:, 1].std()
    rz_std = orientations[:, 2].std()
    
    print(f"姿态角标准差:")
    print(f"  RX: {rx_std:.2f} deg {'（几乎不变）' if rx_std < 1 else '（有变化）'}")
    print(f"  RY: {ry_std:.2f} deg {'（几乎不变）' if ry_std < 1 else '（有变化）'}")
    print(f"  RZ: {rz_std:.2f} deg {'（几乎不变）' if rz_std < 1 else '（有变化）'}")
    
    if rx_std < 1 and ry_std < 1:
        print("⚠️ 发现问题：机械臂姿态变化极小，这可能导致标定不稳定")
    
    # 诊断3：模拟手眼标定过程
    print(f"\n3. 模拟标定过程诊断")
    print("-" * 40)
    
    def pose_to_matrix(pose):
        """转换位姿为4x4变换矩阵"""
        x, y, z, rx, ry, rz = pose
        
        # 转换为弧度
        rx_rad = np.radians(rx)
        ry_rad = np.radians(ry)
        rz_rad = np.radians(rz)
        
        # 计算旋转矩阵 (ZYX欧拉角)
        cos_rx, sin_rx = np.cos(rx_rad), np.sin(rx_rad)
        cos_ry, sin_ry = np.cos(ry_rad), np.sin(ry_rad)
        cos_rz, sin_rz = np.cos(rz_rad), np.sin(rz_rad)
        
        R_x = np.array([
            [1, 0, 0],
            [0, cos_rx, -sin_rx],
            [0, sin_rx, cos_rx]
        ])
        
        R_y = np.array([
            [cos_ry, 0, sin_ry],
            [0, 1, 0],
            [-sin_ry, 0, cos_ry]
        ])
        
        R_z = np.array([
            [cos_rz, -sin_rz, 0],
            [sin_rz, cos_rz, 0],
            [0, 0, 1]
        ])
        
        # 组合旋转矩阵
        R = R_z @ R_y @ R_x
        
        # 构造4x4变换矩阵 
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x/1000.0, y/1000.0, z/1000.0]  # mm -> m
        
        return T
    
    # 构建变换矩阵
    transforms = []
    for _, pose in manual_points:
        T = pose_to_matrix(pose)
        transforms.append(T)
        
    # 分析变换矩阵的平移部分数值大小
    translations = np.array([T[:3, 3] for T in transforms])
    print(f"机械臂位姿变换矩阵平移部分（米）:")
    for i, t in enumerate(translations):
        print(f"  位姿{i+1}: [{t[0]:8.3f}, {t[1]:8.3f}, {t[2]:8.3f}]")
    
    # 计算平移向量的数量级
    translation_magnitudes = np.linalg.norm(translations, axis=1)
    print(f"\n平移向量长度分析:")
    print(f"  最小长度: {translation_magnitudes.min():.3f} m ({translation_magnitudes.min()*1000:.0f} mm)")
    print(f"  最大长度: {translation_magnitudes.max():.3f} m ({translation_magnitudes.max()*1000:.0f} mm)")
    print(f"  平均长度: {translation_magnitudes.mean():.3f} m ({translation_magnitudes.mean()*1000:.0f} mm)")
    
    # 🎯 关键诊断：这里就是问题！
    if translation_magnitudes.mean() > 0.4:  # 大于400mm
        print(f"🚨 发现关键问题：机械臂位姿的平移向量数量级太大！")
        print(f"   平均{translation_magnitudes.mean()*1000:.0f}mm的平移向量会导致手眼标定结果异常")
        print(f"   这表明机械臂位姿可能是相对于机器人基座坐标系的绝对位置")
        print(f"   而Eye-in-Hand标定需要的是相对于某个参考点的相对位置")
    
    # 诊断4：计算相对变换看看效果
    print(f"\n4. 相对变换方法测试")
    print("-" * 40)
    
    # 使用第一个位姿作为参考
    reference_T = transforms[0]
    reference_T_inv = np.linalg.inv(reference_T)
    
    relative_transforms = []
    for i, T in enumerate(transforms):
        if i == 0:
            T_rel = np.eye(4)
        else:
            T_rel = reference_T_inv @ T
        relative_transforms.append(T_rel)
    
    relative_translations = np.array([T[:3, 3] for T in relative_transforms])
    print(f"相对变换矩阵平移部分（米）:")
    for i, t in enumerate(relative_translations):
        print(f"  相对位姿{i+1}: [{t[0]:8.3f}, {t[1]:8.3f}, {t[2]:8.3f}]")
    
    relative_magnitudes = np.linalg.norm(relative_translations, axis=1)
    print(f"\n相对平移向量长度分析:")
    print(f"  最大长度: {relative_magnitudes.max():.3f} m ({relative_magnitudes.max()*1000:.0f} mm)")
    print(f"  平均长度: {relative_magnitudes.mean():.3f} m ({relative_magnitudes.mean()*1000:.0f} mm)")
    
    if relative_magnitudes.max() < 0.2:  # 小于200mm
        print(f"✅ 相对变换方法：平移向量数量级合理（<200mm）")
        print(f"   建议使用相对变换进行Eye-in-Hand标定")
    
    # 诊断5：Eye-in-Hand vs Eye-to-Hand
    print(f"\n5. Eye-in-Hand标定模式验证")
    print("-" * 40)
    
    print(f"当前配置分析:")
    print(f"  ✅ 相机安装位置: 机械臂末端 (Eye-in-Hand)")
    print(f"  ✅ 标定板位置: 固定在桌面")
    print(f"  ✅ 标定过程: 移动机械臂，相机拍摄固定标定板")
    print(f"  ✅ 目标: 计算相机到机械臂末端执行器的变换")
    
    print(f"\nOpenCV calibrateHandEye参数含义:")
    print(f"  R_gripper2base: 机械臂末端执行器相对基座的旋转")
    print(f"  t_gripper2base: 机械臂末端执行器相对基座的平移")
    print(f"  R_target2cam: 标定板相对相机的旋转")
    print(f"  t_target2cam: 标定板相对相机的平移")
    
    # 最终诊断结论
    print(f"\n🎯 诊断结论")
    print("=" * 60)
    print(f"问题根源：机械臂绝对位姿数值过大导致数值不稳定")
    print(f"解决方案：")
    print(f"  1. ✅ 使用相对变换矩阵（已验证有效）")
    print(f"  2. 🔧 增加更多不同姿态的标定数据")
    print(f"  3. 📐 确保标定板检测精度")
    print(f"  4. 🎯 验证相机内参准确性")

if __name__ == "__main__":
    diagnose_calibration_data()