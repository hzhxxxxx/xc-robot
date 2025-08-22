#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
分析之前的变换矩阵
"""

import numpy as np

def analyze_previous_transform():
    """分析之前的变换矩阵"""
    
    # 之前的变换矩阵
    previous_transform = np.array([
        [-0.233311, -0.865085,  0.444064, -329.8],
        [-0.972278,  0.200238, -0.120748,  125.2],
        [ 0.015539, -0.459926, -0.887821, -129.9],
        [      0.0,       0.0,       0.0,    1.0]
    ])
    
    print("之前的变换矩阵:")
    print(previous_transform)
    
    # 提取平移向量
    translation = previous_transform[:3, 3]
    print(f"\n平移向量: {translation}")
    print(f"单位看起来像: 毫米 (mm)")
    
    # 计算欧几里得距离
    distance_mm = np.linalg.norm(translation)
    distance_cm = distance_mm / 10.0
    
    print(f"\n欧几里得距离:")
    print(f"  {distance_mm:.2f} 毫米")
    print(f"  {distance_cm:.2f} 厘米")
    
    # 分析各方向分量
    print(f"\n各方向分量 (毫米):")
    print(f"  X方向: {translation[0]:.1f} mm")
    print(f"  Y方向: {translation[1]:.1f} mm") 
    print(f"  Z方向: {translation[2]:.1f} mm")
    
    # 转换为厘米
    print(f"\n各方向分量 (厘米):")
    print(f"  X方向: {translation[0]/10:.1f} cm")
    print(f"  Y方向: {translation[1]/10:.1f} cm")
    print(f"  Z方向: {translation[2]/10:.1f} cm")
    
    # 分析旋转矩阵
    rotation = previous_transform[:3, :3]
    print(f"\n旋转矩阵:")
    print(rotation)
    
    # 检查是否为有效旋转矩阵
    det_R = np.linalg.det(rotation)
    print(f"旋转矩阵行列式: {det_R:.6f} (应该接近±1)")
    
    # 计算旋转角度
    try:
        import cv2
        rvec, _ = cv2.Rodrigues(rotation)
        angle = np.linalg.norm(rvec) * 180.0 / np.pi
        print(f"总旋转角度: {angle:.2f}度")
        print(f"旋转向量: {rvec.flatten()}")
    except Exception as e:
        print(f"旋转角度计算失败: {e}")
    
    return distance_cm, translation

if __name__ == "__main__":
    distance, translation = analyze_previous_transform()
    
    print(f"\n" + "="*50)
    print(f"总结: 之前的变换矩阵显示相机到末端距离为 {distance:.1f} 厘米")
    print("="*50)