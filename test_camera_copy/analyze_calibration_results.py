#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
手眼标定结果分析工具
分析IntrinsicMatrix.npz文件和其他标定结果
"""

import numpy as np
import os
import cv2
from pathlib import Path

def analyze_intrinsic_matrix(npz_file_path):
    """分析相机内参矩阵"""
    print(f"正在分析文件: {npz_file_path}")
    
    try:
        # 加载npz文件
        data = np.load(npz_file_path)
        
        print("\n=== NPZ文件内容 ===")
        print(f"包含的键: {list(data.keys())}")
        
        # 分析每个数组
        for key in data.keys():
            array = data[key]
            print(f"\n键 '{key}':")
            print(f"  形状: {array.shape}")
            print(f"  数据类型: {array.dtype}")
            print(f"  数值:\n{array}")
            
            # 如果是相机内参矩阵
            if 'intrinsic' in key.lower() or 'camera' in key.lower() or key == 'mtx':
                print(f"  >>> 这可能是相机内参矩阵")
                if array.shape == (3, 3):
                    fx, fy = array[0,0], array[1,1]
                    cx, cy = array[0,2], array[1,2]
                    print(f"      焦距 fx: {fx:.2f}, fy: {fy:.2f}")
                    print(f"      主点 cx: {cx:.2f}, cy: {cy:.2f}")
                    
            # 如果是畸变系数
            elif 'dist' in key.lower() or 'distortion' in key.lower():
                print(f"  >>> 这可能是畸变系数")
                if len(array.shape) == 1 or (len(array.shape) == 2 and array.shape[0] == 1):
                    dist_coeffs = array.flatten()
                    print(f"      k1: {dist_coeffs[0]:.6f}")
                    if len(dist_coeffs) > 1:
                        print(f"      k2: {dist_coeffs[1]:.6f}")
                    if len(dist_coeffs) > 2:
                        print(f"      p1: {dist_coeffs[2]:.6f}")
                    if len(dist_coeffs) > 3:
                        print(f"      p2: {dist_coeffs[3]:.6f}")
                    if len(dist_coeffs) > 4:
                        print(f"      k3: {dist_coeffs[4]:.6f}")
                        
            # 如果是变换矩阵
            elif array.shape == (4, 4):
                print(f"  >>> 这可能是4x4变换矩阵")
                print(f"      旋转部分:\n{array[:3,:3]}")
                print(f"      平移部分: {array[:3,3]}")
                
                # 计算旋转角度
                rotation_matrix = array[:3,:3]
                try:
                    rvec, _ = cv2.Rodrigues(rotation_matrix)
                    angle = np.linalg.norm(rvec) * 180 / np.pi
                    print(f"      旋转角度: {angle:.2f}度")
                except:
                    pass
                    
        return data
        
    except Exception as e:
        print(f"分析失败: {e}")
        return None

def analyze_transforms_folder(folder_path):
    """分析FinalTransforms文件夹"""
    print(f"\n=== 分析变换矩阵文件夹: {folder_path} ===")
    
    if not os.path.exists(folder_path):
        print(f"文件夹不存在: {folder_path}")
        return
    
    # 列出所有文件
    files = os.listdir(folder_path)
    print(f"找到文件: {files}")
    
    for file in files:
        file_path = os.path.join(folder_path, file)
        print(f"\n--- 分析文件: {file} ---")
        
        try:
            if file.endswith('.txt'):
                # 读取文本文件
                with open(file_path, 'r', encoding='utf-8') as f:
                    content = f.read()
                print(content)
            elif file.endswith('.npy'):
                # 读取numpy文件
                data = np.load(file_path)
                print(f"形状: {data.shape}")
                print(f"内容:\n{data}")
                
                if data.shape == (4, 4):
                    print("\n>>> 这是一个4x4变换矩阵")
                    print(f"旋转矩阵:\n{data[:3,:3]}")
                    print(f"平移向量: {data[:3,3]}")
                    
                    # 计算平移距离
                    translation_distance = np.linalg.norm(data[:3,3])
                    print(f"平移距离: {translation_distance:.3f} 米")
                    
        except Exception as e:
            print(f"读取文件失败: {e}")

def main():
    base_path = "/mnt/c/xc robot/mvp-1/xc-robot"
    
    # 分析IntrinsicMatrix.npz
    npz_path = os.path.join(base_path, "IntrinsicMatrix.npz")
    intrinsic_data = analyze_intrinsic_matrix(npz_path)
    
    # 分析FinalTransforms文件夹
    transforms_folder = os.path.join(base_path, "FinalTransforms")
    analyze_transforms_folder(transforms_folder)
    
    # 检查重投影误差图像
    error_image_path = os.path.join(base_path, "ReprojectionError.png")
    if os.path.exists(error_image_path):
        print(f"\n=== 重投影误差图像存在: {error_image_path} ===")
        print("请查看该图像来评估标定质量")
    else:
        print("\n重投影误差图像不存在")
    
    # 检查DetectedCorners文件夹
    corners_folder = os.path.join(base_path, "DetectedCorners")
    if os.path.exists(corners_folder):
        print(f"\n=== 角点检测文件夹存在: {corners_folder} ===")
        files = os.listdir(corners_folder)
        print(f"包含 {len(files)} 个文件")
        for f in files[:5]:  # 只显示前5个文件名
            print(f"  - {f}")
        if len(files) > 5:
            print(f"  ... 还有 {len(files)-5} 个文件")
    else:
        print("\n角点检测文件夹不存在")

if __name__ == "__main__":
    main()