#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
详细变换矩阵分析工具
"""

import numpy as np
import os
import cv2

def analyze_transform_matrix(matrix, name):
    """详细分析4x4变换矩阵"""
    print(f"\n=== {name} ===")
    print(f"完整矩阵:\n{matrix}")
    
    # 提取旋转和平移
    R = matrix[:3, :3]
    t = matrix[:3, 3]
    
    print(f"\n旋转矩阵:\n{R}")
    print(f"平移向量: {t}")
    print(f"平移距离: {np.linalg.norm(t):.4f} 米")
    
    # 转换为欧拉角
    try:
        rvec, _ = cv2.Rodrigues(R)
        angles = rvec.flatten() * 180.0 / np.pi
        total_angle = np.linalg.norm(rvec) * 180.0 / np.pi
        print(f"旋转向量: {rvec.flatten()}")
        print(f"欧拉角 (度): [{angles[0]:.2f}, {angles[1]:.2f}, {angles[2]:.2f}]")
        print(f"总旋转角度: {total_angle:.2f}度")
    except Exception as e:
        print(f"欧拉角计算失败: {e}")
    
    # 检查矩阵是否是有效的刚体变换
    det_R = np.linalg.det(R)
    is_valid = abs(det_R - 1.0) < 1e-6
    print(f"旋转矩阵行列式: {det_R:.6f} (应该接近1.0)")
    print(f"是否为有效刚体变换: {is_valid}")
    
    return R, t, is_valid

def load_and_analyze_transforms():
    """加载并分析所有变换矩阵"""
    base_path = "/mnt/c/xc robot/mvp-1/xc-robot/FinalTransforms"
    
    methods_data = {}
    
    # 读取所有方法的结果
    for method in range(6):
        # 相机到夹具的变换
        cam2gripper_file = os.path.join(base_path, f"T_cam2gripper_Method_{method}.npz")
        gripper2cam_file = os.path.join(base_path, f"T_gripper2cam_Method_{method}.npz")
        
        if os.path.exists(cam2gripper_file) and os.path.exists(gripper2cam_file):
            try:
                cam2gripper_data = np.load(cam2gripper_file)
                gripper2cam_data = np.load(gripper2cam_file)
                
                # 获取变换矩阵
                cam2gripper = None
                gripper2cam = None
                
                # 尝试不同的键名
                for key in cam2gripper_data.keys():
                    if cam2gripper_data[key].shape == (4, 4):
                        cam2gripper = cam2gripper_data[key]
                        break
                
                for key in gripper2cam_data.keys():
                    if gripper2cam_data[key].shape == (4, 4):
                        gripper2cam = gripper2cam_data[key]
                        break
                
                if cam2gripper is not None and gripper2cam is not None:
                    methods_data[method] = {
                        'cam2gripper': cam2gripper,
                        'gripper2cam': gripper2cam
                    }
                    
                    print(f"\n" + "="*60)
                    print(f"方法 {method} (OpenCV标定方法)")
                    print("="*60)
                    
                    # 分析相机到夹具变换
                    R_c2g, t_c2g, valid_c2g = analyze_transform_matrix(
                        cam2gripper, f"相机到夹具变换 (Method {method})")
                    
                    # 分析夹具到相机变换  
                    R_g2c, t_g2c, valid_g2c = analyze_transform_matrix(
                        gripper2cam, f"夹具到相机变换 (Method {method})")
                    
                    # 验证两个矩阵是否互为逆矩阵
                    identity_check = np.dot(cam2gripper, gripper2cam)
                    identity_error = np.linalg.norm(identity_check - np.eye(4))
                    print(f"\n互逆验证:")
                    print(f"T_cam2gripper * T_gripper2cam - I 的误差: {identity_error:.6f}")
                    print(f"是否互为逆矩阵: {identity_error < 1e-6}")
                    
            except Exception as e:
                print(f"加载方法 {method} 失败: {e}")
    
    return methods_data

def compare_methods(methods_data):
    """比较不同方法的结果"""
    print(f"\n" + "="*60)
    print("方法比较分析")
    print("="*60)
    
    if len(methods_data) == 0:
        print("没有可用的标定结果")
        return
    
    # 分析平移向量的一致性
    translations = []
    rotations = []
    
    for method, data in methods_data.items():
        t = data['cam2gripper'][:3, 3]
        R = data['cam2gripper'][:3, :3]
        translations.append(t)
        rotations.append(R)
        
        print(f"方法 {method} - 平移: [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}], 距离: {np.linalg.norm(t):.4f}m")
    
    if len(translations) > 1:
        translations = np.array(translations)
        mean_translation = np.mean(translations, axis=0)
        std_translation = np.std(translations, axis=0)
        
        print(f"\n平移统计:")
        print(f"平均平移: [{mean_translation[0]:.4f}, {mean_translation[1]:.4f}, {mean_translation[2]:.4f}]")
        print(f"标准差: [{std_translation[0]:.4f}, {std_translation[1]:.4f}, {std_translation[2]:.4f}]")
        print(f"平移一致性: {np.max(std_translation):.4f} (值越小越一致)")
        
        # 推荐最稳定的方法
        translation_distances = np.linalg.norm(translations, axis=1)
        median_distance = np.median(translation_distances)
        
        # 找到最接近中位数的方法
        best_method_idx = np.argmin(np.abs(translation_distances - median_distance))
        best_method = list(methods_data.keys())[best_method_idx]
        
        print(f"\n推荐使用方法 {best_method} (最接近中位数的结果)")
        return best_method
    
    return list(methods_data.keys())[0] if methods_data else None

def main():
    print("手眼标定结果详细分析")
    print("="*60)
    
    # 分析相机内参
    intrinsic_path = "/mnt/c/xc robot/mvp-1/xc-robot/IntrinsicMatrix.npz"
    if os.path.exists(intrinsic_path):
        data = np.load(intrinsic_path)
        camera_matrix = data['arr_0']
        
        print("\n相机内参分析:")
        print(f"相机矩阵:\n{camera_matrix}")
        fx, fy = camera_matrix[0,0], camera_matrix[1,1]
        cx, cy = camera_matrix[0,2], camera_matrix[1,2]
        print(f"焦距: fx={fx:.2f}, fy={fy:.2f}")
        print(f"主点: cx={cx:.2f}, cy={cy:.2f}")
        print(f"长宽比: {fy/fx:.4f} (应该接近1.0)")
    
    # 分析变换矩阵
    methods_data = load_and_analyze_transforms()
    
    # 比较方法
    best_method = compare_methods(methods_data)
    
    if best_method is not None:
        print(f"\n" + "="*60)
        print(f"推荐的手眼变换矩阵 (方法 {best_method}):")
        print("="*60)
        best_transform = methods_data[best_method]['cam2gripper']
        print(f"相机到机械臂末端变换矩阵:\n{best_transform}")
        
        R = best_transform[:3,:3]
        t = best_transform[:3,3]
        print(f"\n实用形式:")
        print(f"旋转矩阵:\n{R}")
        print(f"平移向量: [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]")

if __name__ == "__main__":
    main()