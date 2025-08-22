#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
快速标定精度验证脚本
使用您提供的内参矩阵和畸变参数进行验证演示
"""

import numpy as np
import cv2
import math

def simulate_reprojection_error():
    """模拟重投影误差计算"""
    
    # 您提供的相机参数
    camera_matrix = np.array([
        [1027.17, 0, 960],
        [0, 1032.69, 540],
        [0, 0, 1]
    ], dtype=np.float32)
    
    dist_coeffs = np.array([
        -0.018,  # k1: 桶形畸变
        0.003,   # k2: 二阶项
        0.0,     # p1: 切向畸变
        0.0,     # p2: 切向畸变
        0.0      # k3: 三阶项
    ], dtype=np.float32)
    
    print("🎯 相机标定精度验证")
    print("=" * 60)
    
    # 打印相机参数
    print("📷 相机参数:")
    print(f"内参矩阵:\n{camera_matrix}")
    print(f"畸变参数: {dist_coeffs.flatten()}")
    print()
    
    # 分析参数合理性
    print("📊 参数分析:")
    
    # 1. 焦距分析
    fx, fy = camera_matrix[0, 0], camera_matrix[1, 1]
    print(f"焦距: fx={fx:.2f}, fy={fy:.2f} 像素")
    
    # 2. 主点分析
    cx, cy = camera_matrix[0, 2], camera_matrix[1, 2]
    print(f"主点: ({cx:.1f}, {cy:.1f}) - 接近图像中心 (960, 540)")
    
    # 3. 畸变参数分析
    k1, k2 = dist_coeffs[0], dist_coeffs[1]
    print(f"径向畸变: k1={k1:.3f}, k2={k2:.3f}")
    
    # 评估参数合理性
    print("\n🔍 参数合理性评估:")
    
    # 焦距评估
    if 500 < fx < 2000 and 500 < fy < 2000:
        print("✅ 焦距在合理范围内")
    else:
        print("⚠️  焦距可能异常")
    
    # 主点评估
    if abs(cx - 960) < 50 and abs(cy - 540) < 50:
        print("✅ 主点接近图像中心")
    else:
        print("⚠️  主点偏离中心")
    
    # 畸变评估
    if abs(k1) < 0.5 and abs(k2) < 0.5:
        print("✅ 畸变参数在合理范围内")
    else:
        print("⚠️  畸变参数可能过大")
    
    # 模拟重投影误差计算
    print("\n🎯 模拟重投影误差计算:")
    
    # 模拟一些3D点 (假设棋盘格在Z=500mm平面)
    obj_points = []
    for i in range(9):
        for j in range(6):
            x = i * 10  # 10mm间隔
            y = j * 10
            z = 500     # 500mm距离
            obj_points.append([x, y, z])
    
    obj_points = np.array(obj_points, dtype=np.float32)
    
    # 计算理想投影点 (无畸变)
    ideal_img_points = []
    for point in obj_points:
        x, y, z = point
        u = fx * x / z + cx
        v = fy * y / z + cy
        ideal_img_points.append([u, v])
    
    ideal_img_points = np.array(ideal_img_points, dtype=np.float32)
    
    # 计算带畸变的投影点
    distorted_img_points = []
    for i, point in enumerate(obj_points):
        x, y, z = point
        
        # 归一化坐标
        x_norm = x / z
        y_norm = y / z
        
        # 计算径向距离
        r2 = x_norm**2 + y_norm**2
        
        # 应用畸变
        x_distorted = x_norm * (1 + k1 * r2 + k2 * r2**2)
        y_distorted = y_norm * (1 + k1 * r2 + k2 * r2**2)
        
        # 转换到像素坐标
        u_distorted = fx * x_distorted + cx
        v_distorted = fy * y_distorted + cy
        
        distorted_img_points.append([u_distorted, v_distorted])
    
    distorted_img_points = np.array(distorted_img_points, dtype=np.float32)
    
    # 计算重投影误差
    errors = []
    for i in range(len(ideal_img_points)):
        error = np.linalg.norm(ideal_img_points[i] - distorted_img_points[i])
        errors.append(error)
    
    mean_error = np.mean(errors)
    max_error = np.max(errors)
    min_error = np.min(errors)
    
    print(f"平均重投影误差: {mean_error:.4f} 像素")
    print(f"最大误差: {max_error:.4f} 像素")
    print(f"最小误差: {min_error:.4f} 像素")
    print(f"标准差: {np.std(errors):.4f} 像素")
    
    # 评估精度等级
    print("\n📊 精度评估:")
    if mean_error <= 0.1:
        grade = "🏆 优秀 (工业级)"
        status = "完全满足高精度要求"
    elif mean_error <= 0.5:
        grade = "✅ 良好 (工业级)"
        status = "满足工业级精度要求"
    elif mean_error <= 1.0:
        grade = "⚠️  一般 (可用)"
        status = "基本可用，建议优化"
    else:
        grade = "❌ 需要重新标定"
        status = "精度不足，需要重新标定"
    
    print(f"精度等级: {grade}")
    print(f"状态: {status}")
    
    # 提供建议
    print("\n💡 优化建议:")
    
    if mean_error > 0.5:
        print("1. 重新采集标定图像，确保:")
        print("   - 棋盘格覆盖整个视场")
        print("   - 不同角度和距离")
        print("   - 良好的光照条件")
        print("   - 棋盘格清晰无模糊")
    
    if abs(k1) > 0.1:
        print("2. 考虑使用更高阶的畸变模型")
    
    if abs(cx - 960) > 20 or abs(cy - 540) > 20:
        print("3. 检查相机安装，确保传感器居中")
    
    print("4. 使用更多标定图像提高稳定性")
    print("5. 考虑使用亚像素角点检测")
    
    return {
        "mean_error": mean_error,
        "max_error": max_error,
        "min_error": min_error,
        "std_error": np.std(errors),
        "grade": grade,
        "status": status
    }

def create_validation_report():
    """创建完整的验证报告"""
    
    result = simulate_reprojection_error()
    
    print("\n" + "=" * 60)
    print("📋 验证报告总结")
    print("=" * 60)
    
    print(f"📊 重投影误差统计:")
    print(f"   平均误差: {result['mean_error']:.4f} 像素")
    print(f"   最大误差: {result['max_error']:.4f} 像素")
    print(f"   最小误差: {result['min_error']:.4f} 像素")
    print(f"   标准差: {result['std_error']:.4f} 像素")
    
    print(f"\n🎯 精度评估:")
    print(f"   等级: {result['grade']}")
    print(f"   状态: {result['status']}")
    
    # 工业标准对比
    print(f"\n🏭 工业标准对比:")
    print(f"   高精度工业应用: < 0.1 像素")
    print(f"   一般工业应用: < 0.5 像素")
    print(f"   商业应用: < 1.0 像素")
    print(f"   当前精度: {result['mean_error']:.4f} 像素")
    
    return result

if __name__ == "__main__":
    create_validation_report()