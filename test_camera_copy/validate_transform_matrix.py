#!/usr/bin/env python3
"""
验证现有变换矩阵与手动标定点的匹配度
分析旧变换矩阵的准确性，为新标定提供参考
"""

import numpy as np

def validate_current_transform():
    """验证现有变换矩阵"""
    
    # 现有变换矩阵（来自2.0advanced_point_cloud_robot_control.py）
    current_transform = np.array([
        [-0.233311,  -0.865085,   0.444064,     -329.8],
        [-0.972278,   0.200238,  -0.120748,      125.2],
        [ 0.015539,  -0.459926,  -0.887821,     -129.9],
        [       0.0,        0.0,        0.0,        1.0]
    ])
    
    # 新标定结果（异常大的数值）
    new_transform = np.array([
        [ 0.899726, -0.403163, -0.167190, 2998.035464],
        [ 0.184211,  0.698048, -0.691951, -740.205665],
        [ 0.395676,  0.591768,  0.702319, -318.823058],
        [      0.0,        0.0,        0.0,        1.0]
    ])
    
    # 手动标定点数据（来自quick_pixel_query.py注释）
    calibration_points = [
        # 格式: (相机坐标mm, 机械臂TCP坐标mm)
        ((58.8, 48.9, 247.0), (-290.9, 32.3, -393.5)),    # num:1
        ((81.9, 43.1, 353.0), (-282.9, 34.2, -486.1)),    # num:2  
        ((46.8, 119.0, 344.0), (-243.4, 78.5, -472.3)),   # num:3
        ((76.7, 88.5, 295.0), (-255.0, 159.1, -441.1)),   # num:4
        ((97.7, 85.0, 373.0), (-255.1, -41.3, -498.3)),   # num:5
        ((-53.0, 95.5, 327.0), (-255.4, 135.5, -437.0)),  # num:6
        ((-55.5, 101.7, 391.0), (-252.4, 157.7, -506.3)), # num:7
        ((35.7, 90.5, 397.0), (-252.4, 44.1, -516.9)),    # num:8
        ((241.8, 70.1, 403.0), (-243.4, -203.0, -532.2)), # num:9
        ((148.7, 80.6, 448.0), (-248.5, -73.6, -560.1))   # num:10
    ]
    
    print("🔍 验证现有变换矩阵准确性")
    print("=" * 80)
    
    # 验证现有变换矩阵
    print("\n📊 现有变换矩阵验证结果:")
    print("-" * 60)
    current_errors = []
    
    for i, (camera_pos, actual_robot_pos) in enumerate(calibration_points, 1):
        # 使用现有变换矩阵转换
        camera_homo = np.array([camera_pos[0], camera_pos[1], camera_pos[2], 1])
        predicted_robot_pos = current_transform @ camera_homo
        predicted_robot_pos = predicted_robot_pos[:3]
        
        # 计算误差
        error = np.linalg.norm(np.array(predicted_robot_pos) - np.array(actual_robot_pos))
        current_errors.append(error)
        
        print(f"点{i:2d}: 相机({camera_pos[0]:6.1f}, {camera_pos[1]:6.1f}, {camera_pos[2]:6.1f})")
        print(f"     实际机械臂: ({actual_robot_pos[0]:7.1f}, {actual_robot_pos[1]:7.1f}, {actual_robot_pos[2]:7.1f})")
        print(f"     预测机械臂: ({predicted_robot_pos[0]:7.1f}, {predicted_robot_pos[1]:7.1f}, {predicted_robot_pos[2]:7.1f})")
        print(f"     位置误差: {error:6.1f}mm")
        print()
    
    current_avg_error = np.mean(current_errors)
    current_max_error = np.max(current_errors)
    current_min_error = np.min(current_errors)
    
    print(f"现有变换矩阵统计:")
    print(f"  平均误差: {current_avg_error:.1f}mm")
    print(f"  最大误差: {current_max_error:.1f}mm") 
    print(f"  最小误差: {current_min_error:.1f}mm")
    
    # 验证新标定结果（预期会有巨大误差）
    print(f"\n📊 新标定矩阵验证结果（预期异常）:")
    print("-" * 60)
    new_errors = []
    
    for i, (camera_pos, actual_robot_pos) in enumerate(calibration_points[:3], 1):  # 只验证前3个点
        camera_homo = np.array([camera_pos[0], camera_pos[1], camera_pos[2], 1])
        predicted_robot_pos = new_transform @ camera_homo
        predicted_robot_pos = predicted_robot_pos[:3]
        
        error = np.linalg.norm(np.array(predicted_robot_pos) - np.array(actual_robot_pos))
        new_errors.append(error)
        
        print(f"点{i:2d}: 相机({camera_pos[0]:6.1f}, {camera_pos[1]:6.1f}, {camera_pos[2]:6.1f})")
        print(f"     实际机械臂: ({actual_robot_pos[0]:7.1f}, {actual_robot_pos[1]:7.1f}, {actual_robot_pos[2]:7.1f})")
        print(f"     新算法预测: ({predicted_robot_pos[0]:7.1f}, {predicted_robot_pos[1]:7.1f}, {predicted_robot_pos[2]:7.1f})")
        print(f"     位置误差: {error:6.1f}mm ❌")
        print()
    
    new_avg_error = np.mean(new_errors)
    print(f"新标定矩阵统计（前3点）:")
    print(f"  平均误差: {new_avg_error:.1f}mm ❌ (异常大)")
    
    # 分析变换矩阵的几何意义
    print(f"\n🔍 变换矩阵几何分析:")
    print("-" * 60)
    
    # 现有矩阵分析
    current_translation = current_transform[:3, 3]
    current_rotation = current_transform[:3, :3]
    current_det = np.linalg.det(current_rotation)
    
    print(f"现有矩阵:")
    print(f"  平移向量: ({current_translation[0]:7.1f}, {current_translation[1]:7.1f}, {current_translation[2]:7.1f})mm")
    print(f"  旋转矩阵行列式: {current_det:.6f} (应接近±1)")
    print(f"  是否正交: {'✅' if abs(abs(current_det) - 1) < 0.01 else '❌'}")
    
    # 新矩阵分析  
    new_translation = new_transform[:3, 3]
    new_rotation = new_transform[:3, :3]
    new_det = np.linalg.det(new_rotation)
    
    print(f"\n新标定矩阵:")
    print(f"  平移向量: ({new_translation[0]:7.1f}, {new_translation[1]:7.1f}, {new_translation[2]:7.1f})mm")
    print(f"  旋转矩阵行列式: {new_det:.6f} (应接近±1)")
    print(f"  是否正交: {'✅' if abs(abs(new_det) - 1) < 0.01 else '❌'}")
    
    # 分析问题
    print(f"\n🎯 问题分析:")
    print("-" * 60)
    print(f"1. 现有矩阵虽然不够精确（平均误差{current_avg_error:.1f}mm），但数值合理")
    print(f"2. 新标定矩阵的平移量异常大，特别是X轴近3米")
    print(f"3. 问题可能原因：")
    print(f"   - 坐标系定义混淆（基座 vs TCP）")
    print(f"   - Eye-in-Hand vs Eye-to-Hand理解错误") 
    print(f"   - 标定算法中机械臂位姿解析问题")
    
    return {
        'current_avg_error': current_avg_error,
        'current_errors': current_errors,
        'new_avg_error': new_avg_error,
        'analysis': 'current_matrix_reasonable_but_inaccurate'
    }

if __name__ == "__main__":
    result = validate_current_transform()