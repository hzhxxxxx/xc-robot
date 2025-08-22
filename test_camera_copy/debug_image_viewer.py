#!/usr/bin/env python3
"""
简单的图像查看和分析工具
帮助理解标定板图像的特征
"""
import cv2
import numpy as np
import os

def cv_imread_unicode(filepath):
    """读取包含中文路径的图像"""
    try:
        with open(filepath, 'rb') as f:
            data = f.read()
        data = np.frombuffer(data, dtype=np.uint8)
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
        return image
    except Exception as e:
        print(f"读取图像失败: {filepath}, 错误: {e}")
        return None

def analyze_image(image_path):
    """分析单张图像"""
    print(f"\n=== 分析图像: {os.path.basename(image_path)} ===")
    
    # 读取图像
    image = cv_imread_unicode(image_path)
    if image is None:
        print("无法读取图像")
        return
    
    print(f"图像尺寸: {image.shape[1]}x{image.shape[0]}")
    
    # 转换为灰度图
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    
    # 显示图像统计信息
    print(f"像素值范围: {gray.min()} - {gray.max()}")
    print(f"平均亮度: {gray.mean():.1f}")
    
    # 保存灰度图用于查看
    gray_path = f"gray_{os.path.basename(image_path)}"
    cv2.imwrite(gray_path, gray)
    print(f"灰度图保存为: {gray_path}")
    
    # 尝试边缘检测看看圆形轮廓
    edges = cv2.Canny(gray, 50, 150)
    edge_path = f"edges_{os.path.basename(image_path)}"
    cv2.imwrite(edge_path, edges)
    print(f"边缘图保存为: {edge_path}")
    
    # 简单的HoughCircles测试 - 使用极宽松参数
    circles = cv2.HoughCircles(
        gray,
        cv2.HOUGH_GRADIENT,
        dp=1,
        minDist=10,  # 非常小的最小距离
        param1=30,   # 很低的边缘阈值
        param2=10,   # 很低的圆心阈值
        minRadius=1, # 最小半径
        maxRadius=100 # 很大的最大半径
    )
    
    if circles is not None:
        circles = np.round(circles[0, :]).astype("int")
        print(f"宽松参数检测到 {len(circles)} 个圆形")
        
        # 在图像上标记所有检测到的圆
        result = image.copy()
        for i, (x, y, r) in enumerate(circles):
            cv2.circle(result, (x, y), r, (0, 255, 0), 2)
            cv2.circle(result, (x, y), 2, (0, 0, 255), 3)
            cv2.putText(result, str(i), (x-10, y-10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
        
        result_path = f"all_circles_{os.path.basename(image_path)}"
        cv2.imwrite(result_path, result)
        print(f"所有检测到的圆形保存为: {result_path}")
    else:
        print("宽松参数也未检测到任何圆形")

def main():
    # 测试一张图像
    image_folder = r"C:\Users\Administrator\Desktop\相机图片标定板"
    
    # 获取第一个图像文件进行测试
    files = os.listdir(image_folder)
    test_file = None
    for filename in files:
        if filename.endswith('.png') and '[' in filename:
            test_file = os.path.join(image_folder, filename)
            break
    
    if test_file:
        analyze_image(test_file)
        print(f"\n请查看生成的文件：")
        print(f"1. gray_*.png - 灰度图像")
        print(f"2. edges_*.png - 边缘检测结果") 
        print(f"3. all_circles_*.png - 所有检测到的圆形")
        print(f"\n这些文件可以帮助理解为什么圆形检测困难")
    else:
        print("未找到测试图像")

if __name__ == "__main__":
    main()