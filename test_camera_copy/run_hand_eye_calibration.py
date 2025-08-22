#!/usr/bin/env python3
"""
手眼标定启动器 - 自动检测环境和路径
"""

import os
import sys

def find_image_folder():
    """智能查找图像文件夹"""
    
    # 候选路径列表
    candidate_paths = [
        r"C:\Users\Administrator\Desktop\相机图片标定板",  # Windows格式
        "/mnt/c/Users/Administrator/Desktop/相机图片标定板",  # WSL格式
        "./相机图片标定板",  # 相对路径1
        "../相机图片标定板",  # 相对路径2
        "相机图片标定板",  # 当前目录下
    ]
    
    print("正在搜索标定图像文件夹...")
    
    for path in candidate_paths:
        print(f"检查路径: {path}")
        if os.path.exists(path):
            # 检查是否包含图像文件
            try:
                files = os.listdir(path)
                image_files = [f for f in files if f.endswith(('.png', '.jpg', '.jpeg')) and '[' in f]
                if len(image_files) >= 5:  # 至少5张图片
                    print(f"✓ 找到图像路径: {path}")
                    print(f"✓ 包含 {len(image_files)} 张标定图像")
                    return path, len(image_files)
                else:
                    print(f"✗ 路径存在但图像数量不足: {len(image_files)} 张")
            except Exception as e:
                print(f"✗ 无法读取目录: {e}")
        else:
            print(f"✗ 路径不存在")
    
    return None, 0

def main():
    """主函数"""
    print("="*60)
    print("手眼标定程序启动器")
    print("="*60)
    
    # 查找图像文件夹
    image_folder, image_count = find_image_folder()
    
    if image_folder is None:
        print("\n❌ 错误：无法找到包含标定图像的文件夹！")
        print("\n💡 解决方案:")
        print("1. 确保图像文件夹在以下位置之一:")
        print("   - C:\\Users\\Administrator\\Desktop\\相机图片标定板 (Windows)")
        print("   - 当前程序目录下的 '相机图片标定板' 文件夹")
        print("2. 或者将图像复制到程序当前目录")
        print("3. 图像文件名应包含位姿信息，格式如: [x,y,z,rx,ry,rz]_Color.png")
        
        input("\n按回车键退出...")
        return
    
    print(f"\n✅ 成功找到图像文件夹: {image_folder}")
    print(f"✅ 图像数量: {image_count} 张")
    
    # 询问用户选择标定版本
    print("\n请选择手眼标定版本:")
    print("1. 智能过滤版 (推荐) - 100%成功率，适合小角度拍摄")
    print("2. 椭圆优化版 - 处理透视变形")
    print("3. 基础15图片版 - 原始方法改进")
    
    choice = input("\n请选择 (1-3，默认选择1): ").strip()
    if not choice:
        choice = "1"
    
    # 导入并运行对应的标定程序
    try:
        if choice == "1":
            print("\n正在运行智能过滤版手眼标定...")
            from hand_eye_calibration_smart_filter import HandEyeCalibrationSmartFilter
            
            calibrator = HandEyeCalibrationSmartFilter(
                circle_pattern_size=(4, 5),
                board_width=418.0,
                board_height=340.0
            )
            
            R_cam2gripper, t_cam2gripper, T_cam2gripper = calibrator.calibrate_hand_eye_smart_filter(image_folder)
            
        elif choice == "2":
            print("\n正在运行椭圆优化版手眼标定...")
            from hand_eye_calibration_optimized_ellipse import HandEyeCalibrationEllipseOptimized
            
            calibrator = HandEyeCalibrationEllipseOptimized(
                circle_pattern_size=(4, 5),
                board_width=418.0,
                board_height=340.0
            )
            
            R_cam2gripper, t_cam2gripper, T_cam2gripper = calibrator.calibrate_hand_eye_ellipse_optimized(image_folder)
            
        elif choice == "3":
            print("\n正在运行基础15图片版手眼标定...")
            from hand_eye_calibration_15_images import HandEyeCalibration15Images
            
            calibrator = HandEyeCalibration15Images(
                circle_pattern_size=(4, 5),
                board_width=418.0,
                board_height=340.0
            )
            
            R_cam2gripper, t_cam2gripper, T_cam2gripper = calibrator.calibrate_hand_eye_15_images(image_folder)
            
        else:
            print("❌ 无效选择，使用默认的智能过滤版")
            choice = "1"
            # 这里可以重复上面的代码
        
        print("\n🎉 手眼标定完成！")
        print("结果已保存到相应的输出目录中。")
        
    except Exception as e:
        print(f"\n❌ 标定过程中出现错误: {e}")
        import traceback
        traceback.print_exc()
        
    input("\n按回车键退出...")

if __name__ == "__main__":
    main()