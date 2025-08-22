#!/usr/bin/env python3
"""
测试图像路径是否正确的简单脚本
"""

import os
import platform

def test_image_paths():
    """测试不同的图像路径"""
    
    print("="*60)
    print("图像路径测试")
    print("="*60)
    
    print(f"当前操作系统: {platform.system()}")
    print(f"当前工作目录: {os.getcwd()}")
    
    # 测试不同的路径格式
    paths_to_test = [
        # Windows格式
        r"C:\Users\Administrator\Desktop\相机图片标定板",
        
        # WSL格式  
        "/mnt/c/Users/Administrator/Desktop/相机图片标定板",
        
        # 相对路径（如果图像复制到当前目录）
        "./相机图片标定板",
        "../相机图片标定板",
        
        # 其他可能的路径
        os.path.expanduser("~/Desktop/相机图片标定板"),
    ]
    
    print("\n测试路径:")
    for i, path in enumerate(paths_to_test, 1):
        print(f"\n{i}. 路径: {path}")
        if os.path.exists(path):
            print(f"   ✓ 路径存在")
            try:
                files = os.listdir(path)
                image_files = [f for f in files if f.endswith(('.png', '.jpg', '.jpeg')) and '[' in f]
                print(f"   ✓ 找到 {len(image_files)} 张标定图像")
                if image_files:
                    print(f"   示例: {image_files[0]}")
                    # 这个路径可用
                    print(f"   🎯 推荐使用此路径！")
                    return path
            except Exception as e:
                print(f"   ✗ 无法读取目录: {e}")
        else:
            print(f"   ✗ 路径不存在")
    
    print("\n没有找到有效的图像路径！")
    print("\n建议操作:")
    print("1. 检查图像文件夹是否在正确的位置")
    print("2. 或者将图像复制到程序当前目录下")
    print("3. 或者修改程序中的 image_folder 变量为正确路径")
    
    return None

def show_current_directory_files():
    """显示当前目录的文件"""
    print("\n当前目录中的文件:")
    try:
        files = os.listdir(".")
        for f in files:
            if f.endswith(('.png', '.jpg', '.jpeg')):
                print(f"  📷 {f}")
            elif os.path.isdir(f):
                print(f"  📁 {f}/")
            else:
                print(f"  📄 {f}")
    except Exception as e:
        print(f"无法列出当前目录文件: {e}")

if __name__ == "__main__":
    # 测试图像路径
    valid_path = test_image_paths()
    
    # 显示当前目录文件
    show_current_directory_files()
    
    if valid_path:
        print(f"\n🎉 找到有效路径: {valid_path}")
        print("\n你可以在手眼标定程序中使用这个路径:")
        print(f"image_folder = r\"{valid_path}\"")
    else:
        print("\n❌ 未找到有效路径，请检查图像文件夹位置")