#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ArUco Charuco标定板生成器

使用OpenCV从DICT_5X5_250字典中自动选择标记，生成可打印的Charuco标定板图像。
支持自定义板子尺寸、标记数量和输出图像大小。

作者：XC机器人项目组
日期：2025-01-09
"""

import cv2
import numpy as np
import os
from datetime import datetime

class CharucoBoardGenerator:
    def __init__(self, 
                 squares_x=7, 
                 squares_y=5, 
                 square_length=100, 
                 marker_length=80,
                 image_width=1200, 
                 image_height=800):
        """
        初始化Charuco标定板生成器
        
        参数:
            squares_x (int): X方向棋盘格数量（包含黑白格）
            squares_y (int): Y方向棋盘格数量（包含黑白格）
            square_length (int): 棋盘格边长（像素）
            marker_length (int): ArUco标记边长（像素）
            image_width (int): 输出图像宽度
            image_height (int): 输出图像高度
        """
        self.squares_x = squares_x
        self.squares_y = squares_y
        self.square_length = square_length
        self.marker_length = marker_length
        self.image_width = image_width
        self.image_height = image_height
        
        # 使用DICT_5X5_250字典
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
        
        # 计算需要的ArUco标记数量
        # Charuco板中，ArUco标记放置在白色方格中
        # 标记数量 = (squares_x-1) * (squares_y-1) / 2 （约等于白色格子数）
        self.marker_count = ((squares_x - 1) * (squares_y - 1)) // 2
        
        print(f"初始化Charuco板参数:")
        print(f"  - 棋盘格尺寸: {squares_x} x {squares_y}")
        print(f"  - 棋盘格边长: {square_length} 像素")
        print(f"  - ArUco标记边长: {marker_length} 像素")
        print(f"  - 预计使用ArUco标记数量: {self.marker_count}")
        print(f"  - 输出图像尺寸: {image_width} x {image_height}")

    def create_charuco_board(self):
        """
        创建Charuco标定板
        
        返回:
            board: cv2.aruco.CharucoBoard对象
        """
        # 创建Charuco板
        board = cv2.aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_length,
            self.marker_length,
            self.aruco_dict
        )
        
        # 获取标记信息（新版本OpenCV中属性名可能不同）
        try:
            marker_ids = board.getIds()
            print(f"成功创建Charuco板，实际使用{len(marker_ids)}个ArUco标记")
            print(f"使用的ArUco标记ID: {sorted(marker_ids.flatten())}")
        except:
            # 如果获取ID失败，尝试其他方法或显示基本信息
            print(f"成功创建Charuco板")
            print(f"棋盘格尺寸: {self.squares_x} x {self.squares_y}")
            marker_ids = None
        
        return board

    def generate_board_image(self, board, output_path=None):
        """
        生成标定板图像
        
        参数:
            board: CharucoBoard对象
            output_path (str): 输出文件路径，如果为None则自动生成
            
        返回:
            image: 生成的标定板图像
            output_path: 实际保存的文件路径
        """
        # 生成标定板图像（新版本OpenCV API）
        image = board.generateImage((self.image_width, self.image_height))
        
        # 如果没有指定输出路径，自动生成
        if output_path is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            try:
                marker_count = len(board.getIds())
            except:
                marker_count = self.marker_count
            filename = f"charuco_board_{self.squares_x}x{self.squares_y}_{marker_count}markers_{timestamp}.png"
            output_path = os.path.join(os.path.dirname(__file__), filename)
        
        # 保存图像
        success = cv2.imwrite(output_path, image)
        if success:
            print(f"标定板图像已保存到: {output_path}")
            # 显示图像信息
            print(f"图像尺寸: {image.shape[1]} x {image.shape[0]} 像素")
            print(f"图像文件大小: {os.path.getsize(output_path)} 字节")
        else:
            print(f"保存图像失败: {output_path}")
        
        return image, output_path

    def generate_board_info(self, board, output_path):
        """
        生成标定板信息文件
        
        参数:
            board: CharucoBoard对象
            output_path: 图像文件路径
        """
        info_path = output_path.replace('.png', '_info.txt')
        
        # 尝试获取标记信息
        try:
            marker_ids = board.getIds()
            marker_count = len(marker_ids)
            marker_list = sorted(marker_ids.flatten()).tolist()
        except:
            marker_count = self.marker_count
            marker_list = "无法获取（使用新版OpenCV API）"
        
        with open(info_path, 'w', encoding='utf-8') as f:
            f.write("=== Charuco标定板信息 ===\n\n")
            f.write(f"生成时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"字典类型: DICT_5X5_250\n")
            f.write(f"棋盘格尺寸: {self.squares_x} x {self.squares_y}\n")
            f.write(f"棋盘格边长: {self.square_length} 像素\n")
            f.write(f"ArUco标记边长: {self.marker_length} 像素\n")
            f.write(f"图像尺寸: {self.image_width} x {self.image_height} 像素\n")
            f.write(f"使用的ArUco标记数量: {marker_count}\n")
            f.write(f"ArUco标记ID列表: {marker_list}\n\n")
            
            f.write("=== 使用说明 ===\n")
            f.write("1. 将此图像打印到A4纸或更大的纸张上\n")
            f.write("2. 确保打印比例为100%，不要缩放\n")
            f.write("3. 使用平整的硬质表面粘贴打印好的标定板\n")
            f.write("4. 在OpenCV中使用相同的参数加载此标定板进行相机标定\n\n")
            
            f.write("=== OpenCV代码示例 ===\n")
            f.write("import cv2\n")
            f.write(f"aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)\n")
            f.write(f"board = cv2.aruco.CharucoBoard(({self.squares_x}, {self.squares_y}), {self.square_length}, {self.marker_length}, aruco_dict)\n")
        
        print(f"标定板信息已保存到: {info_path}")

def main():
    """主函数 - 演示如何使用Charuco板生成器"""
    print("=== ArUco Charuco标定板生成器 ===\n")
    
    # 创建生成器实例（可根据需要调整参数）
    generator = CharucoBoardGenerator(
        squares_x=7,        # 7x5的棋盘格
        squares_y=5,
        square_length=100,  # 100像素边长
        marker_length=80,   # 80像素ArUco标记
        image_width=1200,   # 1200x800输出图像
        image_height=800
    )
    
    print("\n=== 生成标定板 ===")
    
    # 创建Charuco板
    board = generator.create_charuco_board()
    
    # 生成标定板图像
    image, output_path = generator.generate_board_image(board)
    
    # 生成信息文件
    generator.generate_board_info(board, output_path)
    
    print(f"\n=== 生成完成 ===")
    try:
        marker_ids = board.getIds()
        marker_count = len(marker_ids)
    except:
        marker_count = generator.marker_count
    print(f"已成功生成包含{marker_count}个ArUco标记的Charuco标定板")
    print(f"文件保存位置: {output_path}")
    
    # 可选：显示生成的图像（需要图形界面环境）
    # 在WSL环境中跳过图像显示
    print("图像已生成，如需查看请打开保存的PNG文件")

if __name__ == "__main__":
    main()