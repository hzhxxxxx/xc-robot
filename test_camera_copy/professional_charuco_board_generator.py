#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
专业级ChArUco标定板生成器

专为工业级精密标定设计，支持精确的毫米级尺寸控制。
符合155×250mm标准规格，20mm方格，15mm ArUco标记。

技术规格：
- 尺寸：155×250mm
- 格子数量：7×12（行×列）  
- 内角点：6×11
- 方格尺寸：20mm
- ArUco标记：15mm
- 字典：DICT_5X5_250
- 精度：±0.1mm

作者：XC机器人项目组
日期：2025-01-09
"""

import cv2
import numpy as np
import os
from datetime import datetime
import math

class ProfessionalCharucoBoardGenerator:
    def __init__(self, 
                 # 物理尺寸参数（毫米）
                 board_width_mm=155.0,
                 board_height_mm=250.0,
                 squares_x=7,
                 squares_y=12, 
                 square_size_mm=20.0,
                 marker_size_mm=15.0,
                 margin_top_bottom_mm=7.5,
                 margin_left_right_mm=5.0,
                 # 打印参数
                 dpi=300,
                 # 质量参数
                 anti_aliasing=True):
        """
        初始化专业级ChArUco标定板生成器
        
        参数:
            board_width_mm (float): 标定板总宽度（毫米）
            board_height_mm (float): 标定板总高度（毫米）
            squares_x (int): X方向棋盘格数量（行）
            squares_y (int): Y方向棋盘格数量（列）
            square_size_mm (float): 棋盘格边长（毫米）
            marker_size_mm (float): ArUco标记边长（毫米）
            margin_top_bottom_mm (float): 上下边距（毫米）
            margin_left_right_mm (float): 左右边距（毫米）
            dpi (int): 打印分辨率（每英寸点数）
            anti_aliasing (bool): 是否启用抗锯齿
        """
        # 物理尺寸参数
        self.board_width_mm = board_width_mm
        self.board_height_mm = board_height_mm
        self.squares_x = squares_x
        self.squares_y = squares_y
        self.square_size_mm = square_size_mm
        self.marker_size_mm = marker_size_mm
        self.margin_top_bottom_mm = margin_top_bottom_mm
        self.margin_left_right_mm = margin_left_right_mm
        
        # 打印参数
        self.dpi = dpi
        self.anti_aliasing = anti_aliasing
        
        # 像素转换系数（1英寸=25.4毫米）
        self.mm_to_pixel = dpi / 25.4
        
        # 计算像素尺寸
        self.board_width_px = int(board_width_mm * self.mm_to_pixel)
        self.board_height_px = int(board_height_mm * self.mm_to_pixel)
        self.square_size_px = int(square_size_mm * self.mm_to_pixel)
        self.marker_size_px = int(marker_size_mm * self.mm_to_pixel)
        self.margin_top_bottom_px = int(margin_top_bottom_mm * self.mm_to_pixel)
        self.margin_left_right_px = int(margin_left_right_mm * self.mm_to_pixel)
        
        # 计算有效区域
        self.effective_width_mm = board_width_mm - 2 * margin_left_right_mm
        self.effective_height_mm = board_height_mm - 2 * margin_top_bottom_mm
        self.effective_width_px = int(self.effective_width_mm * self.mm_to_pixel)
        self.effective_height_px = int(self.effective_height_mm * self.mm_to_pixel)
        
        # 使用DICT_5X5_250字典
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
        
        # 验证尺寸一致性
        expected_width = squares_y * square_size_mm  # 12 * 20 = 240mm
        expected_height = squares_x * square_size_mm  # 7 * 20 = 140mm
        
        print(f"=== 专业级ChArUco标定板生成器 ===")
        print(f"物理尺寸:")
        print(f"  - 标定板总尺寸: {board_width_mm}×{board_height_mm}mm")
        print(f"  - 有效区域: {self.effective_width_mm}×{self.effective_height_mm}mm")
        print(f"  - 棋盘格数量: {squares_x}×{squares_y}")
        print(f"  - 内角点数量: {squares_x-1}×{squares_y-1}")
        print(f"  - 方格边长: {square_size_mm}mm")
        print(f"  - ArUco标记边长: {marker_size_mm}mm")
        print(f"  - 边距: 上下{margin_top_bottom_mm}mm, 左右{margin_left_right_mm}mm")
        print(f"像素尺寸 ({dpi}DPI):")
        print(f"  - 标定板: {self.board_width_px}×{self.board_height_px}px")
        print(f"  - 方格: {self.square_size_px}px")
        print(f"  - ArUco标记: {self.marker_size_px}px")
        
        # 尺寸验证
        print(f"尺寸验证:")
        print(f"  - 理论棋盘尺寸: {expected_width}×{expected_height}mm")
        print(f"  - 实际有效区域: {self.effective_width_mm}×{self.effective_height_mm}mm")
        
        width_error = abs(expected_width - self.effective_width_mm)
        height_error = abs(expected_height - self.effective_height_mm)
        if width_error > 0.1 or height_error > 0.1:
            print(f"  ⚠️  尺寸误差: 宽度{width_error:.2f}mm, 高度{height_error:.2f}mm")
        else:
            print(f"  ✅ 尺寸误差在允许范围内")

    def create_charuco_board(self):
        """
        创建ChArUco标定板
        
        返回:
            board: cv2.aruco.CharucoBoard对象
        """
        # 创建ChArUco板（注意：OpenCV中参数顺序为columns, rows）
        board = cv2.aruco.CharucoBoard(
            (self.squares_y, self.squares_x),  # (列, 行)
            self.square_size_mm,  # 使用毫米为单位
            self.marker_size_mm,
            self.aruco_dict
        )
        
        # 获取标记信息
        try:
            marker_ids = board.getIds()
            print(f"成功创建ChArUco板:")
            print(f"  - ArUco标记数量: {len(marker_ids)}")
            print(f"  - 标记ID范围: {min(marker_ids.flatten())} - {max(marker_ids.flatten())}")
            print(f"  - 内角点数量: {(self.squares_x-1) * (self.squares_y-1)}")
        except Exception as e:
            print(f"获取板信息时出错: {e}")
            marker_ids = None
        
        return board

    def generate_high_quality_image(self, board, output_path=None):
        """
        生成高质量标定板图像
        
        参数:
            board: CharucoBoard对象
            output_path (str): 输出文件路径
            
        返回:
            image: 生成的标定板图像
            output_path: 实际保存的文件路径
        """
        # 生成标定板图像
        print("正在生成高质量标定板图像...")
        
        # 生成基础图像
        board_image = board.generateImage((self.effective_width_px, self.effective_height_px))
        
        # 创建带边距的完整图像
        full_image = np.ones((self.board_height_px, self.board_width_px), dtype=np.uint8) * 255
        
        # 计算居中位置
        start_y = self.margin_top_bottom_px
        start_x = self.margin_left_right_px
        end_y = start_y + self.effective_height_px
        end_x = start_x + self.effective_width_px
        
        # 确保不超出边界
        end_y = min(end_y, self.board_height_px)
        end_x = min(end_x, self.board_width_px)
        actual_height = end_y - start_y
        actual_width = end_x - start_x
        
        # 调整board_image大小以适应实际可用空间
        if board_image.shape != (actual_height, actual_width):
            board_image = cv2.resize(board_image, (actual_width, actual_height), 
                                   interpolation=cv2.INTER_CUBIC if self.anti_aliasing else cv2.INTER_NEAREST)
        
        # 将棋盘图像放置到完整图像中
        full_image[start_y:end_y, start_x:end_x] = board_image
        
        # 抗锯齿处理
        if self.anti_aliasing and self.dpi >= 300:
            # 对于高DPI，使用更精细的处理
            full_image = cv2.bilateralFilter(full_image, 5, 50, 50)
        
        # 自动生成输出路径
        if output_path is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"charuco_board_{self.board_width_mm:.0f}x{self.board_height_mm:.0f}mm_{self.squares_x}x{self.squares_y}_{self.dpi}dpi_{timestamp}.png"
            output_path = os.path.join(os.path.dirname(__file__), filename)
        
        # 保存图像
        success = cv2.imwrite(output_path, full_image)
        if success:
            file_size = os.path.getsize(output_path)
            print(f"✅ 标定板图像已保存: {output_path}")
            print(f"   - 图像尺寸: {full_image.shape[1]}×{full_image.shape[0]}px")
            print(f"   - 文件大小: {file_size/1024:.1f}KB")
            print(f"   - 实际DPI: {self.dpi}")
        else:
            print(f"❌ 保存图像失败: {output_path}")
        
        return full_image, output_path

    def generate_technical_specifications(self, board, output_path):
        """
        生成技术规格文档
        
        参数:
            board: CharucoBoard对象
            output_path: 图像文件路径
        """
        spec_path = output_path.replace('.png', '_specifications.txt')
        
        # 获取标记信息
        try:
            marker_ids = board.getIds()
            marker_count = len(marker_ids)
            marker_list = sorted(marker_ids.flatten()).tolist()
        except:
            marker_count = "未知"
            marker_list = "无法获取"
        
        # 计算精度信息
        pixel_accuracy_mm = 1.0 / self.mm_to_pixel
        
        with open(spec_path, 'w', encoding='utf-8') as f:
            f.write("=== 专业级ChArUco标定板技术规格书 ===\n\n")
            
            f.write("【基本信息】\n")
            f.write(f"生成时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"生成软件: XC机器人专业级ChArUco标定板生成器\n")
            f.write(f"版本: v1.0\n\n")
            
            f.write("【物理规格】\n")
            f.write(f"标定板总尺寸: {self.board_width_mm} × {self.board_height_mm} mm\n")
            f.write(f"有效标定区域: {self.effective_width_mm} × {self.effective_height_mm} mm\n")
            f.write(f"棋盘格数量: {self.squares_x} × {self.squares_y} (行 × 列)\n")
            f.write(f"内角点数量: {self.squares_x-1} × {self.squares_y-1} = {(self.squares_x-1)*(self.squares_y-1)} 个\n")
            f.write(f"方格边长: {self.square_size_mm} mm\n")
            f.write(f"ArUco标记边长: {self.marker_size_mm} mm\n")
            f.write(f"边距设置: 上下{self.margin_top_bottom_mm}mm, 左右{self.margin_left_right_mm}mm\n")
            f.write(f"材质要求: 氧化铝+铝基板\n")
            f.write(f"厚度要求: 3.3mm左右\n\n")
            
            f.write("【ArUco标记参数】\n")
            f.write(f"字典类型: DICT_5X5_250\n")
            f.write(f"标记数量: {marker_count}\n")
            f.write(f"标记ID列表: {marker_list}\n")
            f.write(f"标记尺寸: {self.marker_size_mm} mm\n")
            f.write(f"标记与方格比例: {self.marker_size_mm/self.square_size_mm:.2f}\n\n")
            
            f.write("【精度规格】\n")
            f.write(f"打印DPI: {self.dpi}\n")
            f.write(f"像素精度: {pixel_accuracy_mm:.4f} mm/pixel\n")
            f.write(f"间距误差要求: ≤0.1mm\n")
            f.write(f"平面度要求: ≤0.1mm\n\n")
            
            f.write("【图像规格】\n")
            f.write(f"图像尺寸: {self.board_width_px} × {self.board_height_px} pixels\n")
            f.write(f"方格像素尺寸: {self.square_size_px} pixels\n")
            f.write(f"ArUco标记像素尺寸: {self.marker_size_px} pixels\n")
            f.write(f"抗锯齿: {'启用' if self.anti_aliasing else '禁用'}\n\n")
            
            f.write("【制作工艺要求】\n")
            f.write("1. 打印要求:\n")
            f.write(f"   - 使用激光蚀刻或精密印刷工艺\n")
            f.write(f"   - 确保{self.dpi}DPI或更高分辨率\n")
            f.write("   - 黑白对比度 ≥ 90%\n")
            f.write("2. 基板要求:\n")
            f.write("   - 材质: 氧化铝涂层铝基板\n")
            f.write("   - 厚度: 3.3mm ± 0.1mm\n")
            f.write("   - 表面平整度: ≤0.1mm\n")
            f.write("3. 尺寸公差:\n")
            f.write("   - 整体尺寸公差: ±0.1mm\n")
            f.write("   - 方格间距公差: ±0.05mm\n\n")
            
            f.write("【使用指南】\n")
            f.write("1. 相机标定时，确保标定板完全平整放置\n")
            f.write("2. 拍摄角度变化范围: ±45°\n")
            f.write("3. 拍摄距离: 建议0.3-2.0米\n")
            f.write("4. 光照条件: 均匀照明，避免反光\n\n")
            
            f.write("【OpenCV代码示例】\n")
            f.write("import cv2\n")
            f.write("import numpy as np\n\n")
            f.write("# 创建标定板对象\n")
            f.write(f"aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)\n")
            f.write(f"board = cv2.aruco.CharucoBoard(({self.squares_y}, {self.squares_x}), {self.square_size_mm}, {self.marker_size_mm}, aruco_dict)\n\n")
            f.write("# 标定参数\n")
            f.write(f"SQUARE_SIZE = {self.square_size_mm}  # mm\n")
            f.write(f"MARKER_SIZE = {self.marker_size_mm}  # mm\n")
        
        print(f"✅ 技术规格文档已保存: {spec_path}")

def main():
    """主函数 - 生成155×250mm专业级ChArUco标定板"""
    print("=== 专业级ChArUco标定板生成器 ===\n")
    
    # 创建生成器实例（155×250mm规格）
    # 155mm宽度 -> 7格×20mm=140mm有效宽度 + 15mm边距
    # 250mm高度 -> 12格×20mm=240mm有效高度 + 10mm边距
    generator = ProfessionalCharucoBoardGenerator(
        board_width_mm=155.0,
        board_height_mm=250.0,
        squares_x=12,          # 12行（对应250mm高度方向）
        squares_y=7,           # 7列（对应155mm宽度方向）  
        square_size_mm=20.0,   # 20mm方格
        marker_size_mm=15.0,   # 15mm ArUco标记
        margin_top_bottom_mm=5.0,    # 上下边距5mm（总10mm）
        margin_left_right_mm=7.5,    # 左右边距7.5mm（总15mm）
        dpi=300,               # 300DPI高质量打印
        anti_aliasing=True
    )
    
    print(f"\n=== 开始生成标定板 ===")
    
    # 创建ChArUco板
    board = generator.create_charuco_board()
    
    # 生成高质量图像
    image, output_path = generator.generate_high_quality_image(board)
    
    # 生成技术规格文档
    generator.generate_technical_specifications(board, output_path)
    
    print(f"\n=== 生成完成 ===")
    print(f"✅ 专业级ChArUco标定板生成成功!")
    print(f"📁 文件位置: {output_path}")
    print(f"📐 规格: {generator.board_width_mm}×{generator.board_height_mm}mm")
    print(f"🎯 精度: {generator.dpi}DPI")
    print(f"\n建议使用激光蚀刻或高精度印刷工艺制作。")

if __name__ == "__main__":
    main()