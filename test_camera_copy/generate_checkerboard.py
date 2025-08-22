
import cv2
import numpy as np
import os
import datetime

def create_checkerboard(board_width_mm, board_height_mm, squares_x, squares_y, square_size_mm, dpi=300):
    """
    生成一个精确的棋盘格标定板图像。

    参数:
    - board_width_mm: 标定板总宽度（毫米）
    - board_height_mm: 标定板总高度（毫米）
    - squares_x: 棋盘格水平方向的方格数
    - squares_y: 棋盘格垂直方向的方格数
    - square_size_mm: 每个方格的边长（毫米）
    - dpi: 图像的DPI（每英寸点数），用于打印
    """
    # 1. 计算尺寸
    mm_to_inch = 1 / 25.4
    board_width_px = int(board_width_mm * mm_to_inch * dpi)
    board_height_px = int(board_height_mm * mm_to_inch * dpi)
    square_size_px = int(square_size_mm * mm_to_inch * dpi)

    # 2. 计算有效区域和边距
    effective_width_px = squares_x * square_size_px
    effective_height_px = squares_y * square_size_px
    
    margin_x_px = (board_width_px - effective_width_px) // 2
    margin_y_px = (board_height_px - effective_height_px) // 2

    # 3. 创建图像
    # 使用3个通道（BGR）来创建彩色图像，以便将来可能添加彩色标记
    image = np.zeros((board_height_px, board_width_px, 3), dtype=np.uint8)
    image.fill(255)  # 白色背景

    # 4. 绘制棋盘格
    for y in range(squares_y):
        for x in range(squares_x):
            if (x + y) % 2 == 0:  # 左上角为黑色
                top_left_x = margin_x_px + x * square_size_px
                top_left_y = margin_y_px + y * square_size_px
                bottom_right_x = top_left_x + square_size_px
                bottom_right_y = top_left_y + square_size_px
                cv2.rectangle(image, (top_left_x, top_left_y), (bottom_right_x, bottom_right_y), (0, 0, 0), -1)

    # 5. 保存图像和规格文件
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    filename_base = f"checkerboard_{squares_x}x{squares_y}_{board_width_mm}x{board_height_mm}mm_{timestamp}"
    image_filename = f"{filename_base}.png"
    spec_filename = f"{filename_base}_specifications.txt"
    
    # 保存到上一级目录
    output_dir = os.path.dirname(os.path.abspath(__file__))
    
    cv2.imwrite(os.path.join(output_dir, image_filename), image)

    # 6. 打印并保存规格信息
    spec_info = f"""
Checkerboard Specifications
===========================
Generation Timestamp: {timestamp}

Physical Dimensions:
--------------------
- Board Size: {board_width_mm}mm x {board_height_mm}mm
- Effective Area: {squares_x * square_size_mm}mm x {squares_y * square_size_mm}mm
- Margins (Top/Bottom): {(board_height_mm - squares_y * square_size_mm) / 2:.1f}mm
- Margins (Left/Right): {(board_width_mm - squares_x * square_size_mm) / 2:.1f}mm

Checkerboard Parameters:
------------------------
- Grid Size (Squares): {squares_x} x {squares_y}
- Inner Corners: {squares_x - 1} x {squares_y - 1}
- Square Size: {square_size_mm}mm

Image Properties:
-----------------
- Image Filename: {image_filename}
- Image Resolution (pixels): {board_width_px}px x {board_height_px}px
- DPI (for printing): {dpi}

Printing Instructions:
----------------------
- Print at 100% scale. Do not use "fit to page" or any other scaling options.
- Verify the printed dimensions with a ruler to ensure accuracy.
- For best results, mount the print on a flat, rigid surface.
- Recommended flatness: ~0.1mm
- Expected spacing error: <= 0.1mm
"""
    with open(os.path.join(output_dir, spec_filename), 'w') as f:
        f.write(spec_info)
        
    print(f"Successfully generated checkerboard image: {image_filename}")
    print(f"Specifications saved to: {spec_filename}")
    print(f"Output directory: {output_dir}")


if __name__ == "__main__":
    # --- Parameters based on user request ---
    BOARD_WIDTH_MM = 155
    BOARD_HEIGHT_MM = 250
    SQUARES_X = 7
    SQUARES_Y = 12
    SQUARE_SIZE_MM = 20
    DPI = 300  # Standard resolution for high-quality printing

    create_checkerboard(
        board_width_mm=BOARD_WIDTH_MM,
        board_height_mm=BOARD_HEIGHT_MM,
        squares_x=SQUARES_X,
        squares_y=SQUARES_Y,
        square_size_mm=SQUARE_SIZE_MM,
        dpi=DPI
    )
