#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
5cm正方体模板生成器
如果SolidWorks模型不可用，可以使用此脚本生成标准模板
"""

import numpy as np
import open3d as o3d
import os

def create_cube_template(size=50.0, point_density=0.5):
    """
    创建5cm正方体的3D模板
    
    Args:
        size: 立方体边长(mm)
        point_density: 点云密度(mm)，越小越密
    
    Returns:
        o3d.geometry.PointCloud: 正方体点云模板
    """
    print(f"🎯 创建{size}mm正方体模板，点密度{point_density}mm")
    
    # 创建立方体mesh
    cube_mesh = o3d.geometry.TriangleMesh.create_box(
        width=size/1000.0,   # 转换为米
        height=size/1000.0, 
        depth=size/1000.0
    )
    
    # 移动到中心（以几何中心为原点）
    cube_mesh.translate([-size/2000.0, -size/2000.0, -size/2000.0])
    
    # 计算法向量
    cube_mesh.compute_vertex_normals()
    
    # 采样点云（表面采样）
    num_points = int((6 * size * size) / (point_density * point_density))
    template_pcd = cube_mesh.sample_points_uniformly(number_of_points=num_points)
    
    # 转换回毫米单位
    points = np.asarray(template_pcd.points) * 1000.0
    template_pcd.points = o3d.utility.Vector3dVector(points)
    
    # 添加颜色（白色）
    white_color = np.ones((len(template_pcd.points), 3)) * 0.9  # 浅灰白色
    template_pcd.colors = o3d.utility.Vector3dVector(white_color)
    
    print(f"✅ 模板点云生成完成：{len(template_pcd.points)}个点")
    print(f"📦 尺寸范围：{np.min(points, axis=0)} ~ {np.max(points, axis=0)} mm")
    
    return template_pcd

def save_template_files(template_pcd, base_path):
    """保存多种格式的模板文件"""
    
    # 确保目录存在
    os.makedirs(base_path, exist_ok=True)
    
    files_saved = []
    
    # 保存PLY格式（推荐）
    ply_path = os.path.join(base_path, "cube_template_50mm.ply")
    o3d.io.write_point_cloud(ply_path, template_pcd)
    files_saved.append(ply_path)
    print(f"✅ 已保存PLY格式: {ply_path}")
    
    # 转换为mesh并保存STL格式
    # 重新创建mesh用于STL导出
    cube_mesh = o3d.geometry.TriangleMesh.create_box(50/1000.0, 50/1000.0, 50/1000.0)
    cube_mesh.translate([-25/1000.0, -25/1000.0, -25/1000.0])
    cube_mesh.compute_vertex_normals()
    
    # 转换为毫米
    vertices = np.asarray(cube_mesh.vertices) * 1000.0
    cube_mesh.vertices = o3d.utility.Vector3dVector(vertices)
    
    stl_path = os.path.join(base_path, "cube_template_50mm.stl")
    o3d.io.write_triangle_mesh(stl_path, cube_mesh)
    files_saved.append(stl_path)
    print(f"✅ 已保存STL格式: {stl_path}")
    
    # 保存OBJ格式
    obj_path = os.path.join(base_path, "cube_template_50mm.obj")
    o3d.io.write_triangle_mesh(obj_path, cube_mesh)
    files_saved.append(obj_path)
    print(f"✅ 已保存OBJ格式: {obj_path}")
    
    return files_saved

def visualize_template(template_pcd):
    """可视化模板"""
    print("🔍 显示模板点云...")
    
    # 添加坐标轴
    coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=30.0)
    
    # 显示
    o3d.visualization.draw_geometries(
        [template_pcd, coordinate_frame],
        window_name="5cm正方体模板",
        width=800, height=600,
        left=100, top=100
    )

def load_template_from_file(file_path):
    """从文件加载模板"""
    if not os.path.exists(file_path):
        print(f"❌ 模板文件不存在: {file_path}")
        return None
    
    try:
        if file_path.endswith('.ply'):
            template_pcd = o3d.io.read_point_cloud(file_path)
        elif file_path.endswith('.stl') or file_path.endswith('.obj'):
            # 从mesh加载并转换为点云
            mesh = o3d.io.read_triangle_mesh(file_path)
            template_pcd = mesh.sample_points_uniformly(number_of_points=10000)
        else:
            print(f"❌ 不支持的文件格式: {file_path}")
            return None
            
        print(f"✅ 已加载模板: {len(template_pcd.points)}个点")
        return template_pcd
        
    except Exception as e:
        print(f"❌ 加载模板失败: {e}")
        return None

def main():
    """主函数 - 生成和测试模板"""
    print("🎯 5cm正方体模板生成器")
    print("=" * 50)
    
    # 生成模板
    template_pcd = create_cube_template(size=50.0, point_density=0.8)
    
    # 保存文件
    current_dir = os.path.dirname(os.path.abspath(__file__))
    template_dir = os.path.join(current_dir, "templates")
    
    saved_files = save_template_files(template_pcd, template_dir)
    
    print(f"\n📁 模板文件已保存到: {template_dir}")
    for file_path in saved_files:
        print(f"   - {os.path.basename(file_path)}")
    
    # 测试加载
    print(f"\n🧪 测试文件加载...")
    for file_path in saved_files:
        test_pcd = load_template_from_file(file_path)
        if test_pcd:
            print(f"✅ {os.path.basename(file_path)}: {len(test_pcd.points)}个点")
    
    # 可视化（可选）
    print(f"\n可视化模板？(y/n): ", end="")
    try:
        user_input = input().strip().lower()
        if user_input == 'y':
            visualize_template(template_pcd)
    except:
        pass
    
    print("\n🎉 模板生成完成！")
    print("\n📋 使用说明：")
    print("1. 如果有SolidWorks模型，请使用PLY或STL格式")
    print("2. 程序化生成的模板在 templates/ 目录下")
    print("3. 推荐使用PLY格式，兼容性最好")

if __name__ == "__main__":
    main()