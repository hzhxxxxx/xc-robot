#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪依赖安装脚本
"""

import subprocess
import sys
import importlib

def check_package(package_name):
    """检查包是否已安装"""
    try:
        importlib.import_module(package_name)
        return True
    except ImportError:
        return False

def install_package(package_name):
    """安装包"""
    try:
        print(f"正在安装 {package_name}...")
        subprocess.check_call([sys.executable, '-m', 'pip', 'install', package_name])
        return True
    except subprocess.CalledProcessError as e:
        print(f"安装失败: {e}")
        return False

def main():
    """主安装程序"""
    print("乐白夹爪 Modbus RTU 依赖检查和安装")
    print("=" * 50)
    
    required_packages = [
        ('pymodbus', 'pymodbus'),
        ('serial', 'pyserial')
    ]
    
    install_needed = []
    
    # 检查已安装的包
    for import_name, package_name in required_packages:
        print(f"检查 {package_name}...", end=" ")
        if check_package(import_name):
            print("✅ 已安装")
        else:
            print("❌ 未安装")
            install_needed.append(package_name)
    
    # 安装缺失的包
    if install_needed:
        print(f"\n需要安装的包: {', '.join(install_needed)}")
        
        for package in install_needed:
            print(f"\n安装 {package}...")
            if install_package(package):
                print(f"✅ {package} 安装成功")
            else:
                print(f"❌ {package} 安装失败")
                return False
        
        # 重新检查
        print("\n重新检查安装结果:")
        for import_name, package_name in required_packages:
            print(f"检查 {package_name}...", end=" ")
            if check_package(import_name):
                print("✅ 已安装")
            else:
                print("❌ 仍未安装")
    else:
        print("\n✅ 所有依赖包已安装")
    
    print("\n依赖检查完成!")
    print("\n使用方法:")
    print("1. 运行简化测试: python lebai_gripper_simple.py")
    print("2. 运行完整控制: python lebai_gripper_modbus_control.py")
    print("3. 快速测试: python quick_test_gripper.py")
    
    print("\n推荐使用简化版本: lebai_gripper_simple.py")

if __name__ == "__main__":
    main()