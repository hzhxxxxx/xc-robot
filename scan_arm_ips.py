#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂IP检测工具
扫描192.168.58.x网段，寻找FR3机械臂设备
"""

import subprocess
import threading
import time
import socket
from concurrent.futures import ThreadPoolExecutor, as_completed

def ping_ip(ip):
    """ping指定IP，返回是否可达"""
    try:
        # Windows系统使用ping命令
        result = subprocess.run(['ping', '-n', '1', '-w', '500', ip], 
                              capture_output=True, text=True, timeout=2)
        return result.returncode == 0
    except:
        return False

def check_fr3_port(ip, port=8899):
    """检查指定IP的FR3端口是否开放"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(1)
        result = sock.connect_ex((ip, port))
        sock.close()
        return result == 0
    except:
        return False

def scan_network(base_ip="192.168.58.", start=1, end=254):
    """扫描网段内的设备"""
    print(f"扫描网段: {base_ip}{start}-{end}")
    print("━" * 50)
    
    active_ips = []
    fr3_candidates = []
    
    # 使用线程池并行ping
    with ThreadPoolExecutor(max_workers=50) as executor:
        future_to_ip = {}
        
        for i in range(start, end + 1):
            ip = f"{base_ip}{i}"
            future = executor.submit(ping_ip, ip)
            future_to_ip[future] = ip
        
        for future in as_completed(future_to_ip):
            ip = future_to_ip[future]
            try:
                if future.result():
                    active_ips.append(ip)
                    print(f"发现活跃设备: {ip}")
                    
                    # 检查是否为FR3设备
                    if check_fr3_port(ip):
                        fr3_candidates.append(ip)
                        print(f"检测到FR3端口开放: {ip}")
            except Exception as e:
                pass
    
    print("━" * 50)
    print(f"扫描结果:")
    print(f"   活跃设备数量: {len(active_ips)}")
    print(f"   FR3候选设备: {len(fr3_candidates)}")
    
    if active_ips:
        print(f"\n活跃设备列表:")
        for ip in sorted(active_ips):
            marker = "[FR3]" if ip in fr3_candidates else "[设备]"
            print(f"   {marker} {ip}")
    
    if fr3_candidates:
        print(f"\nFR3机械臂设备:")
        for ip in fr3_candidates:
            print(f"   [FR3] {ip}")
    else:
        print(f"\n未发现FR3机械臂设备")
    
    return active_ips, fr3_candidates

def main():
    """主函数"""
    print("XC-ROBOT 机械臂IP检测工具")
    print("=" * 50)
    
    # 已知的右臂IP
    known_right_arm = "192.168.58.2"
    print(f"已知右臂IP: {known_right_arm}")
    
    # 快速验证已知右臂
    print(f"\n验证已知右臂连接...")
    if ping_ip(known_right_arm):
        print(f"右臂连接正常: {known_right_arm}")
        if check_fr3_port(known_right_arm):
            print(f"右臂FR3端口开放")
    else:
        print(f"右臂无法连接: {known_right_arm}")
    
    # 扫描网段寻找其他设备
    print(f"\n扫描网段寻找其他机械臂...")
    active_ips, fr3_candidates = scan_network()
    
    # 分析结果
    print(f"\n分析结果:")
    if len(fr3_candidates) == 1:
        print(f"只发现一个FR3设备，可能是右臂")
    elif len(fr3_candidates) == 2:
        print(f"发现两个FR3设备:")
        for i, ip in enumerate(fr3_candidates, 1):
            if ip == known_right_arm:
                print(f"   {i}. {ip} (右臂 - 已知)")
            else:
                print(f"   {i}. {ip} (左臂 - 新发现)")
    elif len(fr3_candidates) > 2:
        print(f"发现多个FR3设备，需要进一步确认:")
        for i, ip in enumerate(fr3_candidates, 1):
            if ip == known_right_arm:
                print(f"   {i}. {ip} (右臂 - 已知)")
            else:
                print(f"   {i}. {ip} (候选设备)")
    else:
        print(f"未发现其他FR3设备")
        print(f"建议:")
        print(f"   1. 检查左臂是否通电")
        print(f"   2. 检查网络连接")
        print(f"   3. 确认左臂IP配置")

if __name__ == "__main__":
    main()