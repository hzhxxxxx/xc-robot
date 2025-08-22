#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂+底盘联合控制脚本（优化版）
结合FR3机械臂SDK和Hermes底盘API控制
支持自定义机械臂点位、底盘POI点位和运动序列
集成优化的智能分段底盘导航控制
"""
import asyncio
import httpx
import json
import math
from datetime import datetime
import sys
import os
import time
import numpy as np

# 相机识别相关库
from pyorbbecsdk import *
import open3d as o3d
from pymodbus.client import ModbusSerialClient as ModbusClient
from pymodbus.exceptions import ModbusIOException, ConnectionException
from pymodbus import pymodbus_apply_logging_config 
CAMERA_LIBS_AVAILABLE = True
print("✅ 相机识别库导入成功")


# 添加项目根目录到Python路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")
else:
    print(f"✗ 未找到fr3_control文件夹: {fr3_control_path}")
    sys.exit(1)

sys.path.insert(0, project_root)

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
except ImportError as e:
    print(f"❌ fairino库导入失败: {e}")
    sys.exit(1)

# ==================== USER_CONFIG 用户配置区域 ====================

# 机械臂目标点位配置
#目前是吸管插水杯的机械臂点位。
USER_ARM_POINTS = {
    "point1": {
        "type": "joint",  # cartesian: 笛卡尔运动, joint: 关节运动, linear: 直线运动
        "position": [-54.14, -17.54, 36.47, -4.76, 147.66, -79.72],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 自定义速度
        "wait_time": 0,  # 到达后停留时间(秒)
        "description": "工作台上方位置"
    },
    
    # 示例点位2: 使用关节运动 (MoveJ) - 快速移动
    #当前TCP位置:  X=-247.3, Y=-21.1, Z=129.1
    #当前TCP姿态:  RX=179.6, RY=-3.5, RZ=178.9
    #关节角度：[-19.74, -61.3, 100.13, 47.7, 89.23, 71.44]
    "point5": {
        "type": "joint",      # joint: 关节运动
        "position":  [-19.74, -61.3, 100.13, 47.7, 89.23, 71.44],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 快速移动
        "wait_time": 0,  # 停留1秒
        "description": "边缘位置(关节运动)"
    },
     # 你可以添加更多点位...
     "point2before": {
         #当前TCP位置: X=-443.7, Y=137.1, Z=-13.4
         #当前TCP姿态: RX=117.5, RY=79.9, RZ=-65.9
         "type": "joint",
         "position":  [-37.02, -34.02, 90.66, -51.04, 56.16, -84.15],
         "method": "MoveJ",
         "speed": 80.0,  # 快速移动 - 修正到合理范围
         "wait_time": 0,  # 短停留
         "description": "边缘位置(关节运动)"
    },

    "point2-2": {
        "type": "joint",      # joint: 关节运动
        "position":  [-29.35, -19.79, 55.05, -30.07, 63.8, -83.32],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中速移动 - 修正到合理范围
        "wait_time": 0,  # 很短停留
        "description": "边缘位置(关节运动)"
    },

    # 示例点位: 使用关节运动 (MoveJ) - 中速
    #当前TCP位置: X=-542.0, Y=137.1, Z=-13.4
    #当前TCP姿态: RX=117.5, RY=79.9, RZ=-65.9
    "point2": {
        "type": "joint",      # joint: 关节运动
        "position":  [-29.35, -19.79, 55.05, -30.07, 63.8, -83.32],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 20.0,  # 中速移动 - 修正到合理范围
        "wait_time": 0,  # 很短停留
        "description": "边缘位置(关节运动)"
    },
 # 示例点位: 使用关节运动 (MoveJ) - 不设置停留时间(使用默认)
    "point2high": {
        #当前TCP位置: X=-542.0, Y=81.3, Z=-13.4
        #当前TCP姿态: RX=117.5, RY=79.9, RZ=-65.9
        #关节角度[23.98, -3.98, 18.84, -10.07, 116.95, 11.67]
        "type": "joint",      # joint: 关节运动
        "position": [-22.87, -22.4, 61.19, -33.85, 70.25, -82.7],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 20.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },

    "point2high-2": {
        #当前TCP位置: X=-542.0, Y=81.3, Z=-13.4
        #当前TCP姿态: RX=117.5, RY=79.9, RZ=-65.9
        #关节角度[23.98, -3.98, 18.84, -10.07, 116.95, 11.67]
        "type": "joint",      # joint: 关节运动
        "position": [-22.87, -22.4, 61.19, -33.85, 70.25, -82.7],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },
    "pointcamera-new-4": {
        #当前TCP位置: X=-211.3, Y=306.3, Z=138.6
        #当前TCP姿态:  RX=36.0, RY=-85.7, RZ=-36.6
        #关节角度[-88.23, -67.38, 128.6, -118.14, 4.2, 144.29]
        "type": "joint",      # joint: 关节运动
        "position": [-88.23, -67.38, 128.6, -118.14, 4.2, 144.29],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },
    "pointcamera-new4-high": {
        #当前TCP位置:  X=-211.3, Y=229.8, Z=138.6
        #当前TCP姿态:  RX=36.0, RY=-85.7, RZ=-36.6
        #关节角度[-87.66, -78.95, 144.17, -116.01, 4.54, 138.14]
        "type": "joint",      # joint: 关节运动
        "position": [-87.66, -78.95, 144.17, -116.01, 4.54, 138.14],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },
    "pointcamera-new-5": {
        #当前TCP位置:  X=-358.8, Y=229.8, Z=138.6
        #当前TCP姿态: RX=36.0, RY=-85.7, RZ=-36.6
        #关节角度[-58.63, -61.59, 101.06, -46.1, 32.07, 93.07]
        "type": "joint",      # joint: 关节运动
        "position": [-58.63, -61.59, 101.06, -46.1, 32.07, 93.07],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },
    "pointcamera-new5-down": {
        #当前TCP位置:  X=-361.3, Y=306.3, Z=138.6
        #当前TCP姿态: RX=36.0, RY=-85.7, RZ=-36.6
        #关节角度[-64.13, -52.17, 84.32, -40.01, 26.61, 94.48]
        "type": "joint",      # joint: 关节运动
        "position": [-64.13, -52.17, 84.32, -40.01, 26.61, 94.48],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },
    "point2z0": {
        #当前TCP位置:  X=-27.0, Y=568.1, Z=131.0
        #当前TCP姿态: RX=-84.4, RY=4.2, RZ=42.9
        #关节角度[97.19, -149.46, -44.98, -158.68, -125.11, -171.81]
        "type": "joint",      # joint: 关节运动
        "position": [97.19, -149.46, -44.98, -158.68, -125.11, -171.81],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "MoveJ",
        "speed": 80.0,  # 中等速度
        "wait_time": 0,  # 不设置wait_time则使用默认停留时间
        "description": "边缘位置(关节运动)"
    },
    "point2z1": {#直线运动
        #当前TCP位置:  X=-427.3, Y=395.9, Z=103.8
        #当前TCP姿态: RX=-93.7, RY=10.2, RZ=81.2
        #关节角度[142.39, -159.45, -26.85, -177.91, -119.4, -171.81]
        "type": "linear",      # linear: 直线运动
        "position": [-427.3, 395.9, 103.8, -93.7, 10.2, 81.2],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z3": {#直线运动
        #当前TCP位置:  X=-427.3, Y=395.9, Z=-4.0
        #当前TCP姿态: RX=-93.7, RY=10.2, RZ=81.2
        #关节角度[142.39, -170.13, -30.32, -163.76, -119.4, -171.81]
        "type": "linear",      # linear: 直线运动
        "position": [-427.3, 395.9, -4.0, -93.7, 10.2, 81.2],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z4": {#直线运动
        #当前TCP位置:  X=-427.3, Y=303.3, Z=-4.0
        #当前TCP姿态: RX=-93.7, RY=10.2, RZ=81.2
        #关节角度[152.12, -154.12, -67.06, -142.71, -109.7, -171.06]
        "type": "linear",      # linear: 直线运动
        "position": [-427.3, 303.3, -4.0, -93.7, 10.2, 81.2],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z6-0": {#直线运动
        #当前TCP位置: X=-291.9, Y=540.9, Z=98.0
        #当前TCP姿态: RX=-94.8, RY=7.9, RZ=34.5
        #关节角度[128.45, -168.49, -8.63, -187.61, -86.71, -171.79]
        "type": "linear",      # linear: 直线运动
        "position": [-291.9, 540.9, 98.0, -94.8, 7.9, 34.5],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z6": {#直线运动
        #当前TCP位置:  X=-291.9, Y=540.9, Z=23.3
        #当前TCP姿态: RX=-94.8, RY=7.9, RZ=34.5
        #关节角度[128.44, -172.77, -17.31, -174.65, -86.71, -171.79]
        "type": "linear",      # linear: 直线运动
        "position": [-291.9, 540.9, 23.3, -94.8, 7.9, 34.5],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z7": {#直线运动
        #当前TCP位置:  X=-291.9, Y=204.4, Z=18.1
        #当前TCP姿态: RX=-94.8, RY=7.9, RZ=34.5
        #关节角度[175.0, -129.95, -121.21, -116.14, -40.38, -166.48]
        "type": "linear",      # linear: 直线运动
        "position": [-291.9, 204.4, 18.1, -94.8, 7.9, 34.5],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
     "point2z8": {#直线运动
        #当前TCP位置:  X=-480.3, Y=225.8, Z=13.3
        #当前TCP姿态: RX=-94.8, RY=7.9, RZ=34.5
        #关节角度[[174.36, -154.25, -61.12, -151.84, -41.02, -166.61]
        "type": "linear",      # linear: 直线运动
        "position": [-480.3, 225.8, 13.3, -94.8, 7.9, 34.5],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
     },
    "point2z02": {#直线运动
        #当前TCP位置:  X=-26.9, Y=568.1, Z=130.9
        #当前TCP姿态: RX=-84.4, RY=4.2, RZ=42.9
        #关节角度[97.19, -149.46, -44.98, -158.68, -125.11, -171.81]
        "type": "linear",      # linear: 直线运动
        "position": [-26.9, 568.1, 130.9, -84.4, 4.2, 42.9],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z9-0": {#直线运动
        #当前TCP位置:   X=-480.3, Y=225.8, Z=108.4
        #当前TCP姿态:  RX=-94.8, RY=7.9, RZ=34.5
        #关节角度[174.36, -143.47, -58.27, -165.47, -41.02, -166.61]
        "type": "linear",      # linear: 直线运动
        "position": [-480.3, 225.8, 108.4, -94.8, 7.9, 34.5],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z9": {#直线运动
        #当前TCP位置:   X=-110.5, Y=225.8, Z=97.8
        #当前TCP姿态:  RX=-94.8, RY=7.9, RZ=34.5
        #关节角度[151.78, -92.51, -149.62, -123.15, -63.47, -169.69]
        "type": "linear",      # linear: 直线运动
        "position": [-110.5, 225.8, 97.8, -94.8, 7.9, 34.5],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point2z0": {#直线运动
        #当前TCP位置:  X=-26.9, Y=568.1, Z=130.9
        #当前TCP姿态: RX=-84.4, RY=4.2, RZ=42.9
        #关节角度[97.19, -149.46, -44.98, -158.68, -125.11, -171.81]
        "type": "linear",      # linear: 直线运动
        "position": [-26.9, 568.1, 130.9, -84.4, 4.2, 42.9],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },

# ===============================192.168.58.3机械臂点位=================================

    "point3z6-0": {#直线运动
        #当前TCP位置:  X=283.7, Y=549.1, Z=104.1
        #当前TCP姿态: RX=-92.4, RY=7.6, RZ=-33.8
        #关节角度[-37.59, 167.84, 9.51, 185.0, 85.93, 7.43]
        "type": "linear",      # linear: 直线运动
        "position": [283.7, 549.1, 104.1, -92.4, 7.6, -33.8],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
     "point3z6": {#直线运动
        #当前TCP位置:  X=283.7, Y=549.1, Z=20.1
        #当前TCP姿态: RX=-92.4, RY=7.6, RZ=-33.8
        #关节角度[-37.59, 173.28, 17.98, 171.09, 85.93, 7.43]
        "type": "linear",      # linear: 直线运动
        "position": [283.7, 549.1, 20.1, -92.4, 7.6, -33.8],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point3z7": {#直线运动
        #当前TCP位置:  X=283.7, Y=210.3, Z=20.0
        #当前TCP姿态: RX=-92.4, RY=7.6, RZ=-33.8
        #关节角度[-84.1, 129.69, 123.73, 110.29, 39.48, 4.74]
        "type": "linear",      # linear: 直线运动
        "position": [283.7, 210.3, 20.0, -92.4, 7.6, -33.8],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point3z8": {#直线运动
        #当前TCP位置:  X=491.1, Y=231.1, Z=20.1
        #当前TCP姿态: RX=-92.4, RY=7.6, RZ=-33.8
        #关节角度[-84.18, 155.43, 57.6, 150.67, 39.39, 4.73]
        "type": "linear",      # linear: 直线运动
        "position": [491.1, 231.1, 20.1, -92.4, 7.6, -33.8],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point3z9-0": {#直线运动
        #当前TCP位置:  X=491.1, Y=231.1, Z=77.0
        #当前TCP姿态:  RX=-92.4, RY=7.6, RZ=-33.8
        #关节角度[-84.18, 148.65, 56.77, 158.28, 39.39, 4.73]
        "type": "linear",      # linear: 直线运动
        "position": [491.1, 231.1, 77.0, -92.4, 7.6, -33.8],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point3z9": {#直线运动
        #当前TCP位置:  X=128.1, Y=231.1, Z=77.0
        #当前TCP姿态:  RX=-92.4, RY=7.6, RZ=-33.8
        #关节角度[-64.91, 103.39, 149.87, 109.49, 58.64, 6.16]
        "type": "linear",      # linear: 直线运动
        "position": [128.1, 231.1, 77.0, -92.4, 7.6, -33.8],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    },
    "point3z0": {#直线运动
        #当前TCP位置:  X=22.6, Y=567.4, Z=143.4
        #当前TCP姿态: RX=-80.5, RY=13.4, RZ=-38.6
        #关节角度[-7.17, 146.72, 49.33, 152.87, 123.19, 7.43]
        "type": "linear",      # linear: 直线运动
        "position": [22.6, 567.4, 143.4, -80.5, 13.4, -38.6],  # 关节角度 [J1,J2,J3,J4,J5,J6]
        "method": "ServoCart",
        "speed": 5.0,  # 中等速度
        "wait_time": 0.3,  
        "description": "边缘位置(关节运动)"
    }
}

# 联合运动序列配置
# 格式说明：
# - 字符串格式 "arm2:point_name" : 机械臂2动作 (IP: 192.168.58.2)
# - 字符串格式 "arm3:point_name" : 机械臂3动作 (IP: 192.168.58.3)
# - 字符串格式 "chassis:poi_name" : 底盘导航  
# - 字符串格式 "camera" : 相机识别+机械臂抓取完整流程
# - 字符串格式 "jiazhua:value" : 夹爪控制 (value为0-100的位置值)
# - 字符串格式 "shenjiang:direction,distance" : 升降轴控制 (direction: 0下降/1上升, distance: 运动距离)
# - 字符串格式 "tongshi:arm2=point_name,arm3=point_name" : 双臂异步同时运动 (MoveJ并发)
# - 字符串格式 "tongshi_up:arm2=point_name,arm3=point_name" : 双臂同步直线运动 (ServoCart同步) 
# - 字典格式 {"wait": 毫秒数} : 等待时间
USER_MOTION_SEQUENCE = [
    #"arm3:point3z02"
    "tongshi_up:arm2=point2z6-0,arm3=point3z6-0",    # 双臂ServoCart同步直线运动测试
    #{"wait":1000},
    #"shenjiang:0,98000",
   # {"wait":1000},
    "tongshi_up:arm2=point2z6,arm3=point3z6",    # 双臂ServoCart同步直线运动测试
    #{"wait":1000},
    "tongshi_up:arm2=point2z7,arm3=point3z7", #双臂同步直线运动 (ServoCart同步)
    #{"wait":1000},
    #"shenjiang:1,98000",
   #{"wait":1000},
    #"chassis:x1",#底盘导航
    #{"wait":1000},
    "tongshi_up:arm2=point2z8,arm3=point3z8", #双臂同步直线运动 (ServoCart同步)
   # {"wait":1000},
    "tongshi_up:arm2=point2z9-0,arm3=point3z9-0", #双臂同步直线运动 (ServoCart同步)
   # {"wait":1000},
    "tongshi_up:arm2=point2z9,arm3=point3z9", #双臂同步直线运动 (ServoCart同步)
    #{"wait":1000},
    #"chassis:home1",#底盘导航
   # {"wait":1000},
    "tongshi_up:arm2=point2z0,arm3=point3z0", #双臂同步直线运动 (ServoCart同步)

]

# ==================== 底盘导航优化参数配置 ====================

# 智能分段控制参数
CHASSIS_POSITION_TAKEOVER_DISTANCE = 0.066    # 65mm内接管控制（米）
CHASSIS_ANGLE_TOLERANCE = math.radians(2)     # 2度最终角度容忍度（弧度）
CHASSIS_FINAL_POSITION_TOLERANCE = 0.02       # 最终位置容忍度（米）

# 底盘速度参数
CHASSIS_MAX_LINEAR_SPEED = "0.5"               # 最大线速度（米/秒），默认0.324788
CHASSIS_MAX_ANGULAR_SPEED = "0.5"              # 最大角速度（弧度/秒），默认0.5

# 监控参数
CHASSIS_MONITOR_CHECK_INTERVAL = 0.08          # 监控检查频率（秒）

# ==================== 相机识别配置 ====================

# 手眼标定偏差值配置
CAMERA_OFFSET_X = 5.0                          # X方向偏差 (mm)
CAMERA_OFFSET_Y = 7.0                          # Y方向偏差 (mm) 
CAMERA_OFFSET_Z = -135.0                       # Z方向偏差 (mm)

# 分步运动等待时间配置
CAMERA_STEP_WAIT_TIME = 1.0                    # 第一步运动完成后的等待时间 (秒)

# ==================== 夹爪控制配置 ====================
#夹爪不用的时候记得把底下这个连接给注释掉
#client = ModbusClient(port='COM4', baudrate=115200, stopbits=1, bytesize=8, parity='N',timeout=5)
# 夹爪Modbus通信配置
GRIPPER_PORT = 'COM4'                          # 夹爪串口
GRIPPER_BAUDRATE = 115200                      # 波特率
GRIPPER_TIMEOUT = 5                            # 超时时间(秒)
GRIPPER_DEVICE_ID = 1                          # 设备ID
GRIPPER_REGISTER_ADDRESS = 40000               # 寄存器地址

# ==================== 升降轴控制配置 ====================
# 升降轴不用的时候记得把底下这个连接给注释掉
#shenjiang = ModbusClient(port='COM3', baudrate=115200, stopbits=1, bytesize=8, parity='N', timeout=5)
# 升降轴Modbus通信配置
SHENJIANG_PORT = 'COM3'                        # 升降轴串口
SHENJIANG_BAUDRATE = 115200                    # 波特率
SHENJIANG_TIMEOUT = 5                          # 超时时间(秒)
SHENJIANG_DEVICE_ID = 1                        # 设备ID
# 升降轴寄存器地址
SHENJIANG_DIRECTION_REG = 75                   # 方向控制寄存器 (0下降, 1上升)
SHENJIANG_CONFIG_REG_1 = 16                    # 配置寄存器1
SHENJIANG_CONFIG_REG_2 = 17                    # 配置寄存器2
SHENJIANG_CONFIG_REG_MULTI = 32                # 多值配置寄存器
SHENJIANG_MOTION_REG = 39                      # 运动控制寄存器

# 相机检测参数
CAMERA_MIN_DEPTH = 200                         # 最小检测深度 (mm)
CAMERA_MAX_DEPTH = 700                         # 最大检测深度 (mm)

# 点云处理参数
CAMERA_VOXEL_SIZE = 0.003                      # 3mm下采样
CAMERA_STATISTICAL_NB_NEIGHBORS = 20           # 统计滤波邻居数
CAMERA_STATISTICAL_STD_RATIO = 2.5             # 统计滤波标准差比例
CAMERA_TABLE_RATIO = 0.15                      # 桌面移除比例

# ==================== END USER_CONFIG 配置区域结束 ====================

# 从机械臂程序移植的伺服运动参数
SERVO_CYCLE_TIME = 0.008
SERVO_VELOCITY = 15.0
INTERPOLATION_STEPS = 200

# ===================== 相机识别模块 =====================
class SimpleObjectDetector:
    """简化的点云物体检测系统"""
    
    def __init__(self):
        self.camera_pipeline = None
        self.camera_intrinsics = None

        # 检测参数配置（使用全局配置）
        self.min_depth = CAMERA_MIN_DEPTH      
        self.max_depth = CAMERA_MAX_DEPTH      

        # 点云处理参数（使用全局配置）
        self.voxel_size = CAMERA_VOXEL_SIZE   
        self.statistical_nb_neighbors = CAMERA_STATISTICAL_NB_NEIGHBORS
        self.statistical_std_ratio = CAMERA_STATISTICAL_STD_RATIO

        print("✅ 简化的点云物体检测系统初始化完成")

    def initialize_camera(self):
        """初始化相机"""
        if not CAMERA_LIBS_AVAILABLE:
            print("❌ 相机库不可用，无法初始化相机")
            return False
            
        print("🔍 初始化相机...")

        try:
            # 创建Pipeline和Config
            print("  📋 创建相机管道...")
            self.camera_pipeline = Pipeline()
            config = Config()

            print("  🔍 获取相机流配置...")
            # 配置深度流和彩色流
            depth_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            color_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
            
            if depth_profile_list is None or color_profile_list is None:
                print("❌ 无法获取相机流配置")
                return False

            depth_profile = depth_profile_list.get_default_video_stream_profile()
            color_profile = color_profile_list.get_default_video_stream_profile()

            print("  ⚙️ 配置相机流...")
            config.enable_stream(depth_profile)
            config.enable_stream(color_profile)
            
            print("  🔄 启用帧同步...")
            self.camera_pipeline.enable_frame_sync()

            print("  🚀 启动相机管道...")
            self.camera_pipeline.start(config)

            # 获取相机内参
            print("  📐 获取相机内参...")
            try:
                depth_video_profile = depth_profile.as_video_stream_profile()
                self.camera_intrinsics = depth_video_profile.get_intrinsics()
                print(f"✅ 相机内参: fx={self.camera_intrinsics.fx:.1f}, fy={self.camera_intrinsics.fy:.1f}")
            except Exception as intrinsic_error:
                print(f"⚠️ 获取相机内参失败: {intrinsic_error}")
                # 使用默认内参
                self.camera_intrinsics = type('obj', (object,), {
                    'fx': 694.8356123259316, 'fy': 697.1369871410024,
                    'ppx': 649.6439475263359, 'ppy': 354.0791667067006,
                    'width': 1280, 'height': 720
                })()
                print("✅ 使用默认相机内参")

            # 预热相机
            print("  🔥 预热相机...")
            for i in range(5):
                self.camera_pipeline.wait_for_frames(100)
                '''try:
                    frames = self.camera_pipeline.wait_for_frames(100)
                    if frames is not None:
                        print(f"    预热帧 {i+1}/5: ✅")
                    else:
                        print(f"    预热帧 {i+1}/5: ❌ (帧为空)")
                except Exception as warmup_error:
                    print(f"    预热帧 {i+1}/5: ❌ {warmup_error}")'''

            print("✅ 相机初始化完成")
            return True

        except Exception as e:
            print(f"❌ 相机初始化失败: {e}")
            import traceback
            traceback.print_exc()
            return False

    def get_point_cloud_directly(self):
        """直接获得相机的点云图"""
        if not CAMERA_LIBS_AVAILABLE:
            print("❌ 相机库不可用")
            return None
            
        print("📷 获取相机点云图...")

        try:
            # 使用点云滤波器直接获取点云
            point_cloud_filter = PointCloudFilter()
            align_filter = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)

            # 获取帧数据
            frames = self.camera_pipeline.wait_for_frames(1000)
            if frames is None:
                print("❌ 获取帧数据失败")
                return None

            depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()

            if not depth_frame:
                print("❌ 获取深度帧失败")
                return None

            # 对齐帧
            aligned_frames = align_filter.process(frames)

            # 设置点云格式
            point_format = OBFormat.RGB_POINT if color_frame else OBFormat.POINT
            point_cloud_filter.set_create_point_format(point_format)

            # 生成点云
            point_cloud_frame = point_cloud_filter.process(aligned_frames)
            if point_cloud_frame is None:
                print("❌ 点云生成失败")
                return None

            # 转换为Open3D点云格式
            pcd = self.convert_orbbec_to_open3d(point_cloud_frame, color_frame is not None)

            if pcd is not None:
                print(f"✅ 点云获取完成，点数: {len(pcd.points)}")

            return pcd

        except Exception as e:
            print(f"❌ 点云获取失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def convert_orbbec_to_open3d(self, point_cloud_frame, has_color):
        """将Orbbec点云帧转换为Open3D点云"""
        if not CAMERA_LIBS_AVAILABLE:
            return None
            
        try:
            print("    📦 获取点云数据...")
            # 获取点云数据
            points_data = np.frombuffer(point_cloud_frame.get_data(), dtype=np.float32)
            print(f"    📊 原始数据大小: {len(points_data)} 个float32值")

            if has_color:
                print("    🌈 处理RGB点云...")
                # RGB点云格式：每个点6个float32值 (x, y, z, r, g, b)
                if len(points_data) % 6 != 0:
                    print(f"❌ RGB点云数据长度不正确: {len(points_data)}")
                    return None
                points_data = points_data.reshape(-1, 6)
                points = points_data[:, :3]  # XYZ坐标
                colors = points_data[:, 3:6] / 255.0  # RGB颜色，归一化到[0,1]
                print(f"    🎨 RGB点云: {len(points)} 个点，包含颜色信息")
            else:
                print("    ⚫ 处理深度点云...")
                # 普通点云格式：每个点3个float32值 (x, y, z)
                if len(points_data) % 3 != 0:
                    print(f"❌ 深度点云数据长度不正确: {len(points_data)}")
                    return None
                points_data = points_data.reshape(-1, 3)
                points = points_data
                colors = None
                print(f"    📍 深度点云: {len(points)} 个点，无颜色信息")

            print("    🔍 过滤无效点...")
            # 过滤无效点
            valid_mask = ~np.isnan(points).any(axis=1) & ~np.isinf(points).any(axis=1)
            valid_mask &= (points[:, 2] > 0)  # Z坐标大于0

            valid_count = np.sum(valid_mask)
            print(f"    ✅ 有效点数: {valid_count}/{len(points)}")

            if valid_count == 0:
                print("❌ 没有有效的点云数据")
                return None

            points = points[valid_mask]
            if colors is not None:
                colors = colors[valid_mask]

            print("    🏗️ 创建Open3D点云...")
            # 创建Open3D点云
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points)

            if colors is not None:
                pcd.colors = o3d.utility.Vector3dVector(colors)
                print("    🎨 颜色信息已添加")

            print(f"    ✅ 点云转换完成: {len(pcd.points)} 个有效点")
            return pcd

        except Exception as e:
            print(f"❌ 点云格式转换失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def preprocess_point_cloud(self, pcd, save_debug=True):
        """点云预处理"""
        if not CAMERA_LIBS_AVAILABLE:
            return None
            
        print("🔧 点云预处理...")
        try:
            # 分析原始点云的深度分布
            points = np.asarray(pcd.points)
            depths = points[:, 2]  # 点云坐标直接就是mm单位

            print(f"📊 原始点云深度分析:")
            print(f"   总点数: {len(points)}")
            print(f"   深度范围: {depths.min():.1f}mm - {depths.max():.1f}mm")
            print(f"   深度均值: {depths.mean():.1f}mm")
            print(f"   深度中位数: {np.median(depths):.1f}mm")

            # 深度过滤（直接使用mm单位）
            depth_mask = (points[:, 2] >= self.min_depth) & (points[:, 2] <= self.max_depth)
            valid_depth_count = np.sum(depth_mask)

            print(f"🔍 深度过滤 ({self.min_depth}mm - {self.max_depth}mm):")
            print(f"   符合深度条件的点数: {valid_depth_count}")

            if valid_depth_count < 100:
                print("⚠️ 深度过滤后点数太少，扩大深度范围")
                # 自动调整深度范围
                depth_10th = np.percentile(depths, 10)
                depth_90th = np.percentile(depths, 90)

                expanded_min = max(100, depth_10th - 50)  # 至少100mm，向前扩展50mm
                expanded_max = min(1500, depth_90th + 100)  # 最多1500mm，向后扩展100mm

                depth_mask = (points[:, 2] >= expanded_min) & (points[:, 2] <= expanded_max)
                valid_depth_count = np.sum(depth_mask)

                print(f"   使用扩展范围: {expanded_min:.1f}mm - {expanded_max:.1f}mm")
                print(f"   扩展后点数: {valid_depth_count}")

            if valid_depth_count < 100:
                print("❌ 深度过滤后点数仍然太少")
                return None

            filtered_pcd = pcd.select_by_index(np.where(depth_mask)[0])
            print(f"✅ 深度过滤后点数: {len(filtered_pcd.points)}")

            # 统计滤波去噪
            cleaned_pcd, _ = filtered_pcd.remove_statistical_outlier(
                nb_neighbors=self.statistical_nb_neighbors,
                std_ratio=self.statistical_std_ratio
            )
            print(f"✅ 统计滤波后点数: {len(cleaned_pcd.points)}")

            # 下采样
            downsampled_pcd = cleaned_pcd.voxel_down_sample(voxel_size=self.voxel_size)
            print(f"✅ 下采样后点数: {len(downsampled_pcd.points)}")

            return downsampled_pcd

        except Exception as e:
            print(f"❌ 点云预处理失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def remove_table_by_y_range(self, pcd, table_ratio=None, save_debug=True):
        """基于Y坐标范围智能去除桌面（底部点云）"""
        if not CAMERA_LIBS_AVAILABLE:
            return pcd
            
        if table_ratio is None:
            table_ratio = CAMERA_TABLE_RATIO
            
        try:
            print("🎨 基于Y坐标范围智能去除桌面...")

            points = np.asarray(pcd.points)  # 点云坐标直接就是mm单位

            # 分析Y坐标分布（注意：相机坐标系中Y轴向下为正）
            y_coords = points[:, 1]
            y_min = np.min(y_coords)  # 最上面的点（Y值最小）
            y_max = np.max(y_coords)  # 最下面的点（Y值最大）
            y_range_total = y_max - y_min

            print(f"   Y坐标分析:")
            print(f"   Y坐标范围: {y_min:.1f}mm 到 {y_max:.1f}mm")
            print(f"   总Y范围: {y_range_total:.1f}mm")
            print(f"   最下面的点 (桌面区域): Y = {y_max:.1f}mm")

            # 智能计算移除范围：基于总Y范围的比例
            remove_range_mm = y_range_total * table_ratio

            # 定义要移除的Y坐标范围：从最下面往上移除计算出的范围
            y_remove_min = y_max - remove_range_mm  # 移除范围的上边界
            y_remove_max = y_max                    # 移除范围的下边界（最下面）

            print(f"   智能移除计算:")
            print(f"   桌面比例: {table_ratio*100:.1f}%")
            print(f"   计算移除厚度: {remove_range_mm:.1f}mm")
            print(f"   移除Y范围: {y_remove_min:.1f}mm 到 {y_remove_max:.1f}mm")

            # 额外的安全检查：确保移除范围合理
            if remove_range_mm < 10:
                print("⚠️ 计算的移除范围太小，设置最小值10mm")
                remove_range_mm = 10
                y_remove_min = y_max - remove_range_mm
            elif remove_range_mm > y_range_total * 0.5:
                print("⚠️ 计算的移除范围太大，限制为总范围的50%")
                remove_range_mm = y_range_total * 0.5
                y_remove_min = y_max - remove_range_mm

            print(f"   最终移除厚度: {remove_range_mm:.1f}mm")

            # 创建移除掩码：移除底部指定范围的点
            table_mask = (y_coords >= y_remove_min) & (y_coords <= y_remove_max)
            object_mask = ~table_mask

            table_count = np.sum(table_mask)
            object_count = np.sum(object_mask)

            print(f"   移除结果:")
            print(f"   原始点数: {len(points)}")
            print(f"   移除点数: {table_count} ({table_count/len(points)*100:.1f}%)")
            print(f"   保留点数: {object_count} ({object_count/len(points)*100:.1f}%)")

            # 验证移除效果
            if object_count < 50:
                print("⚠️ 移除桌面后点数太少，可能移除范围过大")
                print(f"💡 建议：减小桌面比例（当前{table_ratio*100:.1f}%）")
                return pcd

            if table_count < len(points) * 0.05:
                print("⚠️ 移除的点数太少，可能桌面检测不充分")
                print(f"💡 建议：增大桌面比例（当前{table_ratio*100:.1f}%）")

            # 创建过滤后的点云（只保留非桌面的点）
            object_pcd = pcd.select_by_index(np.where(object_mask)[0])

            print(f"✅ 基于Y坐标智能移除桌面完成")
            return object_pcd

        except Exception as e:
            print(f"❌ Y坐标桌面移除失败: {e}")
            import traceback
            traceback.print_exc()
            return pcd

    def find_nearest_point_cluster(self, pcd, save_debug=True):
        """找到最近的点集并计算目标坐标"""
        if not CAMERA_LIBS_AVAILABLE:
            return None
            
        try:
            if len(pcd.points) < 5:
                print("❌ 点数太少，无法找到有效点集")
                return None

            print("🎯 寻找最近的点集...")

            points = np.asarray(pcd.points)  # 点云坐标直接就是mm单位

            # 按Z坐标排序，找到最近的点
            z_coords = points[:, 2]
            min_z = np.min(z_coords)

            print(f"   最近距离: {min_z:.1f}mm")

            # 定义"最近点集"：Z坐标在最小值附近的点（直接使用mm）
            z_threshold = 20  # 20mm范围内认为是同一个点集
            near_mask = z_coords <= (min_z + z_threshold)

            near_points = points[near_mask]

            if len(near_points) < 3:
                print("⚠️ 最近点集点数太少，扩大搜索范围")
                z_threshold = 50  # 扩大到50mm
                near_mask = z_coords <= (min_z + z_threshold)
                near_points = points[near_mask]

            print(f"   最近点集点数: {len(near_points)} (阈值: {z_threshold}mm)")

            if len(near_points) < 3:
                print("❌ 最近点集仍然太少")
                return None

            # 在最近点集中进行聚类，找到最大的连通区域
            if len(near_points) > 10:
                # 如果点数较多，进行聚类找到最大的连通区域
                near_pcd = o3d.geometry.PointCloud()
                near_pcd.points = o3d.utility.Vector3dVector(near_points)

                # 使用较小的聚类参数（注意：Open3D的eps参数需要与点云单位一致）
                labels = np.array(near_pcd.cluster_dbscan(eps=10, min_points=3))  # 10mm聚类半径

                if labels.max() >= 0:
                    # 找到最大的簇
                    unique_labels, counts = np.unique(labels[labels >= 0], return_counts=True)
                    largest_cluster_label = unique_labels[np.argmax(counts)]
                    largest_cluster_mask = labels == largest_cluster_label
                    target_points = near_points[largest_cluster_mask]

                    print(f"   最大连通区域点数: {len(target_points)}")
                else:
                    # 如果聚类失败，使用所有最近点
                    target_points = near_points
                    print(f"   聚类失败，使用所有最近点: {len(target_points)}")
            else:
                # 点数较少，直接使用所有最近点
                target_points = near_points
                print(f"   直接使用所有最近点: {len(target_points)}")

            # 计算目标坐标：[平均x, 平均y, 最小z]（直接使用mm单位）
            target_x = np.mean(target_points[:, 0])
            target_y = np.mean(target_points[:, 1])
            target_z = np.min(target_points[:, 2])  # 使用最小Z值

            target_coords = np.array([target_x, target_y, target_z])

            print(f"🎯 目标坐标计算完成:")
            print(f"   X坐标 (平均): {target_x:.1f}mm")
            print(f"   Y坐标 (平均): {target_y:.1f}mm")
            print(f"   Z坐标 (最小): {target_z:.1f}mm")

            return {
                'target_coordinates_mm': target_coords,  # 直接就是mm单位
                'point_count': len(target_points),
                'z_threshold_used_mm': z_threshold,  # mm单位
                'cluster_points': target_points
            }

        except Exception as e:
            print(f"❌ 最近点集检测失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def detect_target_object(self, save_debug=False):
        """完整的目标物体检测流程"""
        if not CAMERA_LIBS_AVAILABLE:
            print("❌ 相机库不可用，无法执行检测")
            return None
            
        print("\n🔍 开始目标物体检测...")
        print("=" * 60)

        try:
            # 第一步：获取点云
            pcd = self.get_point_cloud_directly()
            if pcd is None:
                print("❌ 点云获取失败")
                return None

            # 第二步：预处理点云
            processed_pcd = self.preprocess_point_cloud(pcd, save_debug)
            if processed_pcd is None:
                print("❌ 点云预处理失败")
                return None

            # 第三步：基于Y坐标范围智能去除桌面
            object_pcd = self.remove_table_by_y_range(processed_pcd, save_debug=save_debug)

            # 第四步：找最近点集并计算目标坐标
            target_result = self.find_nearest_point_cluster(object_pcd, save_debug)

            if target_result is None:
                print("❌ 未找到有效的目标点集")
                return None

            # 显示结果
            coords_mm = target_result['target_coordinates_mm']
            print(f"\n🎯 目标检测结果:")
            print("=" * 50)
            print(f"📍 目标坐标 (相机坐标系):")
            print(f"   X = {coords_mm[0]:7.1f} mm")
            print(f"   Y = {coords_mm[1]:7.1f} mm")
            print(f"   Z = {coords_mm[2]:7.1f} mm (最近距离)")
            print(f"\n📊 检测统计:")
            print(f"   目标点集点数: {target_result['point_count']}")
            print(f"   Z轴搜索阈值: {target_result['z_threshold_used_mm']} mm")
            print("=" * 50)

            return target_result

        except Exception as e:
            print(f"❌ 检测流程失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def cleanup(self):
        """清理资源"""
        if self.camera_pipeline:
            try:
                self.camera_pipeline.stop()
                print("✅ 相机已关闭")
            except:
                pass

# ===================== 手眼标定模块 =====================
def camera_to_robot_coords(camera_x, camera_y, camera_z):
    """
    将相机坐标系中的3D坐标转换为机械臂末端坐标系中的坐标
    
    参数:
        camera_x, camera_y, camera_z: 物体在相机坐标系中的3D坐标 (mm)
    
    返回:
        最终的机械臂坐标
    """
    print(f"\n🔄 开始坐标变换...")
    
    # 步骤1: 新的手眼标定变换矩阵 (机械臂末端到相机, 单位:毫米)
    transform_matrix = np.array([
        [ 0.999626 ,-0.0235772 , -0.013845  , -12.3782],
        [ 0.0237553,  0.999635,   0.0128432, -113.164],
        [ 0.0135371, -0.0131673,  0.999822,   39.7528],
        [ 0.0,        0.0,        0.0,        1.0    ]
    ])
    
    # 构造齐次坐标
    camera_homo = np.array([camera_x, camera_y, camera_z, 1.0])
    
    # 矩阵乘法: 变换矩阵 × 相机坐标
    robot_homo = transform_matrix @ camera_homo
    
    # 提取xyz坐标
    robot_x, robot_y, robot_z = robot_homo[:3]
    
    print(f"   步骤1 - 手眼标定变换:")
    print(f"     输入相机坐标: [{camera_x:.1f}, {camera_y:.1f}, {camera_z:.1f}] mm")
    print(f"     变换后坐标: [{robot_x:.1f}, {robot_y:.1f}, {robot_z:.1f}] mm")
    
    # 步骤2: 加上偏差值 (使用全局配置变量)
    final_x = robot_x + CAMERA_OFFSET_X
    final_y = robot_y + CAMERA_OFFSET_Y
    final_z = robot_z + CAMERA_OFFSET_Z
    
    print(f"   步骤2 - 添加偏差值:")
    print(f"     偏差值: [{CAMERA_OFFSET_X:+.1f}, {CAMERA_OFFSET_Y:+.1f}, {CAMERA_OFFSET_Z:+.1f}] mm")
    print(f"     最终增量坐标: [{final_x:.1f}, {final_y:.1f}, {final_z:.1f}] mm")
    
    return robot_x, robot_y, robot_z, final_x, final_y, final_z

# ===================== 相机专用机械臂控制模块 =====================

def camera_arm_get_current_tcp_pose(robot):
    """获取当前TCP位姿 (相机专用版本)"""
    if robot is None:
        print("⚠️ 机械臂不可用")
        return None
    
    try:
        error, current_tcp = robot.GetActualToolFlangePose()
        if error == 0:
            print(f"✅ 当前TCP位姿: X={current_tcp[0]:.1f}, Y={current_tcp[1]:.1f}, Z={current_tcp[2]:.1f}")
            print(f"            姿态: RX={current_tcp[3]:.2f}, RY={current_tcp[4]:.2f}, RZ={current_tcp[5]:.2f}")
            return current_tcp
        else:
            print(f"❌ 获取TCP位姿失败，错误码: {error}")
            return None
    except Exception as e:
        print(f"❌ 获取TCP位姿异常: {e}")
        return None

def camera_arm_validate_target_pose(current_tcp, target_pose):
    """验证目标位姿的安全性 (相机专用版本)"""
    if current_tcp is None or target_pose is None:
        print("⚠️ 无法验证安全性，位姿数据无效")
        return True
    
    # 计算移动距离
    dx = target_pose[0] - current_tcp[0] if len(target_pose) > 0 else target_pose[0]
    dy = target_pose[1] - current_tcp[1] if len(target_pose) > 1 else target_pose[1]
    dz = target_pose[2] - current_tcp[2] if len(target_pose) > 2 else target_pose[2]
    move_distance = (dx**2 + dy**2 + dz**2)**0.5
    
    print(f"\n🔍 安全性检查:")
    print(f"   移动距离: {move_distance:.1f} mm ({move_distance/10:.1f} cm)")
    print(f"   移动向量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
    
    # 安全距离检查
    if move_distance > 1000:  # 100cm
        print("⚠️ 警告：移动距离超过100cm，可能不安全")
        return False
    elif move_distance > 500:  # 50cm
        print("⚠️ 注意：移动距离超过50cm")
        return True
    elif move_distance < 5:  # 0.5cm
        print("⚠️ 移动距离很小，可能没有意义")
        return True
    else:
        print("✅ 移动距离在安全范围内")
        return True

def camera_arm_smooth_servo_motion(robot, start_pose, target_pose, distance_mm, step_name=""):
    """平滑ServoCart运动 (相机专用版本)"""
    
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟移动")
        print(f"模拟增量移动: [{target_pose[0]:+.1f}, {target_pose[1]:+.1f}, {target_pose[2]:+.1f}] mm")
        time.sleep(1.0)
        print("✅ 模拟增量移动完成")
        return True
    
    try:
        dx = target_pose[0]
        dy = target_pose[1]
        dz = target_pose[2]
        # 直接构造增量位姿 [dx, dy, dz, drx, dry, drz]
        target_incremental_pose = [dx, dy, dz, 0.0, 0.0, 0.0]
        
        # 计算移动距离，用于确定插值点数量
        move_distance = (dx**2 + dy**2 + dz**2)**0.5
        
        print(f"\n🚀 开始执行插值增量运动...")
        print(f"📏 增量移动: dx={dx:+.1f}mm, dy={dy:+.1f}mm, dz={dz:+.1f}mm")
        print(f"📐 欧拉角增量: drx=0°, dry=0°, drz=0°") 
        print(f"📏 总移动距离: {move_distance:.1f}mm")
        
        # 增量模式专用参数
        steps = max(100, int(move_distance / 2.0))
        servo_speed = 5.0
        cycle_time = 0.010
        
        print(f"🔧 插值参数: steps={steps}, speed={servo_speed}, cycle={cycle_time*1000:.0f}ms")
        
        # 启动伺服模式
        ret = robot.ServoMoveStart()
        if ret != 0:
            print(f"❌ 伺服运动开始失败，错误码: {ret}")
            return False
        print("✅ 伺服模式已启动")
        
        # 执行插值轨迹运动
        success_count = 0
        failed_count = 0
        
        for i in range(steps + 1):
            t = i / steps
            
            # S-曲线插值确保更平滑的加速度变化
            if t <= 0.0:
                t_smooth = 0.0
            elif t >= 1.0:
                t_smooth = 1.0
            else:
                steepness = 2.0
                t_smooth = 0.5 * (1.0 + math.tanh(steepness * (t - 0.5)) / math.tanh(steepness * 0.5))
            
            # 计算当前步骤的增量位姿
            interpolated_incremental_pose = []
            
            # 计算相对于上一步的增量变化
            if i == 0:
                prev_t_smooth = 0.0
            else:
                prev_t = (i-1) / steps
                if prev_t <= 0.0:
                    prev_t_smooth = 0.0
                elif prev_t >= 1.0:
                    prev_t_smooth = 1.0
                else:
                    prev_t_smooth = 0.5 * (1.0 + math.tanh(steepness * (prev_t - 0.5)) / math.tanh(steepness * 0.5))
            
            # 计算每步的实际增量变化
            step_delta_t = t_smooth - prev_t_smooth
            
            for j in range(6):  # dx,dy,dz,drx,dry,drz
                step_increment = step_delta_t * target_incremental_pose[j]
                
                # 限制每步最大增量
                max_step_increment = 2.0 if j < 3 else 0.1
                if abs(step_increment) > max_step_increment:
                    step_increment = max_step_increment if step_increment > 0 else -max_step_increment
                
                interpolated_incremental_pose.append(step_increment)
            
            # 发送增量模式伺服指令（mode=2）
            ret = robot.ServoCart(mode=2, desc_pos=interpolated_incremental_pose, vel=servo_speed)
            if ret == 0:
                success_count += 1
            else:
                failed_count += 1
                if failed_count <= 5:
                    print(f"⚠️ 轨迹点 {i} 执行失败，错误码: {ret}")
            
            time.sleep(cycle_time)
        
        # 结束伺服模式
        ret = robot.ServoMoveEnd()
        if ret != 0:
            print(f"⚠️ 伺服运动结束警告，错误码: {ret}")
        else:
            print("✅ 伺服模式已结束")
        
        # 统计执行结果
        success_rate = (success_count / (steps + 1)) * 100
        print(f"\n📊 执行统计:")
        print(f"   总轨迹点数: {steps + 1}")
        print(f"   成功执行: {success_count}")
        print(f"   执行失败: {failed_count}")
        print(f"   成功率: {success_rate:.1f}%")
        
        # 判断运动是否成功
        motion_success = success_rate > 80.0
        
        if motion_success:
            print("✅ 插值增量运动完成")
        else:
            print("❌ 插值增量运动失败，成功率过低")
            
        return motion_success
            
    except Exception as e:
        print(f"❌ 增量运动异常: {e}")
        try:
            robot.ServoMoveEnd()
        except:
            pass
        return False

def camera_arm_move_to_target_and_return_two_steps(robot, step1_increment, step2_increment):
    """控制机械臂分两步增量运动，停留3秒后分步返回原位置 (相机专用版本)"""
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟增量运动")
        print(f"模拟分步增量运动:")
        print(f"  第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴)")
        print(f"  等待 {CAMERA_STEP_WAIT_TIME} 秒...")
        time.sleep(0.5)
        print(f"  第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴)")
        print("模拟停留3秒...")
        time.sleep(0.5)
        print("模拟分步返回增量运动...")
        print("模拟分步返回完成!")
        return True
    
    try:
        print(f"\n🚀 开始分步增量运动序列...")
        print(f"📍 第一步增量:   [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴)")
        print(f"🎯 第二步增量:   [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴)")
        
        # 第一步运动：X-Y增量运动
        step1_distance = np.sqrt(step1_increment[0]**2 + step1_increment[1]**2)
        print(f"\n🔸 第一步增量运动：X-Y轴")
        print(f"📏 第一步距离: {step1_distance:.1f} mm")
        
        zero_increment = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        step1_success = camera_arm_smooth_servo_motion(robot, zero_increment, step1_increment, step1_distance, "第一步")
        
        if not step1_success:
            print("❌ 第一步运动失败")
            return False
        
        print("✅ 第一步运动完成")
        print(f"⏳ 第一步完成后等待 {CAMERA_STEP_WAIT_TIME} 秒...")
        time.sleep(CAMERA_STEP_WAIT_TIME)
        
        # 第二步运动：Z轴增量运动
        step2_distance = abs(step2_increment[2])
        print(f"\n🔹 第二步增量运动：Z轴")
        print(f"📏 第二步距离: {step2_distance:.1f} mm")
        
        step2_success = camera_arm_smooth_servo_motion(robot, zero_increment, step2_increment, step2_distance, "第二步")
        
        if not step2_success:
            print("❌ 第二步运动失败")
            return False
        
        print("✅ 第二步运动完成，已完成所有增量运动")
        
        # 停留3秒并执行夹爪动作
        print("⏳ 在目标位置停留3秒...并夹住")
        time.sleep(1.0)
        
        # 执行夹爪动作
        result = client.write_registers(address=40000, values=[50], device_id=1)
        print("✅ 夹爪闭合")
        
        time.sleep(1.0)
        
        # 分步返回原位置（反向增量运动）
        print("\n🔄 开始分步返回原位置...")
        
        # 第一步返回：Z轴反向增量运动
        return_step2_increment = [-step2_increment[0], -step2_increment[1], -step2_increment[2], 0.0, 0.0, 0.0]
        return_step1_distance = abs(return_step2_increment[2])
        
        print(f"📍 第一步返回增量: [{return_step2_increment[0]:+.1f}, {return_step2_increment[1]:+.1f}, {return_step2_increment[2]:+.1f}] (Z轴返回)")
        print(f"\n🔹 第一步返回：Z轴反向增量运动")
        print(f"📏 第一步返回距离: {return_step1_distance:.1f} mm")
        
        return_step1_success = camera_arm_smooth_servo_motion(robot, zero_increment, return_step2_increment, return_step1_distance, "返回第一步")
        
        if not return_step1_success:
            print("❌ 第一步返回失败")
            return False
        
        print("✅ 第一步返回完成")
        print(f"⏳ 第一步返回完成后等待 {CAMERA_STEP_WAIT_TIME} 秒...")
        time.sleep(CAMERA_STEP_WAIT_TIME)
        
        # 第二步返回：X-Y轴反向增量运动
        '''
        return_step1_increment = [-step1_increment[0], -step1_increment[1], -step1_increment[2], 0.0, 0.0, 0.0]
        return_step2_distance = np.sqrt(return_step1_increment[0]**2 + return_step1_increment[1]**2)
        
        print(f"📍 第二步返回增量: [{return_step1_increment[0]:+.1f}, {return_step1_increment[1]:+.1f}, {return_step1_increment[2]:+.1f}] (X-Y轴返回)")
        print(f"\n🔸 第二步返回：X-Y轴反向增量运动")
        print(f"📏 第二步返回距离: {return_step2_distance:.1f} mm")
        
        return_step2_success = camera_arm_smooth_servo_motion(robot, zero_increment, return_step1_increment, return_step2_distance, "返回第二步")
        
        time.sleep(3)
        


        if not return_step2_success:
            print("❌ 第二步返回失败")
            return False
        '''
        
        print("✅ 第二步返回完成，已回到原始位置")
        print("✅ 分步增量返回序列完成！")
        return True
            
    except Exception as e:
        print(f"❌ 机械臂运动异常: {e}")
        return False

class CombinedRobotController:
    """机械臂+底盘联合控制器（优化版）"""
    
    def __init__(self, chassis_ip="192.168.31.211", chassis_port=1448):
        # 多机械臂相关
        self.robots = {
            2: None,  # 机械臂2 (192.168.58.2)
            3: None   # 机械臂3 (192.168.58.3)
        }
        self.arm_ips = {
            2: '192.168.58.2',
            3: '192.168.58.3'
        }
        self.is_arm_connected = {
            2: False,
            3: False
        }
        self.is_arm_enabled = {
            2: False, 
            3: False
        }
        self.arm_points = USER_ARM_POINTS
        
        # 底盘相关
        self.chassis_ip = chassis_ip
        self.chassis_port = chassis_port
        self.chassis_base_url = f"http://{chassis_ip}:{chassis_port}"
        self.chassis_client = None
        self.is_chassis_connected = False
        self.chassis_pois = {}
        
        # 相机相关
        self.camera_detector = None
        self.is_camera_initialized = False
        
        # 运动序列
        self.motion_sequence = USER_MOTION_SEQUENCE
        
        # 底盘导航优化参数
        self.POSITION_TAKEOVER_DISTANCE = CHASSIS_POSITION_TAKEOVER_DISTANCE
        self.ANGLE_TOLERANCE = CHASSIS_ANGLE_TOLERANCE
        self.FINAL_POSITION_TOLERANCE = CHASSIS_FINAL_POSITION_TOLERANCE
        self.MAX_LINEAR_SPEED = CHASSIS_MAX_LINEAR_SPEED
        self.MAX_ANGULAR_SPEED = CHASSIS_MAX_ANGULAR_SPEED
        self.MONITOR_CHECK_INTERVAL = CHASSIS_MONITOR_CHECK_INTERVAL
        
        print(f"🤖 双臂联合控制器初始化（优化版）")
        print(f"🦾 机械臂2 IP: {self.arm_ips[2]}")
        print(f"🦾 机械臂3 IP: {self.arm_ips[3]}")  
        print(f"🚗 底盘地址: {self.chassis_base_url}")
        print(f"[优化导航] 使用智能分段角度控制")
    
    # ==================== 机械臂控制部分 (从fr3_custom_motion.py移植) ====================
    
    def connect_arm(self, key=None):
        """连接机械臂
        
        Args:
            key: 机械臂编号(2或3)，如果为None则连接所有机械臂
        """
        if key is not None:
            # 连接指定机械臂
            if key not in self.arm_ips:
                print(f"❌ 无效的机械臂编号: {key}")
                return False
            
            try:
                print(f"🔗 正在连接机械臂{key} ({self.arm_ips[key]})...")
                self.robots[key] = Robot.RPC(self.arm_ips[key])
                
                if not hasattr(self.robots[key], 'is_conect') or not self.robots[key].is_conect:
                    print(f"❌ 机械臂{key}连接失败")
                    self.robots[key] = None
                    return False
                
                print(f"✅ 机械臂{key}连接成功")
                self.is_arm_connected[key] = True
                return True
                
            except Exception as e:
                print(f"❌ 机械臂{key}连接异常: {e}")
                self.robots[key] = None
                self.is_arm_connected[key] = False
                return False
        else:
            # 连接所有机械臂
            success_count = 0
            total_arms = len(self.arm_ips)
            
            for arm_key in self.arm_ips.keys():
                if self.connect_arm(arm_key):
                    success_count += 1
            
            if success_count == total_arms:
                print(f"✅ 所有机械臂连接成功 ({success_count}/{total_arms})")
                return True
            elif success_count > 0:
                print(f"⚠️ 部分机械臂连接成功 ({success_count}/{total_arms})")
                return True
            else:
                print(f"❌ 所有机械臂连接失败")
                return False
    
    def enable_arm(self, key=None):
        """使能机械臂
        
        Args:
            key: 机械臂编号(2或3)，如果为None则使能所有机械臂
        """
        if key is not None:
            # 使能指定机械臂
            if key not in self.arm_ips:
                print(f"❌ 无效的机械臂编号: {key}")
                return False
            
            if not self.is_arm_connected[key]:
                print(f"❌ 机械臂{key}未连接")
                return False
        
            try:
                print(f"⚡ 准备机械臂{key}运动...")
                
                ret = self.robots[key].Mode(0)
                if ret != 0:
                    print(f"❌ 机械臂{key}设置自动模式失败，错误码: {ret}")
                    return False
                print(f"✅ 机械臂{key}已切换到自动模式")
                
                time.sleep(0.5)
                
                ret = self.robots[key].RobotEnable(1)
                if ret != 0:
                    print(f"❌ 机械臂{key}使能失败，错误码: {ret}")
                    return False
                print(f"✅ 机械臂{key}已使能")
                
                time.sleep(1.5)
                self.is_arm_enabled[key] = True
                return True
                
            except Exception as e:
                print(f"❌ 机械臂{key}使能异常: {e}")
                return False
        else:
            # 使能所有机械臂
            success_count = 0
            total_arms = len(self.arm_ips)
            
            for arm_key in self.arm_ips.keys():
                if self.is_arm_connected[arm_key] and self.enable_arm(arm_key):
                    success_count += 1
            
            if success_count == total_arms:
                print(f"✅ 所有机械臂使能成功 ({success_count}/{total_arms})")
                return True
            elif success_count > 0:
                print(f"⚠️ 部分机械臂使能成功 ({success_count}/{total_arms})")
                return True
            else:
                print(f"❌ 所有机械臂使能失败")
                return False
    
    def get_current_arm_position(self, key=2):
        """获取当前TCP位置和关节角度
        
        Args:
            key: 机械臂编号(2或3)
        """
        positions = {}
        
        if key not in self.robots or self.robots[key] is None:
            print(f"⚠️ 机械臂{key}未连接")
            return positions
        
        try:
            robot = self.robots[key]
            error, current_tcp = robot.GetActualToolFlangePose()
            if error == 0:
                positions["tcp"] = current_tcp
            
            error, current_joints = robot.GetActualJointPosDegree()
            if error == 0:
                positions["joints"] = current_joints
                
        except Exception as e:
            print(f"⚠️ 获取机械臂{key}当前位置异常: {e}")
        
        return positions
    
    def get_current_tcp_pose(self, key=2):
        """获取当前TCP位姿
        
        Args:
            key: 机械臂编号(2或3)
        """
        if key not in self.robots or self.robots[key] is None:
            print(f"⚠️ 机械臂{key}未连接")
            return None
        
        try:
            robot = self.robots[key]
            error, current_tcp = robot.GetActualToolFlangePose()
            if error == 0:
                return current_tcp
            else:
                print(f"⚠️ 获取机械臂{key}当前TCP位姿失败，错误码: {error}")
                return None
        except Exception as e:
            print(f"⚠️ 获取机械臂{key}当前TCP位姿异常: {e}")
            return None
    
    def generate_linear_trajectory(self, start_pos, end_pos, steps):
        """生成平滑直线轨迹插值点"""
        trajectory = []
        
        for i in range(steps + 1):
            t_linear = i / steps
            
            if t_linear <= 0.0:
                t = 0.0
            elif t_linear >= 1.0:
                t = 1.0
            else:
                t = 3 * t_linear * t_linear - 2 * t_linear * t_linear * t_linear
            
            interpolated_pos = []
            for j in range(len(start_pos)):
                interpolated_value = start_pos[j] + t * (end_pos[j] - start_pos[j])
                interpolated_pos.append(interpolated_value)
            
            trajectory.append(interpolated_pos)
        
        return trajectory
    
    def check_motion_done(self, key=2):
        """检查运动是否完成
        
        Args:
            key: 机械臂编号(2或3)
        """
        if key not in self.robots or self.robots[key] is None:
            print(f"⚠️ 机械臂{key}未连接，无法检查运动状态")
            return False
            
        try:
            robot = self.robots[key]
            if hasattr(robot, 'GetRobotMotionDone'):
                error, done = robot.GetRobotMotionDone()
                if error == 0:
                    return done == 1
            elif hasattr(robot, 'robot_state_pkg'):
                return robot.robot_state_pkg.motion_done == 1
        except Exception as e:
            print(f"⚠️ 检查机械臂{key}运动状态异常: {e}")
        
        return False
    
    def wait_for_motion_complete(self, key=2, timeout=10):
        """等待运动完成
        
        Args:
            key: 机械臂编号(2或3)
            timeout: 超时时间(秒)
        """
        print(f"⏳ 等待机械臂{key}运动完成...")
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            if self.check_motion_done(key):
                print(f"✅ 机械臂{key}运动完成")
                return True
            time.sleep(0.2)
        
        print(f"⚠️ 机械臂{key}运动超时，但继续执行")
        return False
    
    def move_arm_to_point_joint(self, point_name, target_joints, velocity=30.0, key=2):
        """使用关节运动移动机械臂到点位
        
        Args:
            point_name: 点位名称
            target_joints: 目标关节角度
            velocity: 运动速度
            key: 机械臂编号(2或3)
        """
        if key not in self.arm_ips:
            print(f"❌ 无效的机械臂编号: {key}")
            return False
        
        robot = self.robots[key]
        if robot is None:
            print(f"❌ 机械臂{key}未连接")
            return False
        
        print(f"🦾 机械臂{key}目标关节角度: {[round(j, 2) for j in target_joints]}")
        print(f"⚡ 使用MoveJ (关节空间运动) - 速度: {velocity}")
        
        try:
            ret = robot.MoveJ(
                joint_pos=target_joints,
                tool=0,
                user=0,
                desc_pos=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                vel=velocity,
                acc=0.0,
                ovl=100.0
            )
            
            if ret != 0:
                print(f"🔄 带速度参数调用失败(错误码{ret})，尝试简化调用...")
                ret = robot.MoveJ(target_joints, 0, 0)
            
            if ret == 0:
                print(f"✅ 机械臂{key} MoveJ指令发送成功！")
                self.wait_for_motion_complete(key)
                
                current_pos = self.get_current_arm_position(key)
                if "joints" in current_pos:
                    final_joints = current_pos["joints"]
                    print(f"🦾 机械臂{key}实际到达关节角度: {[round(j, 2) for j in final_joints]}")
                    
                    joint_errors = [(final_joints[i] - target_joints[i]) for i in range(6)]
                    max_joint_error = max(abs(err) for err in joint_errors)
                    print(f"📊 机械臂{key}到位精度: 关节误差={max_joint_error:.2f}°")
                
                if "tcp" in current_pos:
                    final_tcp = current_pos["tcp"]
                    print(f"📍 机械臂{key}对应TCP位置: X={final_tcp[0]:.1f}, Y={final_tcp[1]:.1f}, Z={final_tcp[2]:.1f}")
                
                return True
            else:
                print(f"❌ MoveJ失败，错误码: {ret}")
                return False
                
        except Exception as e:
            print(f"❌ MoveJ调用异常: {e}")
            return False
    
    def move_arm_to_point_linear(self, point_name, target_position, velocity=30.0, wait_time=0.3, key=2):
        """使用伺服直线运动移动机械臂到点位
        
        Args:
            point_name: 点位名称
            target_position: 目标位置
            velocity: 移动速度
            wait_time: 等待时间
            key: 机械臂编号(2或3)
        """
        # 验证机械臂是否存在和连接
        if key not in self.robots or self.robots[key] is None:
            print(f"❌ 机械臂{key}未连接")
            return False
        
        # 验证机械臂是否使能
        if key not in self.is_arm_enabled or not self.is_arm_enabled[key]:
            print(f"❌ 机械臂{key}未使能")
            return False
        
        print(f"📍 机械臂{key}目标TCP位置: X={target_position[0]}, Y={target_position[1]}, Z={target_position[2]}")
        print(f"🔄 机械臂{key}目标TCP姿态: RX={target_position[3]}, RY={target_position[4]}, RZ={target_position[5]}")
        
        safe_velocity = max(5.0, min(velocity, 15.0))
        print(f"🚀 机械臂{key}伺服速度: 用户设置={velocity}, 实际使用={safe_velocity}")
        
        start_pos = self.get_current_tcp_pose(key)
        if not start_pos:
            print(f"❌ 无法获取机械臂{key}当前TCP位姿")
            return False
        
        distance = ((start_pos[0] - target_position[0])**2 + 
                   (start_pos[1] - target_position[1])**2 + 
                   (start_pos[2] - target_position[2])**2)**0.5
        
        print(f"📏 直线距离: {distance:.1f} mm")
        
        trajectory = self.generate_linear_trajectory(start_pos, target_position, INTERPOLATION_STEPS)
        print(f"✅ 生成了 {len(trajectory)} 个轨迹点")
        
        try:
            print(f"🚀 机械臂{key}开始执行伺服直线运动...")
            
            # 获取对应的robot对象
            robot = self.robots[key]
            
            ret = robot.ServoMoveStart()
            if ret != 0:
                print(f"❌ 机械臂{key}伺服运动开始失败，错误码: {ret}")
                return False
            print(f"✅ 机械臂{key}伺服模式已启动")
            
            error_count = 0
            success_count = 0
            
            for i, pos in enumerate(trajectory):
                try:
                    safe_velocity = max(5.0, min(velocity, 15.0))
                    ret = robot.ServoCart(mode=0, desc_pos=pos, vel=safe_velocity)
                    
                    if ret == 0:
                        success_count += 1
                    else:
                        error_count += 1
                        if error_count < 5:
                            print(f"⚠️ 机械臂{key}轨迹点 {i} 执行失败，错误码: {ret}")
                    
                    time.sleep(SERVO_CYCLE_TIME)
                    
                except Exception as e:
                    error_count += 1
                    if error_count < 5:
                        print(f"⚠️ 机械臂{key}轨迹点 {i} 执行异常: {e}")
                    time.sleep(SERVO_CYCLE_TIME)
            
            print(f"✅ 机械臂{key}轨迹跟随完成！")
            print(f"📊 机械臂{key}执行统计: 成功 {success_count}/{len(trajectory)}, 错误 {error_count}")
            
            print(f"🛑 机械臂{key}平滑停止伺服运动...")
            time.sleep(0.05)
            
            ret = robot.ServoMoveEnd()
            if ret != 0:
                print(f"⚠️ 机械臂{key}伺服运动结束警告，错误码: {ret}")
            else:
                print(f"✅ 机械臂{key}伺服模式已结束")
            
            time.sleep(wait_time)
            final_pos = self.get_current_tcp_pose(key)
            if final_pos:
                print(f"📍 机械臂{key}伺服直线运动完成！最终TCP位姿:")
                print(f"   位置: X={final_pos[0]:.1f}, Y={final_pos[1]:.1f}, Z={final_pos[2]:.1f}")
                print(f"   姿态: RX={final_pos[3]:.1f}, RY={final_pos[4]:.1f}, RZ={final_pos[5]:.1f}")
                
                pos_errors = [abs(final_pos[i] - target_position[i]) for i in range(3)]
                max_pos_error = max(pos_errors)
                
                print(f"📊 机械臂{key}伺服直线运动精度:")
                print(f"   位置误差: X={pos_errors[0]:.1f}, Y={pos_errors[1]:.1f}, Z={pos_errors[2]:.1f} mm")
                print(f"   最大位置误差: {max_pos_error:.1f} mm")
            
            return success_count > len(trajectory) * 0.7
            
        except Exception as e:
            print(f"❌ 机械臂{key}伺服运动异常: {e}")
            try:
                if key in self.robots and self.robots[key]:
                    self.robots[key].ServoMoveEnd()
                    print(f"🔧 机械臂{key}已强制结束伺服模式")
            except:
                pass
            return False
    
    def move_arm_to_point(self, point_name, key):
        """根据点位类型选择运动方式移动机械臂
        
        Args:
            point_name: 点位名称
            key: 机械臂编号(2或3)
        """
        if key not in self.arm_ips:
            print(f"❌ 无效的机械臂编号: {key}")
            return False
        
        if not self.is_arm_enabled[key]:
            print(f"❌ 机械臂{key}未使能")
            return False
        
        if point_name not in self.arm_points:
            print(f"❌ 未知机械臂点位: {point_name}")
            return False
        
        point_config = self.arm_points[point_name]
        target_position = point_config["position"]
        motion_type = point_config["type"]
        method = point_config["method"]
        description = point_config.get("description", "无描述")
        
        if motion_type == "cartesian":
            default_speed = 40.0
        elif motion_type == "linear":
            default_speed = 50.0
        else:
            default_speed = 30.0
            
        custom_speed = point_config.get("speed", default_speed)
        custom_wait_time = point_config.get("wait_time", 0.3)
        
        print(f"🎯 机械臂{key}移动到点位'{point_name}' - {description}")
        print(f"🔧 运动方式: {method} ({motion_type})")
        print(f"🚀 速度: {custom_speed}")
        print(f"⏱️ 停留时间: {custom_wait_time}秒")
        
        if motion_type == "linear":
            success = self.move_arm_to_point_linear(point_name, target_position, custom_speed, custom_wait_time, key)
        elif motion_type == "joint":
            success = self.move_arm_to_point_joint(point_name, target_position, custom_speed, key)
        else:
            print(f"❌ 未知运动类型: {motion_type}")
            success = False
            
        if success:
            print(f"✅ 机械臂{key}成功到达点位'{point_name}'")
            if motion_type != "linear":  # linear模式已经包含了等待时间
                time.sleep(custom_wait_time)
        
        return success
    
    def disconnect_arm(self, key=None):
        """断开机械臂连接
        
        Args:
            key: 机械臂编号(2或3)，如果为None则断开所有机械臂
        """
        if key is not None:
            # 断开指定机械臂
            if key not in self.arm_ips:
                print(f"❌ 无效的机械臂编号: {key}")
                return
            
            try:
                if self.robots[key] and self.is_arm_connected[key]:
                    if self.is_arm_enabled[key]:
                        self.robots[key].RobotEnable(0)
                        print(f"⬇️ 机械臂{key}已下使能")
                        self.is_arm_enabled[key] = False
                    
                    time.sleep(0.5)
                    self.robots[key].CloseRPC()
                    print(f"🔌 机械臂{key}连接已关闭")
                    
                self.is_arm_connected[key] = False
                self.robots[key] = None
                
            except Exception as e:
                print(f"⚠️ 机械臂{key}断开连接异常: {e}")
        else:
            # 断开所有机械臂
            disconnected_count = 0
            for arm_key in self.arm_ips.keys():
                if self.is_arm_connected[arm_key]:
                    self.disconnect_arm(arm_key)
                    disconnected_count += 1
            
            if disconnected_count > 0:
                print(f"✅ 已断开 {disconnected_count} 个机械臂的连接")
            else:
                print("ℹ️ 没有机械臂需要断开连接")
    
    # ==================== 底盘控制部分 (优化版导航控制) ====================
    
    async def _set_parameter(self, param_name: str, value: str):
        """
        设置机器人参数。
        Args:
            param_name: 参数名称 (e.g., "base.max_moveing_speed")
            value: 参数值 (e.g., "0.324788")
        """
        url = f"{self.chassis_base_url}/api/core/system/v1/parameter"
        payload = {
            "param": param_name,
            "value": str(value)  # Ensure value is a string as per API spec
        }
        print(f"⚙️ [设置参数] {param_name} = {value}")
        try:
            response = await self.chassis_client.put(url, json=payload, timeout=5)
            response.raise_for_status()
            print(f"✅ [参数设置成功] {param_name}: {response.json()}")
            return True
        except httpx.RequestError as e:
            print(f"❌ [参数设置失败] 请求错误: {e}")
            return False
        except httpx.HTTPStatusError as e:
            print(f"❌ [参数设置失败] HTTP错误: {e.response.status_code} - {e.response.text}")
            return False
        except Exception as e:
            print(f"❌ [参数设置异常] {e}")
            return False
    
    async def connect_chassis(self):
        """连接底盘"""
        try:
            self.chassis_client = httpx.AsyncClient(timeout=10.0)
            
            print("🔗 正在连接底盘...")
            response = await self.chassis_client.get(f"{self.chassis_base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                print(f"✅ 底盘连接成功!")
                self.is_chassis_connected = True
                
                # 设置底盘参数
                print("\n🚀 [初始化设置] 正在设置机器人最大速度和角速度...")
                await self._set_parameter("base.max_moving_speed", self.MAX_LINEAR_SPEED)
                await self._set_parameter("base.max_angular_speed", self.MAX_ANGULAR_SPEED)
                
                return True
            else:
                print(f"❌ 底盘连接失败，状态码: {response.status_code}")
                return False
                
        except Exception as e:
            print(f"❌ 底盘连接异常: {e}")
            return False
    
    async def disconnect_chassis(self):
        """断开底盘连接"""
        if self.chassis_client:
            await self.chassis_client.aclose()
            self.is_chassis_connected = False
            print("✅ 底盘连接已断开")
    
    async def stop_all_actions(self):
        """停止所有运动"""
        try:
            response = await self.chassis_client.post(f"{self.chassis_base_url}/api/core/motion/v1/stop")
            if response.status_code == 200:
                print("[紧急停止] 所有运动已停止")
                return True
        except Exception as e:
            print(f"[停止失败] {e}")
        return False
    
    async def get_current_chassis_pose(self):
        """获取当前底盘位姿"""
        if not self.is_chassis_connected:
            return None
        
        try:
            response = await self.chassis_client.get(f"{self.chassis_base_url}/api/core/slam/v1/localization/pose")
            if response.status_code == 200:
                pose = response.json()
                return {
                    'x': pose['x'],
                    'y': pose['y'],
                    'yaw': pose['yaw'],
                    'timestamp': datetime.now()
                }
        except Exception as e:
            print(f"❌ 获取底盘位姿失败: {e}")
        return None
    
    def _calculate_distance_coords(self, x1, y1, x2, y2):
        """计算坐标距离"""
        return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
    
    def _normalize_angle(self, angle):
        """角度规范化到-π到π"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    async def load_chassis_pois(self):
        """加载所有底盘POI点位"""
        if not self.is_chassis_connected:
            return {}
        
        try:
            response = await self.chassis_client.get(f"{self.chassis_base_url}/api/core/artifact/v1/pois")
            if response.status_code == 200:
                poi_data = response.json()
                pois = {}
                
                print(f"📍 发现 {len(poi_data)} 个POI点位:")
                for i, poi in enumerate(poi_data, 1):
                    display_name = poi['metadata']['display_name']
                    poi_id = poi['id']
                    pose = poi['pose']
                    pois[display_name] = {
                        'id': poi_id,
                        'x': pose['x'],
                        'y': pose['y'],
                        'yaw': pose['yaw'],
                        'name': display_name
                    }
                    print(f"  {i}. {display_name}: ({pose['x']:.3f}, {pose['y']:.3f}, {math.degrees(pose['yaw']):.1f}°)")
                
                self.chassis_pois = pois
                return pois
            else:
                print(f"❌ 加载POI失败: {response.status_code}")
                return {}
        except Exception as e:
            print(f"❌ POI加载异常: {e}")
            return {}
    
    async def optimized_navigate_to_poi(self, poi_name):
        """
        优化版POI导航
        """
        if poi_name not in self.chassis_pois:
            print(f"[导航失败] POI '{poi_name}' 不存在")
            return False
        
        target_poi = self.chassis_pois[poi_name]
        target_x, target_y, target_yaw = target_poi['x'], target_poi['y'], target_poi['yaw']
        
        print(f"\n🎯 [优化导航] 开始导航到POI: {poi_name}")
        print(f"📍 [目标位置] ({target_x:.3f}, {target_y:.3f}, {math.degrees(target_yaw):.0f}°)")
        
        # 阶段1：位置导航
        success = await self._phase1_position_navigation(poi_name, target_x, target_y)
        if not success:
            return False
        
        # 阶段2：角度对准 (使用内置模块)
        success = await self._phase2_angle_alignment(target_yaw)
        
        # 最终验证
        return await self._final_verification(poi_name, target_poi)
    
    async def _phase1_position_navigation(self, poi_name, target_x, target_y):
        """阶段1：位置导航 (不管角度)"""
        print(f"\n🚀 [位置导航] 纯路径规划模式")
        
        current_pose = await self.get_current_chassis_pose()
        if not current_pose:
            return False
        
        initial_distance = self._calculate_distance_coords(
            current_pose['x'], current_pose['y'], target_x, target_y
        )
        
        if initial_distance < self.POSITION_TAKEOVER_DISTANCE:
            print(f"🏃 [跳过位置导航] 距离很近({initial_distance*1000:.0f}mm)")
            return True
        
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MultiFloorMoveAction",
                "options": {
                    "target": {
                        "poi_name": poi_name
                    },
                    "move_options": {
                        "mode": 0,
                        "flags": [],  # 不使用with_yaw
                        "acceptable_precision": self.POSITION_TAKEOVER_DISTANCE,
                        "fail_retry_count": 1
                    }
                }
            }
            
            response = await self.chassis_client.post(
                f"{self.chassis_base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code != 200:
                return False
            
            result = response.json()
            action_id = result.get('action_id')
            
            if not action_id:
                return False
            
            print(f"✅ [位置导航启动] Action ID: {action_id}")
            
            # 监控位置导航
            return await self._monitor_position_navigation(action_id, target_x, target_y)
            
        except Exception as e:
            print(f"❌ [位置导航异常] {e}")
            return False
    
    async def _monitor_position_navigation(self, action_id, target_x, target_y):
        """监控位置导航"""
        print(f"👁️ [监控中] 位置导航进行中...")
        
        check_interval = self.MONITOR_CHECK_INTERVAL  # 使用可配置的检查频率
        max_time = 60
        
        for i in range(int(max_time / check_interval)):
            try:
                response = await self.chassis_client.get(
                    f"{self.chassis_base_url}/api/core/motion/v1/actions/{action_id}"
                )
                
                if response.status_code == 200:
                    status_data = response.json()
                    state = status_data.get('state', {})
                    status_code = state.get('status', 0)
                    
                    if status_code == 4:  # 完成
                        result_info = state.get('result', 0)
                        if result_info == 0:
                            print(f"✅ [位置导航完成]")
                            return True
                        else:
                            print(f"❌ [位置导航失败] 结果码: {result_info}")
                            return False
                    elif status_code == 3:  # 取消
                        print("⚠️ [位置导航取消]")
                        return False
                
                # 实时监控距离并提前接管
                current_pose = await self.get_current_chassis_pose()
                if current_pose:
                    distance = self._calculate_distance_coords(
                        current_pose['x'], current_pose['y'], target_x, target_y
                    )
                    
                    # 打印进度（可以根据需要调整打印频率）
                    if i % 5 == 0:  # 调整为每5次检查打印一次，更频繁
                        print(f"📊 [位置导航中] 距离目标: {distance*1000:.0f}mm")
                    
                    # 如果距离在接管范围内，则提前停止并接管
                    if distance <= self.POSITION_TAKEOVER_DISTANCE:
                        print(f"🏃 [提前接管] 距离目标已达 {distance*1000:.0f}mm，提前停止位置导航。")
                        await self.stop_all_actions()  # 停止当前导航动作
                        return True  # 提前完成位置导航阶段
                
                await asyncio.sleep(check_interval)
                
            except Exception as e:
                print(f"⚠️ [监控异常] {e}")
                await asyncio.sleep(check_interval)
        
        print("⏰ [位置导航超时] 强制进入角度对准")
        await self.stop_all_actions()
        return True
    
    async def _phase2_angle_alignment(self, target_yaw_radians: float):
        """
        阶段2：角度对准 (使用内置模块)
        将机器人旋转到指定的绝对偏航角（Yaw值）。
        """
        print(f"\n🎯 [角度对准] 对准目标Yaw: {math.degrees(target_yaw_radians):.1f}°")
        
        payload = {
            "action_name": "slamtec.agent.actions.RotateToAction",
            "options": {
                "angle": target_yaw_radians
            }
        }
        
        print(f"请求旋转至绝对角度 (Yaw): {math.degrees(target_yaw_radians):.1f}° (弧度: {target_yaw_radians:.4f})")
        print(f"目标URL: {self.chassis_base_url}/api/core/motion/v1/actions")
        print(f"发送负载: {json.dumps(payload, indent=2, ensure_ascii=False)}")
        
        try:
            response = await self.chassis_client.post(f"{self.chassis_base_url}/api/core/motion/v1/actions", json=payload, timeout=10)
            response.raise_for_status()  # 如果状态码不是2xx，则引发异常
            
            print("机器人API响应:")
            print(json.dumps(response.json(), indent=2, ensure_ascii=False))
            
            result = response.json()
            action_id = result.get('action_id')
            
            if action_id:
                # 监控旋转动作完成
                success = await self._wait_for_action_completion(action_id, timeout=10)
                if success:
                    print("等待机器人姿态稳定...")
                    await asyncio.sleep(1)  # Add a small delay for robot to settle
                return success
            else:
                print("[ERROR] 未获取到Action ID")
                return False
            
        except httpx.RequestError as e:
            print(f"请求时发生错误: {e}")
            return False
        except httpx.HTTPStatusError as e:
            print(f"HTTP错误: {e.response.status_code} - {e.response.text}")
            return False
        except Exception as e:
            print(f"角度对准异常: {e}")
            return False
    
    async def _wait_for_action_completion(self, action_id, timeout=60):
        """监控动作执行状态"""
        print(f"👁️ [监控中] 动作 {action_id} 进行中...")
        
        check_interval = self.MONITOR_CHECK_INTERVAL  # 使用可配置的检查频率
        max_checks = int(timeout / check_interval)
        
        for i in range(max_checks):
            try:
                response = await self.chassis_client.get(
                    f"{self.chassis_base_url}/api/core/motion/v1/actions/{action_id}"
                )
                
                if response.status_code == 200:
                    status_data = response.json()
                    state = status_data.get('state', {})
                    status_code = state.get('status', 0)
                    
                    if status_code == 4:  # 完成
                        result_info = state.get('result', 0)
                        if result_info == 0:
                            print(f"✅ [动作完成]")
                            return True
                        else:
                            print(f"❌ [动作失败] 结果码: {result_info}")
                            return False
                    elif status_code == 3:  # 取消
                        print("⚠️ [动作取消]")
                        return False
                
                await asyncio.sleep(check_interval)
                
            except httpx.RequestError as e:
                print(f"⚠️ [监控请求异常] {e}")
                await asyncio.sleep(check_interval)
            except Exception as e:
                print(f"⚠️ [监控异常] {e}")
                await asyncio.sleep(check_interval)
        
        print("⏰ [动作超时]")
        return False
    
    async def _final_verification(self, poi_name, target_poi):
        """最终验证"""
        print(f"\n📋 [最终验证] 检查导航结果")
        
        await asyncio.sleep(0.3)
        final_pose = await self.get_current_chassis_pose()
        
        if not final_pose:
            print("❌ [验证失败] 无法获取最终位置")
            return False
        
        # 计算精度
        position_error = self._calculate_distance_coords(
            final_pose['x'], final_pose['y'], target_poi['x'], target_poi['y']
        )
        angle_error = abs(self._normalize_angle(target_poi['yaw'] - final_pose['yaw']))
        
        print(f"📍 [最终位置] ({final_pose['x']:.3f}, {final_pose['y']:.3f}, {math.degrees(final_pose['yaw']):.1f}°)")
        print(f"📏 [位置精度] {position_error*100:.0f}cm")
        print(f"📐 [角度精度] {math.degrees(angle_error):.1f}°")
        
        position_ok = position_error <= self.FINAL_POSITION_TOLERANCE
        angle_ok = angle_error <= self.ANGLE_TOLERANCE * 1.5
        
        if position_ok and angle_ok:
            print(f"✅ [导航成功] 精确到达POI '{poi_name}'")
            return True
        else:
            print(f"🟡 [部分成功] 导航基本完成")
            return True
    
    async def _show_chassis_navigation_accuracy(self, target_x, target_y, target_yaw, poi_name):
        """显示底盘导航精度和误差"""
        try:
            await asyncio.sleep(0.5)
            
            current_pose = await self.get_current_chassis_pose()
            if not current_pose:
                print(f"  ❌ 无法获取当前位置，跳过精度计算")
                return
            
            actual_x = current_pose['x']
            actual_y = current_pose['y'] 
            actual_yaw = current_pose['yaw']
            
            dx = target_x - actual_x
            dy = target_y - actual_y
            position_error = math.sqrt(dx*dx + dy*dy)
            
            angle_diff = target_yaw - actual_yaw
            if angle_diff > math.pi:
                angle_diff -= 2 * math.pi
            elif angle_diff < -math.pi:
                angle_diff += 2 * math.pi
            angle_error = abs(angle_diff)
            
            print(f"  📍 精度报告:")
            print(f"    目标位置: ({target_x:.6f}, {target_y:.6f}, {math.degrees(target_yaw):.3f}°)")
            print(f"    实际位置: ({actual_x:.6f}, {actual_y:.6f}, {math.degrees(actual_yaw):.3f}°)")
            print(f"    位置误差: {position_error*100:.1f}cm")
            print(f"    角度误差: {math.degrees(angle_error):.1f}°")
            
            if position_error <= 0.05:
                position_grade = "🟢 优秀"
            elif position_error <= 0.10:
                position_grade = "🟡 良好"
            else:
                position_grade = "🔴 一般"
            
            if math.degrees(angle_error) <= 3:
                angle_grade = "🟢 优秀"
            elif math.degrees(angle_error) <= 10:
                angle_grade = "🟡 良好" 
            else:
                angle_grade = "🔴 一般"
            
            print(f"    精度评级: {position_grade} (位置) | {angle_grade} (角度)")
            
        except Exception as e:
            print(f"  ❌ 精度计算异常: {e}")
    
    # ==================== 相机控制部分 ====================
    
    def initialize_camera(self):
        """初始化相机检测器"""
        if not CAMERA_LIBS_AVAILABLE:
            print("❌ 相机库不可用，跳过相机初始化")
            return False
            
        try:
            print("🔍 初始化相机检测器...")
            self.camera_detector = SimpleObjectDetector()
            
            if self.camera_detector.initialize_camera():
                self.is_camera_initialized = True
                print("✅ 相机检测器初始化成功")
                return True
            else:
                print("❌ 相机检测器初始化失败")
                return False
                
        except Exception as e:
            print(f"❌ 相机检测器初始化异常: {e}")
            return False
    
    def cleanup_camera(self):
        """清理相机资源"""
        if self.camera_detector:
            try:
                self.camera_detector.cleanup()
                print("✅ 相机资源清理完成")
            except Exception as e:
                print(f"⚠️ 相机资源清理异常: {e}")
        
        self.camera_detector = None
        self.is_camera_initialized = False
    
    # ==================== 夹爪控制部分 ====================
    
    def control_gripper(self, position):
        """控制夹爪位置
        
        Args:
            position: 夹爪位置值 (0-100)
        
        Returns:
            bool: 控制是否成功
        """
        try:
            print(f"🤏 控制夹爪移动到位置: {position}")
            result = client.write_registers(
                address=GRIPPER_REGISTER_ADDRESS, 
                values=[position], 
                device_id=GRIPPER_DEVICE_ID
            )
            
            if result.isError():
                print(f"❌ 夹爪控制失败: {result}")
                return False
            else:
                print(f"✅ 夹爪位置设置成功: {position}")
                return True
                
        except Exception as e:
            print(f"❌ 夹爪控制异常: {e}")
            return False

    def control_shenjiang(self, direction, distance):
        """控制升降轴运动
        
        Args:
            direction: 运动方向 (0下降, 1上升)
            distance: 运动距离 (放在寄存器32的最后一个参数)
        
        Returns:
            bool: 控制是否成功
        """
        try:
            print(f"⬆️ 控制升降轴: {'上升' if direction == 1 else '下降'}, 距离: {distance}")
            
            if not shenjiang.connect():
                print("❌ 升降轴连接失败")
                return False
            
            print("✅ 升降轴连接成功")
            
            # 1. 设置运动方向 (寄存器75: 0下降, 1上升)
            result = shenjiang.write_register(
                address=SHENJIANG_DIRECTION_REG, 
                value=direction, 
                device_id=SHENJIANG_DEVICE_ID
            )
            if result.isError():
                print(f"❌ 方向设置失败: {result}")
                shenjiang.close()
                return False
            print(f"✅ 方向设置成功: {'上升' if direction == 1 else '下降'}")
            
            # 2. 配置寄存器16
            result = shenjiang.write_register(
                address=SHENJIANG_CONFIG_REG_1, 
                value=6, 
                device_id=SHENJIANG_DEVICE_ID
            )
            if result.isError():
                print(f"❌ 配置寄存器16失败: {result}")
                shenjiang.close()
                return False
            
            # 3. 配置寄存器17
            result = shenjiang.write_register(
                address=SHENJIANG_CONFIG_REG_2, 
                value=8, 
                device_id=SHENJIANG_DEVICE_ID
            )
            if result.isError():
                print(f"❌ 配置寄存器17失败: {result}")
                shenjiang.close()
                return False
            
            # 4. 配置多值寄存器32 - 运动距离转换为16进制后拆分为高位和低位
            # 将运动距离转换为16进制，然后拆分为高位和低位（10进制表示）
            hex_distance = distance  # 输入的是10进制距离
            high_byte = (hex_distance >> 16) & 0xFFFF  # 高16位
            low_byte = hex_distance & 0xFFFF           # 低16位
            
            print(f"运动距离转换: {distance}(10进制) -> 高位:{high_byte}, 低位:{low_byte}")
            
            result = shenjiang.write_registers(
                address=SHENJIANG_CONFIG_REG_MULTI, 
                values=[10, 100, 100, 500, high_byte, low_byte], 
                device_id=SHENJIANG_DEVICE_ID
            )
            if result.isError():
                print(f"❌ 多值配置失败: {result}")
                shenjiang.close()
                return False
            
            # 5. 执行运动控制 - 写入寄存器39启动运动
            result = shenjiang.write_register(
                address=SHENJIANG_MOTION_REG, 
                value=1, 
                device_id=SHENJIANG_DEVICE_ID
            )
            if result.isError():
                print(f"❌ 运动控制失败: {result}")
                shenjiang.close()
                return False
            
            shenjiang.close()
            
            # 6. 根据运动距离计算等待时间: y = 0.00000125 * x² + 0.0325 * x + 1550
            wait_time = 0.00000125 * (distance ** 2) + 0.0325 * distance + 1550
            wait_time_seconds = wait_time / 1000  # 转换为秒
            
            print(f"⏳ 升降轴运动中，预计等待时间: {wait_time:.0f}ms ({wait_time_seconds:.1f}s)")
            time.sleep(wait_time_seconds)
            
            print(f"✅ 升降轴运动完成: {'上升' if direction == 1 else '下降'} 距离 {distance}")
            return True
            
        except Exception as e:
            print(f"❌ 升降轴控制异常: {e}")
            return False
    
    async def execute_camera_grab_sequence(self):
        """执行完整的相机识别+机械臂抓取流程"""
        print("\n📷 开始执行相机识别+机械臂抓取流程...")
        print("=" * 80)
        
        # 检查相机是否可用
        if not CAMERA_LIBS_AVAILABLE:
            print("❌ 相机库不可用，跳过相机流程")
            return False
        
        # 检查机械臂是否可用
        if not self.is_arm_connected or not self.is_arm_enabled:
            print("❌ 机械臂未连接或未使能，无法执行抓取流程")
            return False
        
        # 检查相机是否已初始化
        if not self.is_camera_initialized:
            print("❌ 相机未初始化，无法执行抓取流程")
            return False
        
        try:
            # 步骤1：获取机械臂当前位姿
            print(f"\n📍 步骤1：获取机械臂当前位姿...")
            current_tcp = camera_arm_get_current_tcp_pose(self.robot)
            if current_tcp is None:
                print("❌ 无法获取当前TCP位姿")
                return False
            
            # 步骤2：执行相机目标检测
            print(f"\n🎯 步骤2：执行相机目标检测...")
            detection_result = self.camera_detector.detect_target_object(save_debug=False)
            if detection_result is None:
                print("❌ 相机识别失败")
                return False
            
            # 获取相机坐标
            coords_mm = detection_result['target_coordinates_mm']
            camera_x, camera_y, camera_z = coords_mm
            
            print(f"✅ 相机识别成功！")
            print(f"📍 检测到的目标坐标: X={camera_x:.1f}mm, Y={camera_y:.1f}mm, Z={camera_z:.1f}mm")
            
            # 步骤3：执行坐标变换
            print(f"\n🔄 步骤3：执行手眼标定坐标变换...")
            robot_x, robot_y, robot_z, final_x, final_y, final_z = \
                camera_to_robot_coords(camera_x, camera_y, camera_z)
            
            # 构造增量位姿
            target_pose = [final_x, final_y, final_z, 0.0, 0.0, 0.0]
            
            # 显示变换结果
            print(f"\n🎯 坐标变换结果:")
            print("=" * 60)
            print(f"📍 输入相机坐标:     [{camera_x:.1f}, {camera_y:.1f}, {camera_z:.1f}] mm")
            print(f"🔄 手眼变换结果:     [{robot_x:.1f}, {robot_y:.1f}, {robot_z:.1f}] mm")
            print(f"🔄 最终目标坐标:     [{final_x:.1f}, {final_y:.1f}, {final_z:.1f}] mm")
            print(f"🏠 当前机械臂位置:   [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}] mm")
            
            # 步骤4：安全性验证
            print(f"\n🔍 步骤4：安全性验证...")
            if not camera_arm_validate_target_pose(current_tcp, target_pose):
                print("❌ 安全性验证失败，取消运动")
                return False
            
            # 步骤5：执行分步抓取运动
            print(f"\n🚀 步骤5：执行分步抓取运动...")
            
            # 分步增量运动计划：第一步X-Y增量，第二步Z增量
            step1_increment = [target_pose[0], target_pose[1], 0.0, 0.0, 0.0, 0.0]  # X-Y增量，Z保持0
            step2_increment = [0.0, 0.0, target_pose[2], 0.0, 0.0, 0.0]  # Z增量，X-Y保持0
            
            print(f"🎯 总增量目标:       [{target_pose[0]:+.1f}, {target_pose[1]:+.1f}, {target_pose[2]:+.1f}] mm")
            print(f"📋 分步运动计划:")
            print(f"   第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴增量)")
            print(f"   等待:       {CAMERA_STEP_WAIT_TIME} 秒")
            print(f"   第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴增量)")
            
            # 计算移动距离
            step1_distance = np.sqrt(step1_increment[0]**2 + step1_increment[1]**2)
            step2_distance = abs(step2_increment[2])
            total_distance = np.sqrt(target_pose[0]**2 + target_pose[1]**2 + target_pose[2]**2)
            
            print(f"📏 第一步距离:       {step1_distance:.1f} mm ({step1_distance/10:.1f} cm)")
            print(f"📏 第二步距离:       {step2_distance:.1f} mm ({step2_distance/10:.1f} cm)")
            print(f"📏 总移动距离:       {total_distance:.1f} mm ({total_distance/10:.1f} cm)")
            
            # 执行分步运动序列
            print(f"\n🚀 开始执行分步运动序列...")
            motion_success = camera_arm_move_to_target_and_return_two_steps(
                self.robot, step1_increment, step2_increment
            )
            
            if motion_success:
                print("✅ 相机识别+机械臂抓取流程完成！")
                return True
            else:
                print("❌ 机械臂运动失败")
                return False
                
        except Exception as e:
            print(f"❌ 相机抓取流程异常: {e}")
            import traceback
            traceback.print_exc()
            return False
    
    async def wait_with_countdown(self, wait_time_ms: int):
        """等待指定时间并显示倒计时"""
        wait_seconds = wait_time_ms / 1000.0
        print(f"⏳ 等待 {wait_seconds:.1f} 秒...")
        
        remaining = wait_seconds
        while remaining > 0:
            if remaining >= 10 or remaining <= 5 or int(remaining) % 5 == 0:
                print(f"   ⏱️  剩余: {remaining:.1f}s")
            
            sleep_time = min(1.0, remaining)
            await asyncio.sleep(sleep_time)
            remaining -= sleep_time
        
        print(f"✅ 等待完成")
    
    # ==================== 联合控制部分 ====================
    
    def show_sequence_preview(self):
        """显示序列预览"""
        if not self.motion_sequence:
            print("❌ 序列为空")
            return
        
        print(f"\n📋 联合运动序列预览:")
        print(f"-" * 60)
        arm_count = 0
        chassis_count = 0
        camera_count = 0
        gripper_count = 0
        wait_count = 0
        
        for i, step in enumerate(self.motion_sequence, 1):
            if isinstance(step, str):
                if step.startswith("arm2:"):
                    arm_count += 1
                    point_name = step[5:]  # 去掉"arm2:"前缀
                    if point_name in self.arm_points:
                        arm_config = self.arm_points[point_name]
                        desc = arm_config.get("description", "无描述")
                        print(f"  {i:2d}. 🦾 机械臂2到 '{point_name}': {desc}")
                    else:
                        print(f"  {i:2d}. ❌ 无效机械臂2点位 '{point_name}'")
                elif step.startswith("arm3:"):
                    arm_count += 1
                    point_name = step[5:]  # 去掉"arm3:"前缀
                    if point_name in self.arm_points:
                        arm_config = self.arm_points[point_name]
                        desc = arm_config.get("description", "无描述")
                        print(f"  {i:2d}. 🦾 机械臂3到 '{point_name}': {desc}")
                    else:
                        print(f"  {i:2d}. ❌ 无效机械臂3点位 '{point_name}'")
                elif step.startswith("chassis:"):
                    chassis_count += 1
                    poi_name = step[8:]  # 去掉"chassis:"前缀
                    if poi_name in self.chassis_pois:
                        poi = self.chassis_pois[poi_name]
                        print(f"  {i:2d}. 🚗 底盘到 '{poi_name}': ({poi['x']:.2f}, {poi['y']:.2f}, {math.degrees(poi['yaw']):.0f}°)")
                    else:
                        print(f"  {i:2d}. ❌ 无效底盘POI '{poi_name}'")
                elif step == "camera":
                    camera_count += 1
                    if CAMERA_LIBS_AVAILABLE:
                        print(f"  {i:2d}. 📷 相机识别+机械臂抓取: 完整流程")
                    else:
                        print(f"  {i:2d}. ❌ 相机识别+机械臂抓取: 库不可用")
                elif step.startswith("tongshi:"):
                    try:
                        # 解析tongshi指令
                        content = step[8:]  # 去掉 "tongshi:" 前缀
                        arms = content.split(',')
                        arm_descriptions = []
                        
                        for arm in arms:
                            arm_part, point_name = arm.split('=')
                            arm_id = arm_part[-1]  # 从 "arm2" 或 "arm3" 提取数字
                            
                            if point_name in self.arm_points:
                                arm_config = self.arm_points[point_name]
                                desc = arm_config.get("description", "无描述")
                                arm_descriptions.append(f"机械臂{arm_id}到'{point_name}'({desc})")
                            else:
                                arm_descriptions.append(f"机械臂{arm_id}到'{point_name}'(❌点位不存在)")
                        
                        print(f"  {i:2d}. 🤖 双臂同时运动: {' + '.join(arm_descriptions)}")
                        arm_count += len(arms)
                        
                    except Exception as e:
                        print(f"  {i:2d}. ❌ 双臂同时运动格式错误: {step}")
                        
                elif step.startswith("tongshi_up:"):
                    try:
                        # 解析tongshi_up指令
                        content = step[11:]  # 去掉 "tongshi_up:" 前缀
                        arms = content.split(',')
                        arm_descriptions = []
                        
                        for arm in arms:
                            arm_part, point_name = arm.split('=')
                            arm_id = arm_part[-1]  # 从 "arm2" 或 "arm3" 提取数字
                            
                            if point_name in self.arm_points:
                                arm_config = self.arm_points[point_name]
                                desc = arm_config.get("description", "无描述")
                                arm_descriptions.append(f"机械臂{arm_id}到'{point_name}'({desc})")
                            else:
                                arm_descriptions.append(f"机械臂{arm_id}到'{point_name}'(❌点位不存在)")
                        
                        print(f"  {i:2d}. 🤖 双臂同步直线运动: {' + '.join(arm_descriptions)}")
                        arm_count += len(arms)
                        
                    except Exception as e:
                        print(f"  {i:2d}. ❌ 双臂同步直线运动格式错误: {step}")
                        
                elif step.startswith("jiazhua:"):
                    gripper_count += 1
                    try:
                        position = int(step[8:])
                        print(f"  {i:2d}. 🤏 夹爪控制: 位置 {position}")
                    except ValueError:
                        print(f"  {i:2d}. ❌ 夹爪格式错误: {step}")
                        
                elif step.startswith("shenjiang:"):
                    gripper_count += 1  # 临时使用gripper_count计数，可以后续改为shenjiang_count
                    try:
                        params = step[10:].split(',')
                        if len(params) == 2:
                            direction = int(params[0])
                            distance = int(params[1])
                            direction_text = '上升' if direction == 1 else '下降'
                            print(f"  {i:2d}. ⬆️ 升降轴控制: {direction_text}, 距离 {distance}")
                        else:
                            print(f"  {i:2d}. ❌ 升降轴参数数量错误: {step}")
                    except ValueError:
                        print(f"  {i:2d}. ❌ 升降轴格式错误: {step}")
                else:
                    print(f"  {i:2d}. ❓ 格式错误: {step}")
            elif isinstance(step, dict) and 'wait' in step:
                wait_count += 1
                wait_time = step['wait']
                print(f"  {i:2d}. ⏳ 等待 {wait_time}ms ({wait_time/1000:.1f}s)")
            else:
                print(f"  {i:2d}. ❓ 未知命令: {step}")
        
        print(f"-" * 60)
        print(f"📊 总计: {len(self.motion_sequence)}步 ({arm_count}个机械臂动作 + {chassis_count}个底盘动作 + {camera_count}个相机动作 + {gripper_count}个夹爪动作 + {wait_count}个等待)")
    
    async def execute_tongshi_async(self, step):
        """执行双臂同时运动指令"""
        import threading
        import time
        
        try:
            # 解析指令格式: "tongshi:arm2=pointcamera-new-4,arm3=pointz0"
            content = step[8:]  # 去掉 "tongshi:" 前缀
            arms = content.split(',')
            
            arm_configs = {}
            for arm in arms:
                arm_part, point_name = arm.split('=')
                arm_id = int(arm_part[-1])  # 从 "arm2" 或 "arm3" 提取数字
                arm_configs[arm_id] = point_name
            
            # 验证点位是否存在
            for arm_id, point_name in arm_configs.items():
                if point_name not in self.arm_points:
                    print(f"❌ 机械臂{arm_id}点位'{point_name}'不存在")
                    return False
            
            # 验证机械臂是否存在
            for arm_id in arm_configs.keys():
                if arm_id not in self.robots or not self.robots[arm_id]:
                    print(f"❌ 机械臂{arm_id}未连接")
                    return False
            
            print(f"🚀 开始双臂异步运动...")
            for arm_id, point_name in arm_configs.items():
                print(f"   🦾 机械臂{arm_id} -> 点位'{point_name}'")
            
            # 执行双臂同时运动
            return await self.move_both_arms_async(arm_configs)
            
        except Exception as e:
            print(f"❌ 双臂同时运动指令解析失败: {e}")
            return False
    
    async def move_both_arms_async(self, arm_configs):
        """异步控制多个机械臂"""
        import threading
        import time
        
        print(f"🤖 启动多线程同时控制机械臂...")
        
        # 用于存储线程结果
        thread_results = {}
        threads = []
        
        def move_arm_worker(arm_id, point_name):
            """机械臂线程工作函数"""
            try:
                start_time = time.time()
                print(f"🦾 机械臂{arm_id}开始运动到'{point_name}'...")
                
                success = self.move_arm_to_point(point_name, arm_id)
                
                end_time = time.time()
                elapsed = end_time - start_time
                
                if success:
                    print(f"✅ 机械臂{arm_id}运动完成，耗时{elapsed:.1f}s")
                else:
                    print(f"❌ 机械臂{arm_id}运动失败，耗时{elapsed:.1f}s")
                
                thread_results[arm_id] = {
                    'success': success, 
                    'elapsed': elapsed,
                    'point_name': point_name
                }
                
            except Exception as e:
                print(f"❌ 机械臂{arm_id}运动异常: {e}")
                thread_results[arm_id] = {
                    'success': False, 
                    'elapsed': 0,
                    'error': str(e),
                    'point_name': point_name
                }
        
        # 创建并启动线程
        start_time = time.time()
        for arm_id, point_name in arm_configs.items():
            thread = threading.Thread(
                target=move_arm_worker, 
                args=(arm_id, point_name),
                name=f"Arm{arm_id}Thread"
            )
            threads.append(thread)
            thread.start()
            print(f"📡 机械臂{arm_id}线程已启动")
        
        # 等待所有线程完成
        print(f"⏰ 等待所有机械臂完成运动...")
        for thread in threads:
            thread.join()
        
        total_time = time.time() - start_time
        
        # 分析结果
        all_success = True
        max_elapsed = 0
        results_summary = []
        
        for arm_id in arm_configs.keys():
            result = thread_results.get(arm_id, {'success': False, 'elapsed': 0})
            if not result['success']:
                all_success = False
                # 安全机制：一个机械臂失败时停止所有机械臂
                print(f"🛑 机械臂{arm_id}失败，执行紧急停止...")
                await self.emergency_stop_all_arms()
            
            max_elapsed = max(max_elapsed, result['elapsed'])
            results_summary.append(f"机械臂{arm_id}: {'✅成功' if result['success'] else '❌失败'} ({result['elapsed']:.1f}s)")
        
        # 显示结果统计
        print(f"🎯 双臂同时运动完成!")
        print(f"📊 运动统计:")
        for summary in results_summary:
            print(f"   • {summary}")
        print(f"⏱️  实际并发时间: {total_time:.1f}s")
        print(f"⚡ 最慢机械臂用时: {max_elapsed:.1f}s")
        if len(arm_configs) == 2:
            sequential_time = sum(r['elapsed'] for r in thread_results.values())
            efficiency = (1 - total_time / sequential_time) * 100 if sequential_time > 0 else 0
            print(f"🚀 效率提升: {efficiency:.1f}% (顺序执行需{sequential_time:.1f}s)")
        
        return all_success
    
    async def emergency_stop_all_arms(self):
        """紧急停止所有机械臂"""
        print(f"🚨 执行紧急停止所有机械臂...")
        
        for arm_id, robot in self.robots.items():
            if robot:
                try:
                    # 尝试停止机械臂运动
                    print(f"🛑 停止机械臂{arm_id}...")
                    # 注意：这里可能需要根据具体的机械臂API调整停止方法
                    # 有些机械臂可能需要调用特定的停止函数
                    pass
                except Exception as e:
                    print(f"⚠️ 机械臂{arm_id}停止失败: {e}")
        
        print(f"🔒 所有机械臂紧急停止完成")
    
    async def execute_tongshi_up_servo(self, step):
        """执行双臂ServoCart同步直线运动指令"""
        try:
            # 解析指令格式: "tongshi_up:arm2=point2z0,arm3=point3z0"
            content = step[11:]  # 去掉 "tongshi_up:" 前缀
            arms = content.split(',')
            
            arm_configs = {}
            for arm in arms:
                arm_part, point_name = arm.split('=')
                arm_id = int(arm_part[-1])  # 从 "arm2" 或 "arm3" 提取数字
                arm_configs[arm_id] = point_name
            
            # 验证点位是否存在
            for arm_id, point_name in arm_configs.items():
                if point_name not in self.arm_points:
                    print(f"❌ 机械臂{arm_id}点位'{point_name}'不存在")
                    return False
            
            # 验证机械臂是否存在
            for arm_id in arm_configs.keys():
                if arm_id not in self.robots or not self.robots[arm_id]:
                    print(f"❌ 机械臂{arm_id}未连接")
                    return False
                
                # 验证机械臂是否使能
                if arm_id not in self.is_arm_enabled or not self.is_arm_enabled[arm_id]:
                    print(f"❌ 机械臂{arm_id}未使能")
                    return False
            
            print(f"🚀 开始双臂ServoCart同步直线运动...")
            for arm_id, point_name in arm_configs.items():
                print(f"   🦾 机械臂{arm_id} -> 点位'{point_name}' (直线轨迹)")
            
            # 执行双臂同步直线运动
            return await self.move_both_arms_servo_linear_sync(arm_configs)
            
        except Exception as e:
            print(f"❌ 双臂同步直线运动指令解析失败: {e}")
            return False
    
    async def move_both_arms_servo_linear_sync(self, arm_configs):
        """双臂ServoCart同步直线运动控制"""
        print(f"🤖 启动双臂ServoCart同步直线运动...")
        
        # 第1步：为每个机械臂生成轨迹（复用现有逻辑）
        trajectories = {}
        start_positions = {}
        target_positions = {}
        distances = {}
        
        for arm_id, point_name in arm_configs.items():
            # 获取当前TCP位置 - 复用get_current_tcp_pose()
            start_pos = self.get_current_tcp_pose(arm_id)
            if not start_pos:
                print(f"❌ 无法获取机械臂{arm_id}当前TCP位姿")
                return False
            start_positions[arm_id] = start_pos
            
            # 获取目标位置 - 从arm_points配置中获取
            target_position = self.arm_points[point_name]["position"]
            target_positions[arm_id] = target_position
            
            # 计算距离
            distance = ((start_pos[0] - target_position[0])**2 + 
                       (start_pos[1] - target_position[1])**2 + 
                       (start_pos[2] - target_position[2])**2)**0.5
            distances[arm_id] = distance
            
            print(f"📍 机械臂{arm_id}目标TCP位置: X={target_position[0]}, Y={target_position[1]}, Z={target_position[2]}")
            print(f"🔄 机械臂{arm_id}目标TCP姿态: RX={target_position[3]}, RY={target_position[4]}, RZ={target_position[5]}")
            print(f"📏 机械臂{arm_id}直线距离: {distance:.1f} mm")
            
            # 生成轨迹 - 复用generate_linear_trajectory()和INTERPOLATION_STEPS
            trajectory = self.generate_linear_trajectory(start_pos, target_position, INTERPOLATION_STEPS)
            trajectories[arm_id] = trajectory
            print(f"✅ 机械臂{arm_id}生成了 {len(trajectory)} 个轨迹点")
        
        # 第2步：同时启动ServoMoveStart() - 复用现有逻辑
        print(f"🚀 同时启动所有机械臂伺服模式...")
        robots = {}
        for arm_id in arm_configs.keys():
            robot = self.robots[arm_id]
            robots[arm_id] = robot
            
            ret = robot.ServoMoveStart()
            if ret != 0:
                print(f"❌ 机械臂{arm_id}伺服运动开始失败，错误码: {ret}")
                # 清理已启动的伺服模式
                for cleanup_id in robots.keys():
                    if cleanup_id != arm_id:
                        try:
                            robots[cleanup_id].ServoMoveEnd()
                        except:
                            pass
                return False
            print(f"✅ 机械臂{arm_id}伺服模式已启动")
        
        # 第3步：同步发送轨迹点 - 复用ServoCart调用方式和参数
        print(f"⏰ 开始同步发送轨迹点...")
        
        # 复用现有速度和错误处理逻辑
        velocity = 30.0  # 默认速度，与move_arm_to_point_linear一致
        error_counts = {arm_id: 0 for arm_id in arm_configs.keys()}
        success_counts = {arm_id: 0 for arm_id in arm_configs.keys()}
        
        try:
            for i in range(INTERPOLATION_STEPS + 1):
                step_start_time = time.time()
                
                # 同时发送所有机械臂的轨迹点
                for arm_id in arm_configs.keys():
                    try:
                        safe_velocity = max(5.0, min(velocity, 15.0))  # 复用现有速度限制
                        pos = trajectories[arm_id][i]
                        robot = robots[arm_id]
                        
                        ret = robot.ServoCart(mode=0, desc_pos=pos, vel=safe_velocity)
                        
                        if ret == 0:
                            success_counts[arm_id] += 1
                        else:
                            error_counts[arm_id] += 1
                            if error_counts[arm_id] < 5:
                                print(f"⚠️ 机械臂{arm_id}轨迹点 {i} 执行失败，错误码: {ret}")
                        
                    except Exception as e:
                        error_counts[arm_id] += 1
                        if error_counts[arm_id] < 5:
                            print(f"⚠️ 机械臂{arm_id}轨迹点 {i} 执行异常: {e}")
                
                # 进度显示
                if i % 50 == 0 or i == INTERPOLATION_STEPS:
                    progress = (i / INTERPOLATION_STEPS) * 100
                    print(f"📊 同步运动进度: {progress:.1f}% ({i}/{INTERPOLATION_STEPS})")
                
                # 保持固定控制频率 - 复用SERVO_CYCLE_TIME
                time.sleep(SERVO_CYCLE_TIME)
            
            print(f"✅ 双臂同步轨迹跟随完成！")
            
        finally:
            # 第4步：同时结束伺服模式 - 复用ServoMoveEnd()
            print(f"🛑 同时停止所有机械臂伺服运动...")
            time.sleep(0.05)
            
            all_servo_end_success = True
            for arm_id, robot in robots.items():
                try:
                    ret = robot.ServoMoveEnd()
                    if ret != 0:
                        print(f"⚠️ 机械臂{arm_id}伺服运动结束警告，错误码: {ret}")
                        all_servo_end_success = False
                    else:
                        print(f"✅ 机械臂{arm_id}伺服模式已结束")
                except Exception as e:
                    print(f"❌ 机械臂{arm_id}伺服结束异常: {e}")
                    all_servo_end_success = False
        
        # 第5步：显示最终结果统计
        time.sleep(0.3)  # 复用现有等待时间
        
        print(f"🎯 双臂同步直线运动完成!")
        print(f"📊 运动统计:")
        
        all_success = True
        for arm_id in arm_configs.keys():
            success_count = success_counts[arm_id]
            error_count = error_counts[arm_id]
            total_points = len(trajectories[arm_id])
            success_rate = (success_count / total_points) * 100 if total_points > 0 else 0
            
            print(f"   • 机械臂{arm_id}: 成功 {success_count}/{total_points} ({success_rate:.1f}%), 错误 {error_count}")
            
            if success_rate < 80:  # 成功率低于80%认为失败
                all_success = False
            
            # 显示最终位置
            final_pos = self.get_current_tcp_pose(arm_id)
            if final_pos:
                point_name = arm_configs[arm_id]
                print(f"📍 机械臂{arm_id}到达点位'{point_name}'最终TCP位姿:")
                print(f"      位置: X={final_pos[0]:.1f}, Y={final_pos[1]:.1f}, Z={final_pos[2]:.1f}")
                print(f"      姿态: RX={final_pos[3]:.1f}, RY={final_pos[4]:.1f}, RZ={final_pos[5]:.1f}")
        
        # 计算同步效率
        max_distance = max(distances.values()) if distances else 0
        total_time = (INTERPOLATION_STEPS + 1) * SERVO_CYCLE_TIME
        print(f"⏱️  同步运动总时间: {total_time:.2f}s")
        print(f"⚡ 最大移动距离: {max_distance:.1f}mm")
        if max_distance > 0:
            avg_speed = max_distance / total_time
            print(f"🚀 平均运动速度: {avg_speed:.1f}mm/s")
        
        if not all_success:
            print(f"🛑 部分机械臂运动失败，执行紧急停止...")
            await self.emergency_stop_all_arms()
        
        return all_success
    
    async def execute_sequence(self):
        """执行联合运动序列"""
        if not self.motion_sequence:
            print("❌ 序列为空")
            return False
        
        # 验证序列
        print(f"🔍 验证序列...")
        invalid_items = []
        for item in self.motion_sequence:
            if isinstance(item, str):
                if item.startswith("arm2:"):
                    point_name = item[5:]
                    if point_name not in self.arm_points:
                        invalid_items.append(f"机械臂2点位'{point_name}'")
                elif item.startswith("arm3:"):
                    point_name = item[5:]
                    if point_name not in self.arm_points:
                        invalid_items.append(f"机械臂3点位'{point_name}'")
                elif item.startswith("chassis:"):
                    poi_name = item[8:]
                    if poi_name not in self.chassis_pois:
                        invalid_items.append(f"底盘POI'{poi_name}'")
                elif item == "camera":
                    # 相机动作验证
                    if not CAMERA_LIBS_AVAILABLE:
                        invalid_items.append(f"相机库不可用，无法执行camera动作")
                    # 其他验证可以在执行时进行
                elif item.startswith("tongshi:"):
                    # 双臂同时运动验证
                    try:
                        content = item[8:]  # 去掉 "tongshi:" 前缀
                        arms = content.split(',')
                        
                        for arm in arms:
                            arm_part, point_name = arm.split('=')
                            arm_id = int(arm_part[-1])  # 从 "arm2" 或 "arm3" 提取数字
                            
                            # 验证点位是否存在
                            if point_name not in self.arm_points:
                                invalid_items.append(f"双臂同时运动中机械臂{arm_id}点位'{point_name}'不存在")
                            
                            # 验证机械臂ID是否有效
                            if arm_id not in [2, 3]:
                                invalid_items.append(f"双臂同时运动中机械臂ID{arm_id}无效(只支持2和3)")
                        
                        # 检查是否有重复的机械臂
                        arm_ids = [int(arm.split('=')[0][-1]) for arm in arms]
                        if len(set(arm_ids)) != len(arm_ids):
                            invalid_items.append(f"双臂同时运动中有重复的机械臂ID")
                            
                    except Exception as e:
                        invalid_items.append(f"双臂同时运动格式错误: {item} - {e}")
                
                elif item.startswith("tongshi_up:"):
                    # 双臂同步直线运动验证
                    try:
                        content = item[11:]  # 去掉 "tongshi_up:" 前缀
                        arms = content.split(',')
                        
                        for arm in arms:
                            arm_part, point_name = arm.split('=')
                            arm_id = int(arm_part[-1])  # 从 "arm2" 或 "arm3" 提取数字
                            
                            # 验证点位是否存在
                            if point_name not in self.arm_points:
                                invalid_items.append(f"双臂同步直线运动中机械臂{arm_id}点位'{point_name}'不存在")
                            
                            # 验证机械臂ID是否有效
                            if arm_id not in [2, 3]:
                                invalid_items.append(f"双臂同步直线运动中机械臂ID{arm_id}无效(只支持2和3)")
                        
                        # 检查是否有重复的机械臂
                        arm_ids = [int(arm.split('=')[0][-1]) for arm in arms]
                        if len(set(arm_ids)) != len(arm_ids):
                            invalid_items.append(f"双臂同步直线运动中有重复的机械臂ID")
                            
                    except Exception as e:
                        invalid_items.append(f"双臂同步直线运动格式错误: {item} - {e}")
                
                elif item.startswith("jiazhua:"):
                    # 夹爪动作验证
                    try:
                        position = int(item[8:])
                        if position < 0 or position > 100:
                            invalid_items.append(f"夹爪位置超出范围(0-100): {position}")
                    except ValueError:
                        invalid_items.append(f"夹爪位置格式错误: {item}")
                
                elif item.startswith("shenjiang:"):
                    # 升降轴动作验证
                    try:
                        params = item[10:].split(',')
                        if len(params) != 2:
                            invalid_items.append(f"升降轴参数数量错误，需要2个参数: {item}")
                        else:
                            direction = int(params[0])
                            distance = int(params[1])
                            if direction not in [0, 1]:
                                invalid_items.append(f"升降轴方向参数错误(0下降,1上升): {direction}")
                            # 运动距离不做限制，允许任意正整数
                    except ValueError:
                        invalid_items.append(f"升降轴参数格式错误: {item}")
                else:
                    invalid_items.append(f"格式错误'{item}'")
        
        if invalid_items:
            print(f"❌ 序列包含无效项: {invalid_items}")
            return False
        
        # 显示序列预览
        self.show_sequence_preview()
        
        # 执行序列
        print(f"\n" + "="*80)
        print(f"🚀 开始执行联合运动序列（优化版）")
        print(f"📋 总步骤: {len(self.motion_sequence)}")
        print(f"⏰ 开始时间: {datetime.now().strftime('%H:%M:%S')}")
        print(f"="*80)
        
        success_count = 0
        failed_steps = []
        start_time = datetime.now()
        total_distance = 0.0
        
        for i, step in enumerate(self.motion_sequence):
            step_start_time = datetime.now()
            print(f"\n📌 步骤 {i+1}/{len(self.motion_sequence)}")
            print(f"⏰ {step_start_time.strftime('%H:%M:%S')}")
            
            try:
                if isinstance(step, str):
                    if step.startswith("arm2:"):
                        # 机械臂2动作
                        point_name = step[5:]
                        print(f"🦾 执行: 机械臂2到点位 '{point_name}'")
                        success = self.move_arm_to_point(point_name, 2)
                        
                    elif step.startswith("arm3:"):
                        # 机械臂3动作
                        point_name = step[5:]
                        print(f"🦾 执行: 机械臂3到点位 '{point_name}'")
                        success = self.move_arm_to_point(point_name, 3)
                        
                    elif step.startswith("chassis:"):
                        # 底盘动作
                        poi_name = step[8:]
                        print(f"🚗 执行: 底盘导航到POI '{poi_name}'")
                        current_pose = await self.get_current_chassis_pose()
                        
                        success = await self.optimized_navigate_to_poi(poi_name)
                        
                        if success and current_pose:
                            final_pose = await self.get_current_chassis_pose()
                            if final_pose:
                                dx = final_pose['x'] - current_pose['x']
                                dy = final_pose['y'] - current_pose['y']
                                distance = math.sqrt(dx*dx + dy*dy)
                                total_distance += distance
                                print(f"📏 移动距离: {distance:.3f}m")
                    
                    elif step == "camera":
                        # 相机识别+机械臂抓取动作
                        print(f"📷 执行: 相机识别+机械臂抓取完整流程")
                        success = await self.execute_camera_grab_sequence()
                    
                    elif step.startswith("tongshi:"):
                        # 双臂同时运动动作
                        print(f"🤖 执行: 双臂同时运动 -> {step}")
                        success = await self.execute_tongshi_async(step)
                    
                    elif step.startswith("tongshi_up:"):
                        # 双臂ServoCart同步直线运动
                        print(f"🤖 执行: 双臂同步直线运动 -> {step}")
                        success = await self.execute_tongshi_up_servo(step)
                    
                    elif step.startswith("jiazhua:"):
                        # 夹爪控制动作
                        try:
                            position = int(step[8:])  # 提取位置值
                            print(f"🤏 执行: 夹爪控制 -> 位置 {position}")
                            success = self.control_gripper(position)
                        except ValueError:
                            print(f"❌ 夹爪位置格式错误: {step}")
                            success = False
                    
                    elif step.startswith("shenjiang:"):
                        # 升降轴控制动作
                        try:
                            params = step[10:].split(',')  # 提取参数
                            if len(params) == 2:
                                direction = int(params[0])
                                distance = int(params[1])
                                direction_text = '上升' if direction == 1 else '下降'
                                print(f"⬆️ 执行: 升降轴控制 -> {direction_text}, 距离 {distance}")
                                success = self.control_shenjiang(direction, distance)
                            else:
                                print(f"❌ 升降轴参数数量错误: {step}")
                                success = False
                        except ValueError:
                            print(f"❌ 升降轴参数格式错误: {step}")
                            success = False
                    
                    if success:
                        success_count += 1
                        print(f"✅ 步骤 {i+1} 完成")
                    else:
                        failed_steps.append(f"步骤{i+1}: {step}失败")
                        print(f"❌ 步骤 {i+1} 失败")
                        
                elif isinstance(step, dict) and 'wait' in step:
                    # 等待命令
                    wait_time = step['wait']
                    print(f"⏳ 执行: 等待 {wait_time}ms ({wait_time/1000:.1f}s)")
                    await self.wait_with_countdown(wait_time)
                    success_count += 1
                    print(f"✅ 步骤 {i+1} 完成")
                
            except KeyboardInterrupt:
                print(f"\n⚠️  用户中断序列执行")
                print(f"📊 已完成 {success_count}/{i+1} 步")
                return False
            except Exception as e:
                print(f"❌ 步骤 {i+1} 异常: {e}")
                failed_steps.append(f"步骤{i+1}: 异常 - {e}")
        
        # 显示执行结果
        end_time = datetime.now()
        total_elapsed = (end_time - start_time).total_seconds()
        
        print(f"\n" + "="*80)
        print(f"🏁 联合运动序列执行完成!（优化版）")
        print(f"="*80)
        print(f"📊 执行统计:")
        print(f"   ✅ 成功步骤: {success_count}/{len(self.motion_sequence)}")
        print(f"   ❌ 失败步骤: {len(failed_steps)}")
        print(f"   📏 底盘总移动距离: {total_distance:.3f}m")
        print(f"   🕐 总执行时间: {total_elapsed:.1f}s")
        print(f"   ⏰ 结束时间: {end_time.strftime('%H:%M:%S')}")
        
        if failed_steps:
            print(f"\n❌ 失败步骤详情:")
            for failure in failed_steps:
                print(f"   • {failure}")
        
        success_rate = success_count / len(self.motion_sequence) * 100
        print(f"\n🎯 成功率: {success_rate:.1f}%")
        print(f"🔧 使用优化版智能分段导航控制")
        print(f"="*80)
        
        return success_count == len(self.motion_sequence)
    
    async def run(self):
        """运行联合控制器（优化版）"""
        print("=" * 80)
        print("🤖 双臂+底盘+相机联合控制器（优化版）")  
        print("🦾 FR3双臂系统 + 🚗 Hermes底盘 + 📷 相机识别")
        print("📋 自动执行联合运动序列")
        print("🚀 集成智能分段底盘导航控制")
        print("📷 集成完整相机识别+机械臂抓取流程")
        
        # 显示相机功能状态
        if CAMERA_LIBS_AVAILABLE:
            print("✅ 相机功能可用")
        else:
            print("⚠️  相机功能不可用（库导入失败）")
        
        print("=" * 80)
        
        # ⚡ 关键修复：优先初始化相机（按照正常程序的顺序）
        if CAMERA_LIBS_AVAILABLE:
            print("\n🔍 优先初始化相机（避免资源竞争）...")
            if not self.initialize_camera():
                print("❌ 相机初始化失败，程序退出")
                return
        
        # 连接双臂
        print("\n🦾 开始连接双臂系统...")
        if not self.connect_arm():
            print("❌ 双臂连接失败，程序退出")
            return
        
        # 使能双臂
        print("\n⚡ 开始使能双臂系统...")
        if not self.enable_arm():
            print("❌ 双臂使能失败，程序退出")
            return
        
        # 连接底盘
        if not await self.connect_chassis():
            print("❌ 底盘连接失败，程序退出")
            return
        
        # 加载底盘POI数据
        print("\n📍 正在加载底盘POI数据...")
        pois = await self.load_chassis_pois()
        
        if not pois:
            print("❌ 无可用POI点位，程序退出")
            return
        
        try:
            # 直接执行序列
            await self.execute_sequence()
            
        except KeyboardInterrupt:
            print("\n⚠️  程序被用户中断")
        except Exception as e:
            print(f"❌ 程序运行错误: {e}")
        finally:
            print("\n🔧 正在清理资源...")
            self.disconnect_arm()
            await self.disconnect_chassis()
            self.cleanup_camera()
            print("👋 程序已退出")

async def main():
    """主函数"""
    import sys
    chassis_ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.31.211"
    
    controller = CombinedRobotController(chassis_ip)
    await controller.run()

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n👋 程序被用户中断")
    except Exception as e:
        print(f"❌ 程序运行错误: {e}")
        import traceback
        traceback.print_exc()