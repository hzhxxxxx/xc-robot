
import requests
import json
import math
import argparse
import os

# 从环境变量或默认值获取机器人IP
ROBOT_IP = os.getenv("ROBOT_IP", "192.168.31.211")
BASE_URL = f"http://{ROBOT_IP}:1448"
MOTION_ACTIONS_URL = f"{BASE_URL}/api/core/motion/v1/actions"

def rotate_to_absolute_angle(target_yaw_degrees: float):
    """
    将机器人旋转到指定的绝对偏航角（Yaw值）。

    Args:
        target_yaw_degrees: 目标Yaw值（度数）。
    """
    target_yaw_radians = math.radians(target_yaw_degrees)
    
    payload = {
        "action_name": "slamtec.agent.actions.RotateToAction",
        "options": {
            "angle": target_yaw_radians
        }
    }
    
    print(f"请求旋转至绝对角度 (Yaw): {target_yaw_degrees}° (弧度: {target_yaw_radians:.4f})")
    print(f"目标URL: {MOTION_ACTIONS_URL}")
    print(f"发送负载: {json.dumps(payload, indent=2, ensure_ascii=False)}")
    
    try:
        response = requests.post(MOTION_ACTIONS_URL, json=payload, timeout=10)
        response.raise_for_status()  # 如果状态码不是2xx，则引发异常
        
        print("机器人API响应:")
        print(json.dumps(response.json(), indent=2, ensure_ascii=False))
        
    except requests.exceptions.RequestException as e:
        print(f"请求时发生错误: {e}")

def rotate_by_relative_angle(angle_degrees: float):
    """
    使机器人原地旋转指定的相对角度。

    Args:
        angle_degrees: 机器人转动的角度值（度数），正数表示逆时针旋转，负数表示顺时针旋转。
    """
    angle_radians = math.radians(angle_degrees)
    
    payload = {
        "action_name": "slamtec.agent.actions.RotateAction",
        "options": {
            "angle": angle_radians
        }
    }
    
    print(f"请求原地旋转相对角度: {angle_degrees}° (弧度: {angle_radians:.4f})")
    print(f"目标URL: {MOTION_ACTIONS_URL}")
    print(f"发送负载: {json.dumps(payload, indent=2, ensure_ascii=False)}")
    
    try:
        response = requests.post(MOTION_ACTIONS_URL, json=payload, timeout=10)
        response.raise_for_status()  # 如果状态码不是2xx，则引发异常
        
        print("机器人API响应:")
        print(json.dumps(response.json(), indent=2, ensure_ascii=False))
        
    except requests.exceptions.RequestException as e:
        print(f"请求时发生错误: {e}")

if __name__ == "__main__":
    try:
        angle_input = input("请输入角度值 (度): ")
        angle = float(angle_input)

        mode_input = input("请选择旋转模式 ('absolute' 为绝对角度, 'relative' 为相对角度, 默认 'relative'): ").strip().lower()
        
        if mode_input == "absolute":
            rotate_to_absolute_angle(angle)
        elif mode_input == "relative" or not mode_input: # Default to relative if empty
            rotate_by_relative_angle(angle)
        else:
            print("无效的模式选择。请选择 'absolute' 或 'relative'。")

    except ValueError:
        print("无效的输入。请输入一个有效的数字作为角度。")
    except KeyboardInterrupt:
        print("\n程序被用户中断。")
