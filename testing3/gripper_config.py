#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪配置文件
"""

# 串口配置
SERIAL_CONFIG = {
    'port': 'COM4',           # 串口号
    'baudrate': 115200,       # 波特率
    'bytesize': 8,           # 数据位
    'parity': 'N',           # 校验位
    'stopbits': 1,           # 停止位
    'timeout': 3             # 超时时间(秒)
}

# Modbus配置
MODBUS_CONFIG = {
    'slave_id': 1,           # 从站地址
    'method': 'rtu'          # 协议类型
}

# 寄存器地址定义
REGISTERS = {
    'GRIP_AMPLITUDE': 40000,      # 夹爪幅度控制 (0x9C40)
    'GRIP_FORCE': 40001,          # 夹爪力度控制 (0x9C41)
    'CURRENT_POSITION': 40005,    # 夹爪当前位置 (0x9C45)
    'CURRENT_TORQUE': 40006,      # 夹爪当前力矩 (0x9C46)
    'CMD_COMPLETE': 40007,        # 指令是否执行完 (0x9C47)
    'FIND_STROKE': 40008,         # 找行程指令 (0x9C48)
    'STROKE_STATUS': 40009,       # 夹爪未找行程状态 (0x9C49)
    'SPEED_SETTING': 40010,       # 设置夹爪开合速度 (0x9C4A)
    'SPEED_SAVE': 40011,          # 保存夹爪开合速度 (0x9C4B)
    'AUTO_STROKE_CLOSE': 40090,   # 关闭自动找行程指令 (0x9C9A)
    'SET_ADDRESS': 40091          # 设置夹爪地址 (0x9C9B)
}

# 默认参数
DEFAULT_PARAMS = {
    'force': 50,             # 默认力度
    'speed': 50,             # 默认速度
    'open_amplitude': 100,   # 默认张开幅度
    'close_amplitude': 0,    # 默认闭合幅度
    'timeout': 10            # 默认超时时间
}

# 参数范围
PARAM_RANGES = {
    'amplitude': (0, 100),   # 幅度范围
    'force': (0, 100),       # 力度范围
    'speed': (0, 100),       # 速度范围
    'address': (1, 10000)    # 地址范围
}

# 状态码定义
STATUS_CODES = {
    'CMD_EXECUTING': 0,      # 指令执行中
    'CMD_COMPLETE': 1,       # 指令执行完成
    'STROKE_NOT_FOUND': 1,   # 未找行程
    'STROKE_FOUND': 0        # 找行程完成
}

# 自动找行程模式
AUTO_STROKE_MODES = {
    'CLOSE': 1,              # 关闭
    'CLOSE_SAVE': 2,         # 关闭且断电保存
    'RESTORE_SAVE': 3        # 恢复且断电保存
}