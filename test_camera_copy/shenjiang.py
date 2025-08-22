from pymodbus.client import ModbusSerialClient as ModbusClient
from pymodbus.exceptions import ModbusIOException, ConnectionException
from pymodbus import pymodbus_apply_logging_config
import threading
import time

try:
    shenjiang = ModbusClient(port='COM3', baudrate=115200, stopbits=1, bytesize=8, parity='N', timeout=5)
    
    if shenjiang.connect():
        print("连接成功")
        
        result = shenjiang.write_register(address=75, value=0, device_id=1)  # 0x75 = 117,value=1是代表上升，value=0代表下降！！
        print(f"写入寄存器117(0x75)结果: {result}")
        
        result = shenjiang.write_register(address=16, value=6, device_id=1)  # 0x10 = 16
        print(f"写入寄存器16(0x10)结果: {result}")
        
        result = shenjiang.write_register(address=17, value=8, device_id=1)  # 0x11 = 17
        print(f"写入寄存器17(0x11)结果: {result}")
        
        result = shenjiang.write_registers(address=32, values=[10,100,100,500,1,29464], device_id=1)  # 0x20 = 32, 值应该是[10,100,100,500,0,1000]
        print(f"写入寄存器32(0x20)结果: {result}")
        
        result = shenjiang.write_register(address=39, value=1, device_id=1)  # 0x27 = 39
        print(f"写入寄存器39(0x27)结果: {result}")
        
        def wait_for_input():
            global user_input
            user_input = input("按任意键执行急停(3秒内有效): ")
        
        user_input = None
        print("\n等待输入中...")
        input_thread = threading.Thread(target=wait_for_input)
        input_thread.daemon = True
        input_thread.start()
        
        input_thread.join(timeout=3)
        
        if user_input is not None:
            print("检测到输入，执行急停...")
            emergency_stop = shenjiang.write_register(address=40, value=0, device_id=1)  # 0x28 = 40
            print(f"急停命令执行结果: {emergency_stop}")
        else:
            print("3秒内无输入，程序正常结束")
        
    else:
        print("连接失败")
        
except (ModbusIOException, ConnectionException) as e:
    print(f"Modbus错误: {e}")
except Exception as e:
    print(f"其他错误: {e}")
finally:
    if 'shenjiang' in locals():
        shenjiang.close()
        print("连接已关闭")