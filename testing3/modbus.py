from pymodbus.client import ModbusSerialClient as ModbusClient
from pymodbus.exceptions import ModbusIOException, ConnectionException
from pymodbus import pymodbus_apply_logging_config

client = ModbusClient(port='COM4', baudrate=115200, stopbits=1, bytesize=8, parity='N', timeout=5)
result = client.write_registers(address=40000, values=[100], device_id=1)




