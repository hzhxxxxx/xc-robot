好的，这是根据您提供的“机器人WebAPP程序使用”文档转换成的 Markdown 格式文件。

-----

## 8\. 机器人WebAPP程序使用

本章节介绍如何通过SDK来控制机器人控制器中存储和执行的Lua作业程序。

### 8.1. 程序执行控制

这些函数用于加载、运行、暂停、停止和查询WebApp上的作业程序。

  - [cite\_start]**加载指定的作业程序 `ProgramLoad(program_name)`** [cite: 6]

      - [cite\_start]**描述**: 加载一个指定的Lua作业程序，准备运行 [cite: 6]。
      - **必选参数**:
          - [cite\_start]`program_name`: 作业程序名及路径，例如 `"/fruser/movej.lua"` [cite: 7]。

  - [cite\_start]**运行当前加载的作业程序 `ProgramRun()`** [cite: 15]

      - [cite\_start]**描述**: 开始执行当前已经加载的作业程序 [cite: 17]。

  - [cite\_start]**暂停当前运行的作业程序 `ProgramPause()`** [cite: 19]

      - [cite\_start]**描述**: 暂停正在运行的作业程序 [cite: 19]。

  - [cite\_start]**恢复当前暂停的作业程序 `ProgramResume()`** [cite: 21]

      - [cite\_start]**描述**: 恢复一个已经暂停的作业程序，使其继续运行 [cite: 21]。

  - [cite\_start]**终止当前运行的作业程序 `ProgramStop()`** [cite: 23]

      - [cite\_start]**描述**: 彻底停止当前正在运行的作业程序 [cite: 23]。

  - [cite\_start]**获取程序执行状态 `GetProgramState()`** [cite: 25]

      - [cite\_start]**描述**: 获取当前作业程序的运行状态 [cite: 25]。
      - [cite\_start]**返回值**: `state` - 1表示程序停止或无程序运行，2表示运行中，3表示暂停 [cite: 26]。

  - [cite\_start]**获取程序执行行号 `GetCurrentLine()`** [cite: 13]

      - [cite\_start]**描述**: 获取当前作业程序正在执行的代码行号 [cite: 13]。
      - [cite\_start]**返回值**: `line_num` - 当前行号 [cite: 13]。

  - [cite\_start]**获取已加载的程序名 `GetLoadedProgram()`** [cite: 28]

      - [cite\_start]**描述**: 获取当前被加载到内存中的作业程序名称 [cite: 28]。
      - [cite\_start]**返回值**: `program_name` - 已加载的程序名 [cite: 28]。

  - [cite\_start]**设置开机自启程序 `LoadDefaultProgConfig(flag, program_name)`** [cite: 4]

      - [cite\_start]**描述**: 设置或取消一个默认的作业程序，在机器人开机时自动加载 [cite: 4]。
      - **必选参数**:
          - [cite\_start]`flag`: 1-开机自动加载，0-不自动加载 [cite: 4]。
          - [cite\_start]`program_name`: 要设置为默认程序的路径和名称 [cite: 4]。

#### **代码示例：程序控制流程**

```python
from fairino import Robot
import time

# 与机器人控制器建立连接
robot = Robot.RPC("192.168.58.2")

def print_program_state():
    """查询并打印当前程序状态、行号和名称的函数"""
    pstate = robot.GetProgramState()
    linenum = robot.GetCurrentLine()
    name = robot.GetLoadedProgram()
    print(f"--> 程序状态: {pstate[1]}, 行号: {linenum[1]}, 程序名: {name[1]}")
    time.sleep(1)

# 机器人切换到自动运行模式
robot.Mode(0)
print("初始状态:")
print_program_state()

# 加载程序 (假设已在WebApp上创建了 test0923.lua)
[cite_start]ret = robot.ProgramLoad("/fruser/test0923.lua") [cite: 16]
[cite_start]print(f"加载程序 'test0923.lua'，错误码: {ret}") [cite: 16, 17]

# 运行程序
[cite_start]ret = robot.ProgramRun() [cite: 18]
[cite_start]print(f"执行程序，错误码: {ret}") [cite: 18, 19]
time.sleep(2)
print("运行中状态:")
print_program_state()

# 暂停程序
[cite_start]ret = robot.ProgramPause() [cite: 22]
[cite_start]print(f"暂停程序，错误码: {ret}") [cite: 22, 23]
time.sleep(2)
print("暂停后状态:")
print_program_state()

# 恢复程序
[cite_start]ret = robot.ProgramResume() [cite: 26]
[cite_start]print(f"恢复程序，错误码: {ret}") [cite: 26]
time.sleep(2)
print("恢复后状态:")
print_program_state()

# 终止程序
[cite_start]ret = robot.ProgramStop() [cite: 30]
[cite_start]print(f"终止程序，错误码: {ret}") [cite: 30, 31]
time.sleep(2)
print("终止后状态:")
print_program_state()
```

-----

### 8.2. Lua 文件管理

[cite\_start]*此功能在 python SDK-v2.0.2 版本中加入* [cite: 32, 37, 48, 53]

这些函数允许你直接通过SDK对控制器上的Lua文件进行管理。

  - [cite\_start]**获取Lua文件列表 `GetLuaList()`** [cite: 54]

      - [cite\_start]**描述**: 获取控制器上存储的所有Lua文件的名称列表 [cite: 54]。
      - [cite\_start]**返回值**: `lua_num` (文件数量), `luaNames` (文件名列表) [cite: 54]。

  - [cite\_start]**上传Lua文件 `LuaUpload(filePath)`** [cite: 38]

      - [cite\_start]**描述**: 将本地的Lua文件上传到机器人控制器 [cite: 38]。
      - [cite\_start]**必选参数**: `filePath` - 本地文件的完整路径，例如 `D://test/test.lua` [cite: 39]。

  - [cite\_start]**下载Lua文件 `LuaDownLoad(fileName, savePath)`** [cite: 33]

      - [cite\_start]**描述**: 从机器人控制器下载一个Lua文件到本地 [cite: 33]。
      - **必选参数**:
          - [cite\_start]`fileName`: 要下载的Lua文件名，例如 `"test.lua"` [cite: 33]。
          - [cite\_start]`savePath`: 本地保存路径，例如 `"D://Downloads/"` [cite: 33]。

  - [cite\_start]**删除Lua文件 `LuaDelete(fileName)`** [cite: 49]

      - [cite\_start]**描述**: 删除机器人控制器上的一个Lua文件 [cite: 49]。
      - [cite\_start]**必选参数**: `fileName` - 要删除的Lua文件名 [cite: 49]。

#### **代码示例：文件管理流程**

```python
from fairino import Robot

robot = Robot.RPC("192.168.58.2")

# 1. 获取当前Lua文件列表
ret, num, name_list = robot.GetLuaList()
[cite_start]print(f"控制器中有 {num} 个Lua文件: {name_list}") [cite: 54, 55, 56]

# 2. 上传一个新文件 (假设本地 D:/test/my_program.lua 已存在)
[cite_start]robot.LuaUpload("D://test/my_program.lua") [cite: 46]
print("上传文件 'my_program.lua'")

# 3. 再次获取列表查看变化
ret, num, name_list = robot.GetLuaList()
print(f"现在有 {num} 个Lua文件: {name_list}")

# 4. 下载刚上传的文件
[cite_start]robot.LuaDownLoad("my_program.lua", "D://test_download/") [cite: 35]
print("已将 'my_program.lua' 下载到 D:/test_download/")

# 5. 删除控制器上的文件
[cite_start]robot.LuaDelete("my_program.lua") [cite: 51]
print("已删除控制器上的 'my_program.lua'")
```