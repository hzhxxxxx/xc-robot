#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SeriesMoveToActionOptions连续路径导航器
基于底盘自带路径规划 + 序列移动的新方案

核心思想：
1. 使用底盘的search_path API获取最佳路径
2. 智能采样路径点，优化密度
3. 通过SeriesMoveToActionOptions实现连续移动
4. 避免Pure Pursuit的离散控制局限
"""
import asyncio
import httpx
import json
import math
from datetime import datetime
import sys
import os

# 添加项目根目录到Python路径
project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, project_root)

class SeriesPathNavigator:
    """
    SeriesMoveToActionOptions连续路径导航器
    利用底盘内部路径规划 + 序列移动实现平滑导航
    """
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        self.pois = {}
        
        # 路径采样参数
        self.SAMPLING_DISTANCE = 0.3        # 路径点采样距离（米）
        self.MIN_SAMPLING_DISTANCE = 0.15   # 最小采样距离（米）
        self.MAX_SAMPLING_DISTANCE = 0.6    # 最大采样距离（米）
        self.CURVE_DETECTION_THRESHOLD = math.radians(15)  # 弯道检测阈值（15度）
        
        # SeriesMoveToActionOptions参数
        self.MOVE_MODE = 0                   # 自由导航模式
        self.ACCEPTABLE_PRECISION = 0.1      # 10cm精度平衡
        self.FAIL_RETRY_COUNT = 2            # 失败重试次数
        self.SPEED_RATIO = 0.8              # 速度比例，稍微保守一些
        
        print(f"🚀 SeriesMoveToActionOptions导航器初始化")
        print(f"📡 底盘地址: {self.base_url}")
        print(f"🎯 采样距离: {self.SAMPLING_DISTANCE}m")
        print(f"⚙️ 移动模式: {self.MOVE_MODE} (自由导航)")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=15.0)
            
            print("🔗 正在连接底盘...")
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                print(f"✅ 连接成功!")
                self.connected = True
                return True
            else:
                print(f"❌ 连接失败，状态码: {response.status_code}")
                return False
                
        except Exception as e:
            print(f"❌ 连接异常: {e}")
            return False
    
    async def disconnect(self):
        """断开连接"""
        if self.client:
            await self.client.aclose()
            self.connected = False
            print("✅ 已断开连接")
    
    async def get_current_pose(self):
        """获取当前位姿"""
        if not self.connected:
            return None
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/localization/pose")
            if response.status_code == 200:
                pose = response.json()
                return {
                    'x': pose['x'],
                    'y': pose['y'],
                    'yaw': pose['yaw'],
                    'timestamp': datetime.now()
                }
        except Exception as e:
            print(f"❌ 获取位姿失败: {e}")
        return None
    
    async def load_pois(self):
        """加载所有POI点位"""
        if not self.connected:
            return {}
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/artifact/v1/pois")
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
                
                self.pois = pois
                return pois
            else:
                print(f"❌ 加载POI失败: {response.status_code}")
                return {}
        except Exception as e:
            print(f"❌ POI加载异常: {e}")
            return {}
    
    async def search_path_to_target(self, target_x, target_y, timeout=10):
        """
        调用底盘路径搜索API获取最佳路径
        """
        try:
            payload = {
                "target": {
                    "x": target_x,
                    "y": target_y
                },
                "timeout": timeout
            }
            
            print(f"🔍 搜索到目标点 ({target_x:.3f}, {target_y:.3f}) 的路径...")
            print(f"📡 调用API: {self.base_url}/api/core/motion/v1/:search_path")
            print(f"📦 请求参数: {json.dumps(payload, indent=2)}")
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/:search_path",
                json=payload
            )
            
            print(f"📋 响应状态: {response.status_code}")
            
            if response.status_code == 200:
                path_data = response.json()
                print(f"📋 响应数据格式: {list(path_data.keys())}")
                
                path_points = path_data.get('path_points', [])
                
                if path_points:
                    print(f"✅ 找到路径，包含 {len(path_points)} 个原始点")
                    print(f"📊 路径点格式示例: {path_points[0] if path_points else 'None'}")
                    return path_points
                else:
                    print("❌ 路径搜索返回空结果")
                    print(f"📋 完整响应: {path_data}")
                    return None
            else:
                print(f"❌ 路径搜索失败: {response.status_code}")
                if response.text:
                    print(f"   错误详情: {response.text}")
                
                # 尝试解析错误信息
                try:
                    error_data = response.json()
                    print(f"   结构化错误: {error_data}")
                except:
                    pass
                    
                return None
                
        except Exception as e:
            print(f"❌ 路径搜索异常: {e}")
            import traceback
            traceback.print_exc()
            return None
    
    def intelligent_sampling(self, raw_path_points):
        """
        智能路径采样
        - 直线段：稀疏采样
        - 弯道处：密集采样  
        - 起终点：必须保留
        """
        if not raw_path_points or len(raw_path_points) < 2:
            return raw_path_points
        
        print(f"🧠 开始智能路径采样...")
        
        sampled_points = []
        
        # 必须包含起点
        sampled_points.append(raw_path_points[0])
        
        i = 0
        while i < len(raw_path_points) - 1:
            current_point = raw_path_points[i]
            current_x, current_y = current_point[0], current_point[1]
            
            # 寻找下一个采样点
            next_sample_index = self._find_next_sample_point(
                raw_path_points, i, current_x, current_y
            )
            
            if next_sample_index is not None and next_sample_index < len(raw_path_points):
                sampled_points.append(raw_path_points[next_sample_index])
                i = next_sample_index
            else:
                break
        
        # 必须包含终点
        if len(sampled_points) == 0 or sampled_points[-1] != raw_path_points[-1]:
            sampled_points.append(raw_path_points[-1])
        
        print(f"📊 采样完成: {len(raw_path_points)} -> {len(sampled_points)} 点")
        
        # 显示采样结果
        total_distance = self._calculate_path_length(sampled_points)
        avg_distance = total_distance / max(1, len(sampled_points) - 1)
        print(f"📏 路径总长: {total_distance:.2f}m, 平均间距: {avg_distance:.2f}m")
        
        return sampled_points
    
    def _find_next_sample_point(self, path_points, current_index, current_x, current_y):
        """寻找下一个合适的采样点"""
        target_distance = self.SAMPLING_DISTANCE
        
        for j in range(current_index + 1, len(path_points)):
            test_x, test_y = path_points[j][0], path_points[j][1]
            distance = math.sqrt((test_x - current_x)**2 + (test_y - current_y)**2)
            
            if distance >= target_distance:
                # 检查是否处于弯道
                if self._is_curve_section(path_points, current_index, j):
                    # 弯道区域：使用更小的采样距离
                    adjusted_target = self.MIN_SAMPLING_DISTANCE
                    for k in range(current_index + 1, j + 1):
                        test_x2, test_y2 = path_points[k][0], path_points[k][1]
                        distance2 = math.sqrt((test_x2 - current_x)**2 + (test_y2 - current_y)**2)
                        if distance2 >= adjusted_target:
                            return k
                
                return j
        
        return None
    
    def _is_curve_section(self, path_points, start_idx, end_idx):
        """检测路径段是否为弯道"""
        if end_idx - start_idx < 3:
            return False
        
        # 计算路径段的角度变化
        start_point = path_points[start_idx]
        mid_point = path_points[(start_idx + end_idx) // 2]
        end_point = path_points[end_idx]
        
        # 计算两个向量的夹角
        vec1 = (mid_point[0] - start_point[0], mid_point[1] - start_point[1])
        vec2 = (end_point[0] - mid_point[0], end_point[1] - mid_point[1])
        
        try:
            angle1 = math.atan2(vec1[1], vec1[0])
            angle2 = math.atan2(vec2[1], vec2[0])
            angle_diff = abs(self._normalize_angle(angle2 - angle1))
            
            return angle_diff > self.CURVE_DETECTION_THRESHOLD
        except:
            return False
    
    def _calculate_path_length(self, path_points):
        """计算路径总长度"""
        if len(path_points) < 2:
            return 0.0
        
        total_length = 0.0
        for i in range(len(path_points) - 1):
            p1 = path_points[i]
            p2 = path_points[i + 1]
            distance = math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
            total_length += distance
        
        return total_length
    
    def _normalize_angle(self, angle):
        """角度规范化到-π到π"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def format_for_series_move(self, path_points):
        """
        将路径点转换为SeriesMoveToActionOptions所需格式
        """
        if not path_points:
            return []
        
        formatted_targets = []
        for point in path_points:
            target = {
                "x": float(point[0]),
                "y": float(point[1]),
                "z": 0.0  # 2D导航，z始终为0
            }
            formatted_targets.append(target)
        
        print(f"📝 格式化完成: {len(formatted_targets)} 个移动目标点")
        return formatted_targets
    
    async def execute_series_move(self, targets):
        """
        执行序列移动 - 依次访问每个路径点
        由于SeriesMoveToAction可能不存在，我们使用MultiFloorMoveAction逐个执行
        """
        if not targets or len(targets) == 0:
            print("❌ 移动目标点为空")
            return False
        
        print(f"🚀 开始序列移动，共{len(targets)}个目标点...")
        print(f"📊 参数配置:")
        print(f"   移动模式: {self.MOVE_MODE} (自由导航)")
        print(f"   精度要求: {self.ACCEPTABLE_PRECISION}m")
        print(f"   速度比例: {self.SPEED_RATIO}")
        print(f"   重试次数: {self.FAIL_RETRY_COUNT}")
        
        success_count = 0
        
        for i, target in enumerate(targets):
            print(f"\n📍 移动到第{i+1}/{len(targets)}个点: ({target['x']:.3f}, {target['y']:.3f})")
            
            success = await self._move_to_single_target(target, i+1, len(targets))
            
            if success:
                success_count += 1
                print(f"✅ 第{i+1}个点移动成功")
            else:
                print(f"❌ 第{i+1}个点移动失败")
                # 失败后是否继续？让我们继续尝试下一个点
                continue
        
        success_rate = success_count / len(targets) * 100
        print(f"\n📊 序列移动完成:")
        print(f"   成功: {success_count}/{len(targets)} ({success_rate:.0f}%)")
        
        return success_count == len(targets)
    
    async def _move_to_single_target(self, target, current_num, total_num):
        """移动到单个目标点，带有详细诊断和降级处理"""
        print(f"📍 准备移动到第{current_num}/{total_num}个点: ({target['x']:.3f}, {target['y']:.3f})")
        
        # 1. 检查当前位置和目标距离
        current_pose = await self.get_current_pose()
        if current_pose:
            dx = target['x'] - current_pose['x']
            dy = target['y'] - current_pose['y']
            distance = math.sqrt(dx*dx + dy*dy)
            print(f"   当前位置: ({current_pose['x']:.3f}, {current_pose['y']:.3f})")
            print(f"   目标距离: {distance:.3f}m")
            
            # 如果距离很近，可能不需要移动
            if distance < 0.05:  # 5cm以内
                print(f"   ✅ 已在目标点附近 ({distance*100:.1f}cm)，跳过移动")
                return True
        
        # 2. 尝试MultiFloorMoveAction
        success = await self._try_multifloor_move_action(target, current_num, total_num)
        if success:
            return True
        
        # 3. 降级：尝试简单的MoveToAction
        print(f"   🔄 降级使用MoveToAction...")
        return await self._try_move_to_action_fallback(target, current_num, total_num)
    
    async def _try_multifloor_move_action(self, target, current_num, total_num):
        """尝试MultiFloorMoveAction"""
        try:
            # 构造MultiFloorMoveAction请求
            payload = {
                "action_name": "slamtec.agent.actions.MultiFloorMoveAction",
                "options": {
                    "target": {
                        "x": target['x'],
                        "y": target['y']
                    },
                    "move_options": {
                        "mode": self.MOVE_MODE,
                        "flags": [],  # 不带yaw，专注位置移动
                        "acceptable_precision": self.ACCEPTABLE_PRECISION,
                        "fail_retry_count": self.FAIL_RETRY_COUNT,
                        "speed_ratio": self.SPEED_RATIO
                    }
                }
            }
            
            print(f"   🚀 尝试MultiFloorMoveAction...")
            print(f"   📦 请求参数: {json.dumps(payload, indent=2, ensure_ascii=False)}")
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            print(f"   📋 响应状态: {response.status_code}")
            
            if response.status_code == 200:
                result = response.json()
                action_id = result.get('action_id')
                
                if action_id:
                    print(f"   ✅ Action创建成功 - ID: {action_id}")
                    return await self._monitor_navigation_action(action_id, timeout=60)
                else:
                    print("   ❌ 未获取到Action ID")
                    print(f"   📋 完整响应: {result}")
                    return False
            else:
                print(f"   ❌ MultiFloorMoveAction失败: {response.status_code}")
                if response.text:
                    print(f"   📋 错误详情: {response.text}")
                    # 尝试解析错误信息
                    try:
                        error_data = response.json()
                        print(f"   📋 结构化错误: {error_data}")
                    except:
                        pass
                return False
                
        except Exception as e:
            print(f"   ❌ MultiFloorMoveAction异常: {e}")
            import traceback
            traceback.print_exc()
            return False
    
    async def _try_move_to_action_fallback(self, target, current_num, total_num):
        """降级使用MoveToAction"""
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MoveToAction",
                "options": {
                    "target": {
                        "x": target['x'],
                        "y": target['y'],
                        "z": 0.0
                    }
                }
            }
            
            print(f"   🔄 尝试MoveToAction降级方案...")
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code == 200:
                result = response.json()
                action_id = result.get('action_id')
                
                if action_id:
                    print(f"   ✅ MoveToAction创建成功 - ID: {action_id}")
                    return await self._monitor_navigation_action(action_id, timeout=60)
                else:
                    print("   ❌ MoveToAction未获取到Action ID")
                    return False
            else:
                print(f"   ❌ MoveToAction也失败: {response.status_code}")
                if response.text:
                    print(f"   📋 错误详情: {response.text}")
                return False
                
        except Exception as e:
            print(f"   ❌ MoveToAction异常: {e}")
            return False
    
    async def _monitor_navigation_action(self, action_id, timeout=60):
        """监控单个导航动作的执行状态"""
        print(f"👁️ 开始监控Action执行 - ID: {action_id}")
        
        start_time = datetime.now()
        check_interval = 0.5  # 每500ms检查一次
        
        for i in range(int(timeout / check_interval)):
            try:
                response = await self.client.get(
                    f"{self.base_url}/api/core/motion/v1/actions/{action_id}"
                )
                
                if response.status_code == 200:
                    status_data = response.json()
                    state = status_data.get('state', {})
                    status_code = state.get('status', 0)
                    reason = state.get('reason', '')
                    
                    status_names = {
                        0: "初始化",
                        1: "执行中", 
                        2: "暂停",
                        3: "取消",
                        4: "完成"
                    }
                    
                    current_status = status_names.get(status_code, f"未知状态({status_code})")
                    
                    # 显示进度（每10秒或状态变化时）
                    if i % 20 == 0 or status_code in [3, 4]:
                        elapsed = (datetime.now() - start_time).total_seconds()
                        print(f"    📊 [{elapsed:.0f}s] 状态: {current_status}")
                        if reason:
                            print(f"        原因: {reason}")
                    
                    if status_code == 4:  # 完成
                        result_info = state.get('result', 0)
                        elapsed = (datetime.now() - start_time).total_seconds()
                        
                        if result_info == 0:
                            print(f"✅ Action执行成功!")
                            print(f"⏱️ 总耗时: {elapsed:.1f}秒")
                            return True
                        else:
                            print(f"❌ Action执行失败，结果码: {result_info}")
                            # 提供详细的失败原因分析
                            self._analyze_failure_reason(reason, result_info)
                            return False
                    elif status_code == 3:  # 取消
                        print(f"⚠️ Action被取消")
                        return False
                        
                await asyncio.sleep(check_interval)
                
            except Exception as e:
                print(f"    ⚠️ 监控异常: {e}")
                await asyncio.sleep(check_interval)
        
        print(f"⏰ Action监控超时")
        return False

    def _analyze_failure_reason(self, reason, result_code):
        """分析失败原因并提供解决建议"""
        print(f"🔍 失败原因分析:")
        
        failure_reasons = {
            "start_action_failed": {
                "description": "动作启动失败",
                "possible_causes": [
                    "目标点不可达（被障碍物阻挡）",
                    "目标点超出地图范围",
                    "底盘当前状态不支持导航",
                    "路径规划失败"
                ],
                "solutions": [
                    "检查目标点是否在有效区域",
                    "确认底盘定位状态正常",
                    "尝试使用更简单的MoveToAction",
                    "调整目标点到附近可达位置"
                ]
            },
            "path_not_found": {
                "description": "路径规划失败",
                "possible_causes": [
                    "起点到终点之间被障碍物完全阻挡",
                    "目标点在禁止区域内",
                    "地图数据不完整"
                ],
                "solutions": [
                    "选择其他可达的目标点",
                    "检查地图和禁止区域设置",
                    "手动清理路径上的障碍物"
                ]
            },
            "localization_lost": {
                "description": "定位丢失",
                "possible_causes": [
                    "底盘定位系统异常",
                    "环境变化导致定位失效"
                ],
                "solutions": [
                    "重新启动定位系统",
                    "手动设置初始位置",
                    "检查激光雷达和传感器状态"
                ]
            }
        }
        
        # 根据reason查找详细信息
        failure_info = failure_reasons.get(reason, {
            "description": f"未知错误 ({reason})",
            "possible_causes": ["API参数格式错误", "底盘内部异常"],
            "solutions": ["检查API调用格式", "查看底盘日志", "尝试重启底盘服务"]
        })
        
        print(f"   📋 错误类型: {failure_info['description']}")
        print(f"   🔍 可能原因:")
        for cause in failure_info['possible_causes']:
            print(f"      • {cause}")
        print(f"   💡 解决建议:")
        for solution in failure_info['solutions']:
            print(f"      • {solution}")
        
        if result_code != 0:
            print(f"   📊 结果码: {result_code}")
            result_code_meanings = {
                1: "一般错误",
                2: "超时错误", 
                3: "路径规划失败",
                4: "定位失败",
                5: "障碍物阻挡"
            }
            meaning = result_code_meanings.get(result_code, "未知错误码")
            print(f"   📖 错误码含义: {meaning}")

    async def _monitor_series_move(self, action_id, targets):
        """监控SeriesMoveToAction执行状态"""
        print(f"👁️ 开始监控SeriesMoveToAction执行...")
        
        start_time = datetime.now()
        check_interval = 0.5  # 每500ms检查一次
        timeout = 300  # 5分钟超时
        
        last_progress_report = 0
        
        for i in range(int(timeout / check_interval)):
            try:
                response = await self.client.get(
                    f"{self.base_url}/api/core/motion/v1/actions/{action_id}"
                )
                
                if response.status_code == 200:
                    status_data = response.json()
                    state = status_data.get('state', {})
                    status_code = state.get('status', 0)
                    reason = state.get('reason', '')
                    
                    status_names = {
                        0: "初始化",
                        1: "执行中", 
                        2: "暂停",
                        3: "取消",
                        4: "完成"
                    }
                    
                    current_status = status_names.get(status_code, f"未知状态({status_code})")
                    
                    # 显示进度（每10秒或状态变化时）
                    if i - last_progress_report >= 20 or status_code in [3, 4]:
                        elapsed = (datetime.now() - start_time).total_seconds()
                        print(f"    📊 [{elapsed:.0f}s] 状态: {current_status}")
                        if reason:
                            print(f"        原因: {reason}")
                        
                        # 显示当前位置进度
                        await self._show_movement_progress(targets)
                        last_progress_report = i
                    
                    if status_code == 4:  # 完成
                        result_info = state.get('result', 0)
                        elapsed = (datetime.now() - start_time).total_seconds()
                        
                        if result_info == 0:
                            print(f"✅ SeriesMoveToAction执行成功!")
                            print(f"⏱️ 总耗时: {elapsed:.1f}秒")
                            await self._show_final_accuracy(targets[-1])
                            return True
                        else:
                            print(f"❌ SeriesMoveToAction执行失败，结果码: {result_info}")
                            return False
                    elif status_code == 3:  # 取消
                        print(f"⚠️ SeriesMoveToAction被取消")
                        return False
                        
                await asyncio.sleep(check_interval)
                
            except Exception as e:
                print(f"    ⚠️ 监控异常: {e}")
                await asyncio.sleep(check_interval)
        
        print(f"⏰ SeriesMoveToAction监控超时")
        return False
    
    async def _show_movement_progress(self, targets):
        """显示移动进度"""
        try:
            current_pose = await self.get_current_pose()
            if not current_pose:
                return
            
            current_x, current_y = current_pose['x'], current_pose['y']
            
            # 找到最近的目标点
            min_distance = float('inf')
            nearest_target_idx = -1
            
            for i, target in enumerate(targets):
                distance = math.sqrt((target['x'] - current_x)**2 + (target['y'] - current_y)**2)
                if distance < min_distance:
                    min_distance = distance
                    nearest_target_idx = i
            
            if nearest_target_idx >= 0:
                progress = (nearest_target_idx + 1) / len(targets) * 100
                print(f"        进度: {progress:.0f}% (第{nearest_target_idx+1}/{len(targets)}个点)")
                print(f"        当前位置: ({current_x:.3f}, {current_y:.3f})")
                print(f"        距离最近目标: {min_distance:.3f}m")
        
        except Exception as e:
            pass  # 忽略进度显示错误
    
    async def _show_final_accuracy(self, final_target):
        """显示最终精度"""
        try:
            await asyncio.sleep(0.5)  # 等待底盘稳定
            
            current_pose = await self.get_current_pose()
            if not current_pose:
                return
            
            actual_x = current_pose['x']
            actual_y = current_pose['y']
            target_x = final_target['x']
            target_y = final_target['y']
            
            distance_error = math.sqrt((target_x - actual_x)**2 + (target_y - actual_y)**2)
            
            print(f"📍 最终精度报告:")
            print(f"    目标位置: ({target_x:.6f}, {target_y:.6f})")
            print(f"    实际位置: ({actual_x:.6f}, {actual_y:.6f})")
            print(f"    位置误差: {distance_error*100:.1f}cm")
            
            if distance_error <= 0.05:
                grade = "🟢 优秀"
            elif distance_error <= 0.1:
                grade = "🟡 良好"
            else:
                grade = "🔴 一般"
            
            print(f"    精度评级: {grade}")
            
        except Exception as e:
            print(f"    ⚠️ 精度计算异常: {e}")
    
    async def diagnose_navigation_environment(self):
        """诊断导航环境和底盘状态"""
        print(f"\n🔧 导航环境诊断:")
        
        # 1. 检查定位状态
        current_pose = await self.get_current_pose()
        if current_pose:
            print(f"   ✅ 定位状态: 正常")
            print(f"   📍 当前位置: ({current_pose['x']:.6f}, {current_pose['y']:.6f})")
            print(f"   🧭 当前朝向: {math.degrees(current_pose['yaw']):.3f}°")
        else:
            print(f"   ❌ 定位状态: 异常 - 无法获取位置信息")
            return False
        
        # 2. 检查底盘运动状态
        try:
            response = await self.client.get(f"{self.base_url}/api/core/motion/v1/actions")
            if response.status_code == 200:
                actions = response.json()
                active_actions = [a for a in actions if a.get('state', {}).get('status', 0) == 1]
                
                if active_actions:
                    print(f"   ⚠️ 运动状态: 有{len(active_actions)}个活跃动作")
                    for action in active_actions:
                        action_name = action.get('action_name', 'Unknown')
                        action_id = action.get('action_id', 'Unknown')
                        print(f"      • {action_name} (ID: {action_id})")
                else:
                    print(f"   ✅ 运动状态: 空闲")
            else:
                print(f"   ⚠️ 无法检查运动状态: HTTP {response.status_code}")
        except Exception as e:
            print(f"   ⚠️ 运动状态检查异常: {e}")
        
        # 3. 测试简单移动能力
        print(f"   🧪 测试基础移动能力...")
        test_target_x = current_pose['x'] + 0.01  # 向前1cm
        test_target_y = current_pose['y']
        
        # 尝试简单的MoveToAction测试
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MoveToAction",
                "options": {
                    "target": {
                        "x": test_target_x,
                        "y": test_target_y,
                        "z": 0.0
                    }
                }
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code == 200:
                result = response.json()
                action_id = result.get('action_id')
                if action_id:
                    print(f"   ✅ MoveToAction能力: 正常 (测试ID: {action_id})")
                    # 立即取消测试动作
                    await self.stop_all_actions()
                else:
                    print(f"   ❌ MoveToAction能力: 异常 - 无Action ID")
            else:
                print(f"   ❌ MoveToAction能力: 异常 - HTTP {response.status_code}")
                if response.text:
                    print(f"      错误详情: {response.text}")
        except Exception as e:
            print(f"   ❌ MoveToAction测试异常: {e}")
        
        return True

    async def navigate_to_coordinate(self, target_x, target_y):
        """
        导航到指定坐标点
        完整的SeriesMoveToActionOptions流程
        """
        print(f"\n🎯 开始SeriesMoveToActionOptions导航")
        print(f"📍 目标坐标: ({target_x:.3f}, {target_y:.3f})")
        
        # 1. 获取当前位置
        current_pose = await self.get_current_pose()
        if not current_pose:
            print("❌ 无法获取当前位置")
            return False
        
        current_x, current_y = current_pose['x'], current_pose['y']
        initial_distance = math.sqrt((target_x - current_x)**2 + (target_y - current_y)**2)
        print(f"📏 初始距离: {initial_distance:.3f}m")
        print(f"📍 起点位置: ({current_x:.3f}, {current_y:.3f})")
        
        # 2. 搜索最优路径
        print(f"\n" + "="*50)
        print(f"🔍 第1步：调用底盘路径搜索API")
        print(f"="*50)
        raw_path = await self.search_path_to_target(target_x, target_y)
        if not raw_path:
            print("❌ 路径搜索失败")
            return False
        
        # 显示原始路径信息
        raw_path_length = self._calculate_path_length(raw_path)
        print(f"📊 原始路径信息:")
        print(f"   路径点数: {len(raw_path)}")
        print(f"   路径总长: {raw_path_length:.2f}m")
        print(f"   前几个点: {raw_path[:3]}...")
        print(f"   后几个点: ...{raw_path[-3:]}")
        
        # 3. 智能采样路径点
        print(f"\n" + "="*50)
        print(f"🧠 第2步：智能路径采样优化")
        print(f"="*50)
        sampled_path = self.intelligent_sampling(raw_path)
        if not sampled_path:
            print("❌ 路径采样失败")
            return False
        
        # 4. 格式化为SeriesMoveToAction格式
        print(f"\n" + "="*50)
        print(f"📝 第3步：格式化为SeriesMoveToAction")
        print(f"="*50)
        targets = self.format_for_series_move(sampled_path)
        if not targets:
            print("❌ 路径格式化失败")
            return False
        
        # 显示最终路径点信息
        print(f"📋 最终路径点序列:")
        for i, target in enumerate(targets[:5]):  # 显示前5个点
            print(f"   {i+1:2d}. ({target['x']:.3f}, {target['y']:.3f}, {target['z']:.1f})")
        if len(targets) > 5:
            print(f"   ... (共{len(targets)}个点)")
        
        # 5. 执行SeriesMoveToAction
        print(f"\n" + "="*50)
        print(f"🚀 第4步：执行SeriesMoveToActionOptions")
        print(f"="*50)
        success = await self.execute_series_move(targets)
        
        if success:
            print(f"\n🎉 SeriesMoveToActionOptions导航成功!")
            return True
        else:
            print(f"\n❌ SeriesMoveToActionOptions导航失败")
            return False
    
    async def navigate_to_poi(self, poi_name):
        """导航到POI点位"""
        if poi_name not in self.pois:
            print(f"❌ POI '{poi_name}' 不存在")
            return False
        
        target_poi = self.pois[poi_name]
        target_x, target_y = target_poi['x'], target_poi['y']
        
        print(f"🎯 导航到POI: {poi_name}")
        return await self.navigate_to_coordinate(target_x, target_y)
    
    async def stop_all_actions(self):
        """停止所有运动"""
        if not self.connected:
            return False
        
        try:
            response = await self.client.post(f"{self.base_url}/api/core/motion/v1/stop")
            if response.status_code == 200:
                print("⛔ 已停止所有运动")
                return True
            else:
                print(f"❌ 停止失败: {response.status_code}")
                return False
        except Exception as e:
            print(f"❌ 停止异常: {e}")
            return False
    
    async def run_direct_navigation(self):
        """直接坐标导航模式 - 程序启动时输入目标点"""
        print("=" * 60)
        print("🤖 SeriesMoveToActionOptions直接导航器")
        print("🎯 基于底盘路径规划 + 序列移动的连续导航方案")
        print("")
        print("🔧 工作流程:")
        print("   1️⃣  调用底盘 search_path API 获取最佳路径")
        print("   2️⃣  智能采样路径点，优化密度和平滑度") 
        print("   3️⃣  格式化为 SeriesMoveToActionOptions 格式")
        print("   4️⃣  执行连续移动，一次性完成整个路径")
        print("=" * 60)
        
        # 连接底盘
        if not await self.connect():
            print("❌ 无法连接底盘")
            return False
        
        # 显示当前位置
        current_pose = await self.get_current_pose()
        if current_pose:
            print(f"📍 当前位置: ({current_pose['x']:.3f}, {current_pose['y']:.3f}, {math.degrees(current_pose['yaw']):.1f}°)")
        
        try:
            # 获取目标坐标
            print("\n🎯 请输入目标点坐标:")
            target_x = float(input("目标X坐标: "))
            target_y = float(input("目标Y坐标: "))
            
            print(f"\n✅ 目标坐标设置为: ({target_x:.3f}, {target_y:.3f})")
            
            if current_pose:
                distance = math.sqrt((target_x - current_pose['x'])**2 + (target_y - current_pose['y'])**2)
                print(f"📏 直线距离: {distance:.3f}m")
            
            # 开始导航
            success = await self.navigate_to_coordinate(target_x, target_y)
            
            if success:
                print("\n🎉 导航任务完成!")
                return True
            else:
                print("\n❌ 导航任务失败!")
                return False
                
        except ValueError:
            print("❌ 坐标格式错误，请输入数字")
            return False
        except KeyboardInterrupt:
            print("\n⚠️ 程序被用户中断")
            return False
        finally:
            await self.stop_all_actions()
            await self.disconnect()

    async def run_test(self):
        """运行测试"""
        print("=" * 60)
        print("🤖 SeriesMoveToActionOptions导航器")
        print("🎯 基于底盘路径规划 + 序列移动的连续导航方案")
        print("=" * 60)
        
        # 连接底盘
        if not await self.connect():
            print("❌ 无法连接底盘")
            return
        
        # 加载POI数据
        print("\n📍 正在加载POI数据...")
        pois = await self.load_pois()
        
        try:
            print("\n请选择测试模式:")
            print("1 - POI导航测试")
            print("2 - 坐标导航测试")
            print("3 - 直接导航模式（输入坐标后立即执行）")
            print("4 - 参数调优测试")
            print("5 - 导航环境诊断")
            print("x - 退出")
            
            while True:
                choice = input(">>> ").strip()
                
                if choice == '1':
                    if self.pois:
                        print("\n可用POI:")
                        for name in self.pois.keys():
                            print(f"  • {name}")
                        poi_name = input("输入POI名称: ").strip()
                        if poi_name:
                            await self.navigate_to_poi(poi_name)
                    else:
                        print("❌ 无可用POI点位")
                
                elif choice == '2':
                    try:
                        x = float(input("输入目标X坐标: "))
                        y = float(input("输入目标Y坐标: "))
                        await self.navigate_to_coordinate(x, y)
                    except ValueError:
                        print("❌ 坐标格式错误")
                
                elif choice == '3':
                    try:
                        x = float(input("输入目标X坐标: "))
                        y = float(input("输入目标Y坐标: "))
                        print(f"\n🚀 开始执行直接导航到 ({x:.3f}, {y:.3f})")
                        await self.navigate_to_coordinate(x, y)
                    except ValueError:
                        print("❌ 坐标格式错误")
                
                elif choice == '4':
                    await self._parameter_tuning_test()
                
                elif choice == '5':
                    await self.diagnose_navigation_environment()
                
                elif choice.lower() == 'x':
                    break
                else:
                    print("无效选择")
        
        except KeyboardInterrupt:
            print("\n⚠️ 程序被用户中断")
        finally:
            await self.stop_all_actions()
            await self.disconnect()
    
    async def _parameter_tuning_test(self):
        """参数调优测试"""
        print("\n🔧 参数调优测试")
        print("当前参数:")
        print(f"  采样距离: {self.SAMPLING_DISTANCE}m")
        print(f"  精度要求: {self.ACCEPTABLE_PRECISION}m")
        print(f"  速度比例: {self.SPEED_RATIO}")
        
        print("\n选择要调整的参数:")
        print("1 - 采样距离")
        print("2 - 精度要求") 
        print("3 - 速度比例")
        print("4 - 执行测试")
        
        choice = input(">>> ").strip()
        
        try:
            if choice == '1':
                new_value = float(input(f"输入新的采样距离(当前{self.SAMPLING_DISTANCE}): "))
                if 0.1 <= new_value <= 1.0:
                    self.SAMPLING_DISTANCE = new_value
                    print(f"✅ 采样距离已更新为: {new_value}m")
            
            elif choice == '2':
                new_value = float(input(f"输入新的精度要求(当前{self.ACCEPTABLE_PRECISION}): "))
                if 0.05 <= new_value <= 0.5:
                    self.ACCEPTABLE_PRECISION = new_value
                    print(f"✅ 精度要求已更新为: {new_value}m")
            
            elif choice == '3':
                new_value = float(input(f"输入新的速度比例(当前{self.SPEED_RATIO}): "))
                if 0.1 <= new_value <= 1.0:
                    self.SPEED_RATIO = new_value
                    print(f"✅ 速度比例已更新为: {new_value}")
            
            elif choice == '4':
                if self.pois:
                    poi_name = list(self.pois.keys())[0]
                    print(f"🧪 使用POI '{poi_name}' 进行参数测试")
                    await self.navigate_to_poi(poi_name)
        
        except ValueError:
            print("❌ 参数格式错误")

async def main():
    """主函数"""
    import sys
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.31.211"
    
    navigator = SeriesPathNavigator(ip)
    
    # 检查命令行参数，决定运行模式
    if len(sys.argv) > 2 and sys.argv[2] == "test":
        # 测试模式：python series_path_navigator.py [ip] test
        await navigator.run_test()
    else:
        # 默认：直接导航模式
        await navigator.run_direct_navigation()

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n👋 程序被用户中断")
    except Exception as e:
        print(f"❌ 程序运行错误: {e}")
        import traceback
        traceback.print_exc()