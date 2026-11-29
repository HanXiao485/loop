#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time
from typing import Dict, List, Tuple

import rospy
from mavros_msgs.msg import State

from sys_resource_monitor.msg import CpuStatus


CPU_STAT_PATH = "/proc/stat"
CPU_INFO_PATH = "/proc/cpuinfo"
MEM_INFO_PATH = "/proc/meminfo"
SYSFS_CPU_PATH_TEMPLATE = "/sys/devices/system/cpu/cpu{core}/cpufreq/{entry}"

PUBLISH_RATE_HZ = 10.0
EXPECTED_CORES = 8

# Mode 映射字典，按照用户指定的顺序从 1 开始编号
MODE_MAP = {
    "MANUAL": 1,              # 手动
    "ALTCTL": 2,              # 高度
    "POSCTL": 3,              # 位置
    "OFFBOARD": 4,            # 板外
    "STABILIZED": 5,          # 自稳
    "RATTITUDE": 6,           # 半自稳
    "AUTO.MISSION": 7,        # 任务
    "AUTO.LOITER": 8,         # 悬停
    "AUTO.RTL": 9,            # 返航
    "AUTO.LAND": 10,          # 降落
    "AUTO.RTGS": 11,          # 
    "AUTO.READY": 12,         # 就绪
    "AUTO.TAKEOFF": 13,       # 起飞
    "AUTO.FOLLOW_TARGET": 14, # 跟随
    "AUTO.PRECLAND": 15,      # 精准降落
    "ACRO": 16,               # 特技
}


def _mode_to_number(mode: str) -> int:
    """
    将 mavros mode 字符串转换为对应的数字。
    如果 mode 为空或不在映射表中，返回 0。
    
    Args:
        mode: mavros mode 字符串
    
    Returns:
        对应的数字（1-16），如果不在映射表中则返回 0
    """
    if not mode or not mode.strip():
        return 0
    
    # 去除前后空格并转换为大写
    mode_clean = mode.strip().upper()
    
    # 查找映射
    return MODE_MAP.get(mode_clean, 0)


def _read_cpu_stat() -> Dict[str, Tuple[int, int]]:
    """
    解析 /proc/stat，返回 {cpu_label: (idle, total)}.
    cpu_label 包含 "cpu" (总计) 与 "cpu0"..."cpuN".
    """
    results: Dict[str, Tuple[int, int]] = {}
    try:
        with open(CPU_STAT_PATH, "r", encoding="utf-8") as f:
            for line in f:
                if not line.startswith("cpu"):
                    break
                parts = line.strip().split()
                if len(parts) < 5:
                    continue
                label = parts[0]
                values = list(map(int, parts[1:]))
                idle = values[3] + values[4] if len(values) > 4 else values[3]
                total = sum(values)
                results[label] = (idle, total)
    except (OSError, ValueError) as exc:
        rospy.logwarn_throttle(10.0, "读取 %s 失败: %s", CPU_STAT_PATH, exc)
    return results


def _read_sysfs_cpu_freq(core_idx: int) -> float:
    """
    读取单个核心的实时频率（MHz），优先使用 sysfs 接口。
    返回值为 MHz；若失败则返回 0。
    """
    for entry in ("scaling_cur_freq", "cpuinfo_cur_freq"):
        path = SYSFS_CPU_PATH_TEMPLATE.format(core=core_idx, entry=entry)
        try:
            with open(path, "r", encoding="utf-8") as f:
                content = f.read().strip()
                if not content:
                    continue
                # sysfs 返回 kHz，转换为 MHz
                khz = float(content)
                if khz > 0:
                    return khz / 1000.0
        except (OSError, ValueError):
            continue
    return 0.0


def _read_cpu_freq_mhz(num_cores: int) -> List[float]:
    """
    获取每个核心当前的 MHz，长度与核心数一致。
    优先使用 sysfs 接口，若全部失败则回退到 /proc/cpuinfo。
    """
    freqs: List[float] = [0.0] * num_cores
    # 首先尝试 sysfs
    sysfs_success = False
    for idx in range(num_cores):
        freq = _read_sysfs_cpu_freq(idx)
        if freq > 0.0:
            sysfs_success = True
        freqs[idx] = freq

    if sysfs_success:
        return freqs

    # 回退方案：解析 /proc/cpuinfo
    try:
        with open(CPU_INFO_PATH, "r", encoding="utf-8") as f:
            current_core = -1
            for line in f:
                line = line.strip()
                if line.startswith("processor"):
                    try:
                        current_core = int(line.split(":")[1])
                    except (IndexError, ValueError):
                        current_core = -1
                elif current_core >= 0 and line.startswith("cpu MHz"):
                    try:
                        mhz = float(line.split(":")[1].strip())
                        if current_core < num_cores:
                            freqs[current_core] = mhz
                    except (IndexError, ValueError):
                        pass
    except OSError as exc:
        rospy.logwarn_throttle(10.0, "读取 %s 失败: %s", CPU_INFO_PATH, exc)
    return freqs


def _read_mem_usage_percent() -> float:
    """
    解析 /proc/meminfo，返回内存使用率（百分比）。
    """
    mem_total = None
    mem_available = None
    try:
        with open(MEM_INFO_PATH, "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    mem_total = float(line.split()[1])
                elif line.startswith("MemAvailable:"):
                    mem_available = float(line.split()[1])
                if mem_total is not None and mem_available is not None:
                    break
    except (OSError, ValueError) as exc:
        rospy.logwarn_throttle(10.0, "读取 %s 失败: %s", MEM_INFO_PATH, exc)
        return 0.0

    if not mem_total:
        return 0.0

    if mem_available is None:
        # 回退方案：如果缺少 MemAvailable，使用 MemFree 估算
        try:
            with open(MEM_INFO_PATH, "r", encoding="utf-8") as f:
                for line in f:
                    if line.startswith("MemFree:"):
                        mem_available = float(line.split()[1])
                        break
        except (OSError, ValueError):
            pass

    if mem_available is None:
        mem_available = 0.0

    mem_used = max(mem_total - mem_available, 0.0)
    return (mem_used / mem_total) * 100.0


class CpuStatusPublisher:
    def __init__(self) -> None:
        self.publisher = rospy.Publisher("cpu_status", CpuStatus, queue_size=10)
        self.prev_stats: Dict[str, Tuple[int, int]] = {}
        
        # 订阅 /mavros/state 话题以获取 mode
        self.mavros_state_subscriber = rospy.Subscriber(
            "/mavros/state",
            State,
            self._mavros_state_callback,
            queue_size=1
        )
        
        # 当前 mode 数字值，初始化为 0
        self.current_mode_number = 0
        
        rospy.loginfo("已订阅 /mavros/state 话题以获取 mode 信息")
    
    def _mavros_state_callback(self, msg: State) -> None:
        """
        mavros state 消息的回调函数，更新当前的 mode 数字值
        
        Args:
            msg: mavros_msgs.msg.State 消息
        """
        # 获取 mode 字段
        mode = msg.mode if hasattr(msg, 'mode') else ""
        
        # 转换为数字并更新
        self.current_mode_number = _mode_to_number(mode)

    def _compute_cpu_usage(self, label: str, current: Dict[str, Tuple[int, int]]) -> float:
        """
        根据上一次与当前的 idle/total 计算 CPU 使用率（百分比）。
        """
        prev = self.prev_stats.get(label)
        now = current.get(label)
        if prev is None or now is None:
            return 0.0

        prev_idle, prev_total = prev
        idle, total = now
        idle_delta = idle - prev_idle
        total_delta = total - prev_total
        if total_delta <= 0:
            return 0.0
        usage = (1.0 - float(idle_delta) / float(total_delta)) * 100.0
        usage = max(0.0, min(usage, 100.0))
        return usage

    def spin(self) -> None:
        rate = rospy.Rate(PUBLISH_RATE_HZ)
        while not rospy.is_shutdown():
            current_stats = _read_cpu_stat()

            total_usage = self._compute_cpu_usage("cpu", current_stats)

            # 获取核心数量（不包括总计行）
            core_labels = sorted([k for k in current_stats.keys() if k.startswith("cpu") and len(k) > 3])
            num_cores = len(core_labels)

            core_usage: List[float] = [0.0] * EXPECTED_CORES
            for idx, label in enumerate(core_labels):
                if idx >= EXPECTED_CORES:
                    break
                core_usage[idx] = self._compute_cpu_usage(label, current_stats)

            core_freqs: List[float] = [0.0] * EXPECTED_CORES
            if num_cores > 0:
                freqs = _read_cpu_freq_mhz(num_cores)
                for idx, mhz in enumerate(freqs):
                    if idx >= EXPECTED_CORES:
                        break
                    core_freqs[idx] = mhz

            if core_freqs and any(freq > 0.0 for freq in core_freqs):
                total_freq = sum(freq for freq in core_freqs if freq > 0.0) / \
                    max(1, len([freq for freq in core_freqs if freq > 0.0]))
            else:
                total_freq = 0.0

            mem_usage = _read_mem_usage_percent()

            msg = CpuStatus()
            msg.cpu_total_usage_percent = total_usage
            msg.cpu_total_frequency_mhz = total_freq
            msg.mem_total_usage_percent = mem_usage
            msg.cpu_core_usage_percent = core_usage
            msg.cpu_core_frequency_mhz = core_freqs
            msg.mode = self.current_mode_number

            self.publisher.publish(msg)

            self.prev_stats = current_stats
            rate.sleep()


def main() -> None:
    rospy.init_node("cpu_status_publisher")
    publisher = CpuStatusPublisher()
    # 先采集一次初值，避免第一帧 usage 恒为 0
    publisher.prev_stats = _read_cpu_stat()
    try:
        # 与 Rate.start() 对齐
        time.sleep(1.0 / PUBLISH_RATE_HZ)
    except Exception:
        pass
    publisher.spin()


if __name__ == "__main__":
    main()

