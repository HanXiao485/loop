#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import csv
import os
from datetime import datetime
import threading
import importlib


class TopicRecorder:
    """ROS话题录制器，将话题数据保存为CSV文件"""
    
    def __init__(self):
        rospy.init_node('topic_csv_recorder', anonymous=True)
        
        # 从参数服务器读取配置
        self.topics_config = rospy.get_param('~topics', [])
        
        if not self.topics_config:
            rospy.logerr("No topics configured! Please check your config file.")
            return
        
        # 创建数据目录
        self.base_dir = os.path.expanduser("~/data/log")
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_dir = os.path.join(self.base_dir, timestamp)
        
        if not os.path.exists(self.log_dir):
            os.makedirs(self.log_dir)
            rospy.loginfo(f"Created log directory: {self.log_dir}")
        
        # 存储CSV文件句柄和写入器
        self.csv_files = {}
        self.csv_writers = {}
        self.locks = {}
        self.headers_written = {}
        
        # 订阅话题
        self.subscribers = []
        self.setup_subscribers()
        
        rospy.loginfo("Topic CSV Recorder initialized successfully!")
        rospy.loginfo(f"Recording {len(self.topics_config)} topics to: {self.log_dir}")
    
    def setup_subscribers(self):
        """设置所有话题的订阅器"""
        for topic_config in self.topics_config:
            topic_name = topic_config.get('name')
            msg_type = topic_config.get('type')
            
            if not topic_name or not msg_type:
                rospy.logwarn(f"Invalid topic config: {topic_config}")
                continue
            
            try:
                # 动态导入消息类型
                msg_class = self.import_message_type(msg_type)
                
                # 创建CSV文件
                csv_filename = self.get_csv_filename(topic_name)
                csv_path = os.path.join(self.log_dir, csv_filename)
                
                # 打开CSV文件
                csv_file = open(csv_path, 'w', newline='')
                self.csv_files[topic_name] = csv_file
                self.csv_writers[topic_name] = csv.writer(csv_file)
                self.locks[topic_name] = threading.Lock()
                self.headers_written[topic_name] = False
                
                # 订阅话题
                sub = rospy.Subscriber(
                    topic_name,
                    msg_class,
                    self.topic_callback,
                    callback_args=topic_name
                )
                self.subscribers.append(sub)
                
                rospy.loginfo(f"Subscribed to {topic_name} [{msg_type}] -> {csv_filename}")
                
            except Exception as e:
                rospy.logerr(f"Failed to setup subscriber for {topic_name}: {e}")
    
    def import_message_type(self, msg_type_str):
        """动态导入ROS消息类型
        
        Args:
            msg_type_str: 消息类型字符串，如 'geometry_msgs/PoseStamped'
        
        Returns:
            消息类
        """
        parts = msg_type_str.split('/')
        if len(parts) != 2:
            raise ValueError(f"Invalid message type format: {msg_type_str}")
        
        package_name = parts[0]
        message_name = parts[1]
        
        # 导入消息包
        msg_module = importlib.import_module(f"{package_name}.msg")
        msg_class = getattr(msg_module, message_name)
        
        return msg_class
    
    def get_csv_filename(self, topic_name):
        """根据话题名生成CSV文件名
        
        Args:
            topic_name: 话题名，如 '/mavros/setpoint_position/local'
        
        Returns:
            CSV文件名
        """
        # 移除开头的斜杠，将其他斜杠替换为下划线
        filename = topic_name.lstrip('/').replace('/', '_')
        return f"{filename}.csv"
    
    def topic_callback(self, msg, topic_name):
        """话题回调函数
        
        Args:
            msg: ROS消息
            topic_name: 话题名称
        """
        try:
            with self.locks[topic_name]:
                # 将消息转换为字典
                data = self.msg_to_dict(msg)
                
                # 添加时间戳
                timestamp = rospy.Time.now().to_sec()
                data_with_time = {'timestamp': timestamp}
                data_with_time.update(data)
                
                # 如果还没有写入表头，先写入表头
                if not self.headers_written[topic_name]:
                    header = list(data_with_time.keys())
                    self.csv_writers[topic_name].writerow(header)
                    self.headers_written[topic_name] = True
                
                # 写入数据行
                values = list(data_with_time.values())
                self.csv_writers[topic_name].writerow(values)
                self.csv_files[topic_name].flush()
                
        except Exception as e:
            rospy.logerr(f"Error processing message from {topic_name}: {e}")
    
    def msg_to_dict(self, msg, prefix=''):
        """递归地将ROS消息转换为扁平化的字典
        
        Args:
            msg: ROS消息
            prefix: 字段名前缀
        
        Returns:
            字典
        """
        result = {}
        
        # 获取消息的所有字段
        slots = msg.__slots__
        
        for slot in slots:
            value = getattr(msg, slot)
            key = f"{prefix}{slot}" if prefix else slot
            
            # 如果是基本类型，直接添加
            if isinstance(value, (int, float, str, bool)):
                result[key] = value
            
            # 如果是列表
            elif isinstance(value, (list, tuple)):
                if len(value) > 0:
                    # 如果列表元素是基本类型
                    if isinstance(value[0], (int, float, str, bool)):
                        for i, v in enumerate(value):
                            result[f"{key}_{i}"] = v
                    # 如果列表元素是消息类型
                    else:
                        for i, v in enumerate(value):
                            sub_dict = self.msg_to_dict(v, f"{key}_{i}_")
                            result.update(sub_dict)
            
            # 如果是嵌套的消息类型
            elif hasattr(value, '__slots__'):
                sub_dict = self.msg_to_dict(value, f"{key}_")
                result.update(sub_dict)
            
            # 其他类型尝试直接转换为字符串
            else:
                result[key] = str(value)
        
        return result
    
    def cleanup(self):
        """清理资源"""
        rospy.loginfo("Cleaning up and closing CSV files...")
        
        # 关闭所有CSV文件
        for topic_name, csv_file in self.csv_files.items():
            try:
                csv_file.close()
                rospy.loginfo(f"Closed CSV file for {topic_name}")
            except Exception as e:
                rospy.logerr(f"Error closing CSV file for {topic_name}: {e}")
        
        rospy.loginfo("Topic CSV Recorder shutdown complete!")
    
    def run(self):
        """运行录制器"""
        rospy.on_shutdown(self.cleanup)
        rospy.spin()


def main():
    try:
        recorder = TopicRecorder()
        recorder.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Fatal error: {e}")
        import traceback
        traceback.print_exc()


if __name__ == '__main__':
    main()

