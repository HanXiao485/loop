初始版本，跟move_base仿真进行测试完成，能够正常进行探索和结束探索。
使用方法：
启动explore功能包下的py节点kill_node，启动命令为：rosrun explore_lite kill_node.py
发布探索话题，便会自动进行探索，结束后自动kill探索节点，话题发布命令为：
rostopic pub -1 /start_explore std_msgs/Bool "data: true"