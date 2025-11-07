# -*- coding: utf-8 -*-
# @Time    : 2024/12/17 11:48
# @Author  : sjh
# @Site    : 
# @File    : json2log.py
# @Comment :
import json

# 读取JSON文件
with open(r'E:\project2024\Open3D-main\Open3D\data\1\resize\fragments\fragment_optimized_000.json', 'r') as f:
    data = json.load(f)

# 打开output.log文件以便写入
with open('output.log', 'w') as log_file:
    # 遍历每一帧数据中的边
    for edge in data['edges']:
        source_node = edge['source_node_id']
        target_node = edge['target_node_id']
        transformation_matrix = edge['transformation']

        # 写入节点信息
        log_file.write(f"{source_node} {source_node } {target_node }\n")

        # 写入4x4矩阵
        for i in range(0, 16, 4):
            log_file.write(f"{transformation_matrix[i]:.8f} {transformation_matrix[i+1]:.8f} "
                           f"{transformation_matrix[i+2]:.8f} {transformation_matrix[i+3]:.8f}\n")
        # log_file.write("\n")
