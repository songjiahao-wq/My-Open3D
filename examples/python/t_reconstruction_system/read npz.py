# -*- coding: utf-8 -*-
# @Time    : 2024/12/12 11:00
# @Author  : sjh
# @Site    : 
# @File    : read npz.py
# @Comment :
import numpy as np

# 读取 .npz 文件
data = np.load('output.npz')

# 查看文件中的键
print("Keys in the .npz file:", data.files)
# 访问具体的数据
# for key in data.files:
#     print(f"Data under key '{key}':\n{data[key]}")
