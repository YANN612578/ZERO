import torch
from torch.export import Dim
import torch.nn as nn
import torch.optim as optim
from torch.optim import optimizer
from model import colorClassifierMobilenetV3

#选择用什么设备跑代码， 选显卡
device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

#定义模型
model = colorClassifierMobilenetV3(classes = 12, preTrained = True)
model = model.to(device)#用什么设备跑

#定义损失函数
criterion = nn.CrossEntropyLoss()

#定义优化器
optimizer = optim.Adam(model.parameters(), lr = 1e-3)

#模型模式， 分为train和eval
model.train()

for epoch in range(5):
    print(f"====Epoch{epoch}=====")
    for batch_idx in range(10):
        #虚拟数据(batch Size, channels, height, width)
        img = torch.randn(8, 3, 224, 224).to(device)
        labels = torch.randint(0,12,(8,)).to(device)
        #随机生成0-11的标签， 生成8个

        #核心训练模块
        outputs = model(img)

        #计算loss
        loss = criterion(outputs, labels)

        #清空前一个batch的梯度
        optimizer.zero_grad()

        #反向传播
        loss.backward()

        #优化模型更新参数
        optimizer.step()
        
        preds = outputs.argmax(dim = 1)#输出分数最高的那个标签
        correct = (preds ==labels).sum().item()#一批里面预测对了几张
        total = labels.size(0)
        total = labels.size(0)
        correct_rate = correct/total
        
        print(f"Batch: {batch_idx}, loss = {loss.item(): .4f}")

