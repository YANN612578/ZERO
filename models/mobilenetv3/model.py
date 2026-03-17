import torch
import torch.nn as nn
from torchvision import models

class colorClassifierMobilenetV3(nn.Module):
    def __init__(self, classes = 12, preTrained = True):
        super().__init__()
        
        if preTrained:
            #直接把模型干成官方训练好的， 最推荐的参数
            self.backbone = models.mobilenet_v3_small(weight = models.MobileNet_V3_Small_Weights.DEFAULT )
        else:
            self.backbone = models.mobilenet_v3_small(weight = None)
        
        #取原分类器的输入维度
        in_features = self.backbone.classifier[-1].in_features
        self.backbone.classifier[-1] = nn.Linear(in_features, classes)
       
    #表示前向传播， 输入一张图片， 让他在网络里面走一遍 
    def forward(self, data):
        return self.backbone(data)
    
            
    