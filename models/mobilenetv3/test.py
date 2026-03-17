import torch
from model import colorClassifierMobilenetV3

def main():
    model = colorClassifierMobilenetV3(classes = 12, preTrained = True)

    print(model)
    #batch size = 4, 通道数 = 3,高 = 224,宽 = 224, BGR图片
    x = torch.randn(4, 3, 224, 224)

    # 4) 前向传播
    y = model(x)

    # 5) 看输出维度
    print("输出shape:", y.shape)


if __name__ == "__main__":
    main()

