import torch
import torch.nn as nn
import torch.optim as optim

from torchvision import datasets, transforms
from torch.utils.data import DataLoader

from model import colorClassifierMobilenetV3

def train_one_epoch(model, train_loader, criterion, optimizer, device):
    model.train()
    
    total_loss = 0.0
    total_correct = 0
    total_sample = 0
    
    for batch_idx, (images, labels) in enumerate(train_loader):
        images = images.to(device)
        labels = labels.to(device)
        
        outputs = model(images)
        loss = criterion(outputs, labels)
        
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        
        pred = outputs.argmax(dim = 1)
        correct = (pred == labels).sum().item()
        
        total_loss += loss.item()
        total_correct += correct
        
        total_sample += labels.size(0)
        
    epoch_loss = total_loss / len(train_loader)
    epoch_acc = total_correct / total_sample
        
    
    return epoch_loss, epoch_acc

def main():
    
    #定义图像预处理
    train_transform = transforms.Compose([
        transforms.Resize(224, 224),#重新整理大小喂给模型， mobilenetv3喜欢224x224
        transforms.ToTensor(),#转成tensor格式
    ])
    
    train_dataset = datasets.ImageFolder(
        root = "./data/train",  #数据集位置
        transform=train_transform   #图片处理方式
    )#ImageFolder会给每个类自动编号的
    
    train_loader = DataLoader(
        train_dataset,#从哪个数据集来
        batch_size= 16,
        shuffle= True,#是否打乱
        num_workers= 0#调用子进程
    )#DataLoader自己会打包很多batch的
    
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    
    model = colorClassifierMobilenetV3(classes = 12, preTrained = True)
    model = model.to(device)
    
    criterion = nn.CrossEntropyLoss()
    optimizer = optim.Adam(model.parameters(), lr = 1e-3)
    
    print("class_to_idx:", train_dataset.class_to_idx)
    print("classes:", train_dataset.classes)

    
    for epoch in range(50):
        print(f"=====Epoch{epoch}=======")
        epoch_loss, epoch_acc = train_one_epoch(model, train_loader, criterion, optimizer, device)
        
        print(f"Epoch:{epoch}: loss = {epoch_loss: .4f}, accuracy = {epoch_acc: .4f}")


if __name__== "main":
    main()