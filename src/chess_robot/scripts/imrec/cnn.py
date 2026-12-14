import os

import torch
import torch.nn as nn
from torch.utils.data import DataLoader, random_split
from torchvision import datasets, models, transforms

BASE_PATH = "/home/mates/onlab/src/chess_robot/scripts/imrec"
DATASET_DIR = os.path.join(BASE_PATH, "dataset")
MODEL_SAVE_PATH = os.path.join(BASE_PATH, "chess_brain.pth")


class ChessResNet(nn.Module):
    def __init__(self, num_classes=13):
        super().__init__()
        self.model = models.resnet18(weights=models.ResNet18_Weights.DEFAULT)
        self.model.fc = nn.Linear(self.model.fc.in_features, num_classes)

    def forward(self, x):
        return self.model(x)


def main():
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    transform = transforms.Compose(
        [
            transforms.Resize((64, 64)),
            transforms.ColorJitter(0.2, 0.2),
            transforms.ToTensor(),
            transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
        ]
    )
    dataset = datasets.ImageFolder(DATASET_DIR, transform=transform)
    train_size = int(0.8 * len(dataset))
    train_ds, val_ds = random_split(dataset, [train_size, len(dataset) - train_size])
    train_loader = DataLoader(train_ds, batch_size=64, shuffle=True, num_workers=4)
    val_loader = DataLoader(val_ds, batch_size=64, num_workers=4)
    model = ChessResNet(len(dataset.classes)).to(device)

    weights = torch.ones(len(dataset.classes), device=device)
    if "empty" in dataset.classes:
        weights[dataset.classes.index("empty")] = 2.0
    criterion = nn.CrossEntropyLoss(weight=weights, label_smoothing=0.1)
    optimizer = torch.optim.Adam(model.parameters(), lr=1e-3, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.StepLR(optimizer, step_size=15, gamma=0.1)
    best_loss, patience, no_improve = float("inf"), 7, 0

    for epoch in range(50):
        model.train()
        for imgs, labels in train_loader:
            imgs, labels = imgs.to(device), labels.to(device)
            optimizer.zero_grad()
            loss = criterion(model(imgs), labels)
            loss.backward()
            optimizer.step()

        model.eval()
        with torch.no_grad():
            val_loss = sum(
                criterion(model(imgs.to(device)), labels.to(device)).item()
                for imgs, labels in val_loader
            ) / len(val_loader)
        scheduler.step()
        print(f"Epoch {epoch + 1} | Val Loss: {val_loss:.4f}")

        if val_loss < best_loss:
            best_loss, no_improve = val_loss, 0
            torch.save(
                {"model_state": model.state_dict(), "classes": dataset.classes},
                MODEL_SAVE_PATH,
            )
        else:
            no_improve += 1
            if no_improve >= patience:
                print("Early stopping.")
                break


if __name__ == "__main__":
    main()