#!/usr/bin/env python3
"""Simplified BC training for grasp dataset."""
import torch
import torch.nn as nn
import torch.optim as optim
from torch.utils.data import DataLoader, random_split
from torchvision.models import resnet18
import yaml
from pathlib import Path
from tqdm import tqdm
import json

from dataset import ConvertedGraspDataset


class SimpleBCPolicy(nn.Module):
    """Simple BC policy with ResNet18 encoder."""
    
    def __init__(self, action_dim=4, horizon=8, hidden_dim=256):
        super().__init__()
        self.action_dim = action_dim
        self.horizon = horizon
        
        # ResNet18 encoder (pretrained on ImageNet)
        resnet = resnet18(pretrained=True)
        self.encoder = nn.Sequential(*list(resnet.children())[:-1])
        
        # Action predictor
        self.action_head = nn.Sequential(
            nn.Linear(512, hidden_dim),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(hidden_dim, hidden_dim),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(hidden_dim, action_dim * horizon)
        )
    
    def forward(self, obs):
        # Encode image
        x = self.encoder(obs['image'])  # [B, 512, 1, 1]
        x = x.view(x.size(0), -1)  # [B, 512]
        
        # Predict actions
        actions = self.action_head(x)  # [B, action_dim * horizon]
        actions = actions.view(-1, self.horizon, self.action_dim)  # [B, H, A]
        
        return actions


def train_epoch(model, dataloader, optimizer, criterion, device):
    model.train()
    total_loss = 0
    
    for batch in tqdm(dataloader, desc='Training'):
        obs = {k: v.to(device) for k, v in batch['obs'].items()}
        actions_gt = batch['action'].to(device)
        
        # Forward
        actions_pred = model(obs)
        loss = criterion(actions_pred, actions_gt)
        
        # Backward
        optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), 10.0)
        optimizer.step()
        
        total_loss += loss.item()
    
    return total_loss / len(dataloader)


def eval_epoch(model, dataloader, criterion, device):
    model.eval()
    total_loss = 0
    
    with torch.no_grad():
        for batch in dataloader:
            obs = {k: v.to(device) for k, v in batch['obs'].items()}
            actions_gt = batch['action'].to(device)
            
            actions_pred = model(obs)
            loss = criterion(actions_pred, actions_gt)
            
            total_loss += loss.item()
    
    return total_loss / len(dataloader)


def main():
    # Load config
    with open('train_config.yaml') as f:
        config = yaml.safe_load(f)
    
    print("=== Configuration ===")
    print(json.dumps(config, indent=2))
    
    # Device
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f"\nDevice: {device}")
    
    # Dataset
    print("\n=== Loading Dataset ===")
    dataset = ConvertedGraspDataset(
        config['dataset']['path'],
        horizon=config['dataset']['horizon'],
        image_size=tuple(config['dataset']['image_size'])
    )
    
    # Split
    train_size = int(config['dataset']['train_ratio'] * len(dataset))
    val_size = len(dataset) - train_size
    train_dataset, val_dataset = random_split(dataset, [train_size, val_size])
    
    print(f"Train: {len(train_dataset)}, Val: {len(val_dataset)}")
    
    # DataLoader
    train_loader = DataLoader(
        train_dataset,
        batch_size=config['training']['batch_size'],
        shuffle=True,
        num_workers=config['training']['num_workers'],
        pin_memory=True
    )
    
    val_loader = DataLoader(
        val_dataset,
        batch_size=config['training']['batch_size'],
        shuffle=False,
        num_workers=config['training']['num_workers'],
        pin_memory=True
    )
    
    # Model
    print("\n=== Building Model ===")
    model = SimpleBCPolicy(
        action_dim=config['model']['action_dim'],
        horizon=config['dataset']['horizon'],
        hidden_dim=config['model']['hidden_dim']
    ).to(device)
    
    print(f"Model parameters: {sum(p.numel() for p in model.parameters()):,}")
    
    # Optimizer
    optimizer = optim.Adam(
        model.parameters(),
        lr=config['training']['learning_rate'],
        weight_decay=config['training']['weight_decay']
    )
    
    # Scheduler
    scheduler = optim.lr_scheduler.CosineAnnealingLR(
        optimizer,
        T_max=config['training']['num_epochs']
    )
    
    # Loss
    criterion = nn.MSELoss()
    
    # Training loop
    print("\n=== Training ===")
    best_val_loss = float('inf')
    output_dir = Path('outputs')
    output_dir.mkdir(exist_ok=True)
    
    for epoch in range(config['training']['num_epochs']):
        train_loss = train_epoch(model, train_loader, optimizer, criterion, device)
        
        if (epoch + 1) % config['training']['eval_freq'] == 0:
            val_loss = eval_epoch(model, val_loader, criterion, device)
            print(f"Epoch {epoch+1}/{config['training']['num_epochs']}: "
                  f"Train Loss: {train_loss:.4f}, Val Loss: {val_loss:.4f}")
            
            # Save best
            if val_loss < best_val_loss:
                best_val_loss = val_loss
                torch.save({
                    'epoch': epoch,
                    'model_state_dict': model.state_dict(),
                    'optimizer_state_dict': optimizer.state_dict(),
                    'train_loss': train_loss,
                    'val_loss': val_loss,
                }, output_dir / 'best_model.pth')
                print(f"  ✓ Saved best model (val_loss: {val_loss:.4f})")
        else:
            print(f"Epoch {epoch+1}/{config['training']['num_epochs']}: "
                  f"Train Loss: {train_loss:.4f}")
        
        # Save checkpoint
        if (epoch + 1) % config['training']['save_freq'] == 0:
            torch.save({
                'epoch': epoch,
                'model_state_dict': model.state_dict(),
                'optimizer_state_dict': optimizer.state_dict(),
                'train_loss': train_loss,
            }, output_dir / f'checkpoint_epoch_{epoch+1}.pth')
        
        scheduler.step()
    
    print("\n=== Training Complete ===")
    print(f"Best validation loss: {best_val_loss:.4f}")
    print(f"Model saved to: {output_dir / 'best_model.pth'}")


if __name__ == '__main__':
    main()
