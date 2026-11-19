#!/usr/bin/env python3
"""Custom dataset for converted diffusion_grasp episodes."""
import json
import numpy as np
from pathlib import Path
from torch.utils.data import Dataset
from PIL import Image

class ConvertedGraspDataset(Dataset):
    """Load converted episodes (steps.jsonl format)."""
    
    def __init__(self, data_root, horizon=8, image_size=(224, 224)):
        self.data_root = Path(data_root).expanduser()
        self.horizon = horizon
        self.image_size = image_size
        
        # Find all successful episodes
        self.episodes = []
        for ep_dir in sorted(self.data_root.rglob('ep_*')):
            steps_file = ep_dir / 'steps.jsonl'
            label_file = ep_dir / 'label.json'
            
            if not steps_file.exists():
                continue
            
            # Skip failed episodes
            if label_file.exists():
                try:
                    label = json.loads(label_file.read_text())
                    if not label.get('success', False):
                        continue
                except:
                    pass
            
            # Load steps
            steps = []
            for line in steps_file.read_text().strip().split('\n'):
                try:
                    steps.append(json.loads(line))
                except:
                    pass
            
            if len(steps) >= horizon:
                self.episodes.append({'dir': ep_dir, 'steps': steps})
        
        print(f"Loaded {len(self.episodes)} successful episodes")
        if len(self.episodes) == 0:
            raise ValueError(f"No valid episodes found in {data_root}")
    
    def __len__(self):
        return sum(max(0, len(ep['steps']) - self.horizon) for ep in self.episodes)
    
    def __getitem__(self, idx):
        # Find episode and start index
        for ep in self.episodes:
            n = max(0, len(ep['steps']) - self.horizon)
            if idx < n:
                start_idx = idx
                break
            idx -= n
        
        # Get current observation
        obs_step = ep['steps'][start_idx]
        
        # Load and resize image
        img_path = ep['dir'] / 'frames' / obs_step['frame']
        image = Image.open(img_path).convert('RGB').resize(self.image_size)
        image = np.array(image, dtype=np.float32) / 255.0
        image = image.transpose(2, 0, 1)  # HWC -> CHW
        
        # Extract action sequence (horizon steps)
        actions = []
        for i in range(start_idx, min(start_idx + self.horizon, len(ep['steps']))):
            step = ep['steps'][i]
            act = step.get('action', {})
            if act is None:
                act = {}
            
            # 4-axis action: ID3, ID5, ID6, ID1
            actions.append([
                float(act.get('3', 0)),
                float(act.get('5', 0)),
                float(act.get('6', 0)),
                float(act.get('1', 0)),
            ])
        
        # Pad if needed
        while len(actions) < self.horizon:
            actions.append([0.0, 0.0, 0.0, 0.0])
        
        actions = np.array(actions, dtype=np.float32)
        
        return {
            'obs': {'image': image},
            'action': actions,
        }
