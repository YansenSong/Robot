"""Train the project-local NeuPAN DUNE for the TurtleBot4 footprint."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import random
import sys
import time

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'third_party/NeuPAN'))
import numpy as np
import torch
import yaml
import neupan
from neupan import configuration
from neupan.blocks import DUNETrain, ObsPointNet
from neupan.robot.robot import robot


class ProgressTrainer(DUNETrain):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.generated = 0
        self.batches = {}
        self.epoch_number = -1
        self.best_loss = float('inf')
        self.best_epoch = None
        self.started = time.monotonic()

    def process_data(self, point):
        result = super().process_data(point)
        self.generated += 1
        if self.generated % 10000 == 0:
            print(f'DATA {self.generated} samples generated in {time.monotonic()-self.started:.1f}s', flush=True)
        return result

    def train_one_epoch(self, loader, validate=False):
        # DUNETrain uses fixed, unshuffled batches for both splits.
        if loader not in self.batches:
            self.batches[loader] = list(loader)
        loader = self.batches[loader]
        with torch.set_grad_enabled(not validate):
            losses = super().train_one_epoch(loader, validate)
        if not validate:
            self.epoch_number += 1
            if self.epoch_number % 100 == 0:
                print(f'TRAIN epoch={self.epoch_number} elapsed={time.monotonic()-self.started:.1f}s loss={sum(losses):.6g}', flush=True)
        elif sum(losses) < self.best_loss:
            self.best_loss = sum(losses)
            self.best_epoch = self.epoch_number
            torch.save({k:v.detach().cpu() for k,v in self.model.state_dict().items()}, Path(self.checkpoint_path)/'model_best.pth')
        return losses


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--device', choices=['cpu','cuda'], default='cuda')
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('dune_train_turtlebot4.yaml'))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--epochs', type=int)
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    runtime = yaml.safe_load((ROOT/'src/control/neupan_ros2/config/robots/turtlebot4/planner.yaml').read_text())
    for key in ['kinematics','length','width']:
        if config['robot'][key] != runtime['robot'][key]:
            raise ValueError(f'Training and runtime geometry disagree: {key}')
    if args.device == 'cuda' and not torch.cuda.is_available():
        raise RuntimeError('CUDA unavailable; select --device cpu explicitly')
    random.seed(42); np.random.seed(42); torch.manual_seed(42)
    if torch.cuda.is_available(): torch.cuda.manual_seed_all(42)
    torch.set_num_threads(4)
    configuration.device = torch.device(args.device)
    geometry = robot(**config['robot'])
    model = ObsPointNet(2, geometry.G.shape[0]).to(configuration.device)
    output = args.output or ROOT/'training/neupan/turtlebot4'/datetime.now().strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    config['device'] = args.device
    if args.epochs is not None: config['train']['epoch'] = args.epochs
    (output/'config.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    print(f'LOCAL_NEUPAN={neupan.__file__}\nOUTPUT={output}\nDEVICE={configuration.device}',flush=True)
    trainer = ProgressTrainer(model, configuration.np_to_tensor(geometry.G), configuration.np_to_tensor(geometry.h), str(output))
    final = trainer.start(**config['train'])
    metadata = {'seed':42,'device':args.device,'torch':torch.__version__,'local_neupan':str(Path(neupan.__file__).relative_to(ROOT)),
                'robot':config['robot'],'train':config['train'],'best_epoch':trainer.best_epoch,'best_validation_loss':trainer.best_loss,
                'elapsed_seconds':time.monotonic()-trainer.started,'final_checkpoint':str(Path(final).name)}
    (output/'training_summary.json').write_text(json.dumps(metadata,indent=2)+'\n')
    # Deployment checkpoints contain weights only and load on CPU without CUDA.
    for name in ['model_best.pth',Path(final).name]:
        state = torch.load(output/name,map_location='cpu',weights_only=True)
        torch.save(state,output/name)
    print('TRAINING_COMPLETE',json.dumps(metadata),flush=True)

if __name__ == '__main__': main()
