"""Independent analytic rectangle-distance check for a trained DUNE checkpoint."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'third_party/NeuPAN'))
import numpy as np
import torch
import yaml
from neupan.blocks import ObsPointNet
from neupan.robot.robot import robot


def evaluate(checkpoint, config_path):
    config=yaml.safe_load(Path(config_path).read_text())
    geometry=robot(**config['robot'])
    model=ObsPointNet(2,geometry.G.shape[0])
    model.load_state_dict(torch.load(checkpoint,map_location='cpu',weights_only=True))
    model.eval();torch.set_num_threads(4)
    rng=np.random.default_rng(20261026)
    grid=np.linspace(-1.2,1.2,241)
    x,y=np.meshgrid(grid,grid)
    near=np.column_stack([x.ravel(),y.ravel()])
    far=rng.uniform(-6,6,(10000,2))
    points=np.vstack([near,far]).astype(np.float32)
    half=np.array([config['robot']['length'],config['robot']['width']])/2
    exact=np.linalg.norm(np.maximum(np.abs(points)-half,0),axis=1)
    G=torch.tensor(geometry.G,dtype=torch.float32)
    h=torch.tensor(geometry.h.ravel(),dtype=torch.float32)
    estimates=[];norms=[]
    with torch.no_grad():
        for part in np.array_split(points,32):
            p=torch.from_numpy(part);mu=model(p)
            estimates.append((mu*(p@G.T-h)).sum(dim=1).numpy())
            norms.append(torch.linalg.vector_norm(mu@G,dim=1).numpy())
    estimate=np.concatenate(estimates);norm=np.concatenate(norms)
    error=estimate-exact
    def metrics(mask):
        e=error[mask]
        return {'count':int(len(e)),'rmse_m':float(np.sqrt(np.mean(e*e))),
                'absolute_error_p95_m':float(np.quantile(np.abs(e),.95)),
                'overestimate_p99_m':float(np.quantile(e,.99)),
                'max_overestimate_m':float(np.max(e))}
    near_mask=(np.arange(len(points))<len(near))&(exact>0)&(exact<=1.0)
    near_metrics=metrics(near_mask)
    far_metrics=metrics(np.arange(len(points))>=len(near))
    finite=bool(np.isfinite(estimate).all() and np.isfinite(norm).all())
    passed=finite and near_metrics['rmse_m']<=.02 and near_metrics['absolute_error_p95_m']<=.05 and near_metrics['overestimate_p99_m']<=.05 and far_metrics['rmse_m']<=.05
    result={'checkpoint':str(checkpoint),'sha256':hashlib.sha256(Path(checkpoint).read_bytes()).hexdigest(),
            'geometry':config['robot'],'reference':'exact unsigned point-to-rectangle distance; zero inside',
            'near_exterior_0_to_1m':near_metrics,'uniform_6m_holdout':far_metrics,
            'inside':metrics(exact==0),'finite':finite,'dual_norm_max':float(norm.max()),
            'dual_norm_p99':float(np.quantile(norm,.99)),
            'passed_distance_checks':bool(passed),
            'thresholds':{'near_rmse_m':.02,'near_p95_abs_m':.05,'near_p99_overestimate_m':.05,'holdout_rmse_m':.05},
            'scope':'Geometry encoder only; not a collision-free navigation certificate.'}
    return result

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('checkpoint',type=Path);parser.add_argument('--config',type=Path,default=Path(__file__).with_name('dune_train_turtlebot4.yaml'));parser.add_argument('--output',type=Path)
    args=parser.parse_args();result=evaluate(args.checkpoint,args.config)
    text=json.dumps(result,indent=2);print(text)
    if args.output:args.output.write_text(text+'\n')
    sys.exit(0 if result['passed_distance_checks'] else 2)
