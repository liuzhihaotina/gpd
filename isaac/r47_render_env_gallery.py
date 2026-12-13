#!/usr/bin/env python3
"""把 r46 抽到的 K 个环境状态逐个渲染成特写，输出 gallery 图。"""
import argparse, math, os, sys
from isaaclab.app import add_launcher_args, launch_simulation
parser = argparse.ArgumentParser()
parser.add_argument("--samples", default="/root/autodl-tmp/isaac_smoke/env_samples.npz")
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/fix3_tex_silver.usdc")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/gallery")
add_launcher_args(parser)
args_cli = parser.parse_args()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg
import numpy as np, torch, isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg

CP=(0.62,-0.48,0.34); CT=(0.14,0.0,0.05)
def lookat(pos,tgt,up=(0,0,1)):
    f=np.array(tgt,float)-np.array(pos,float); f/=np.linalg.norm(f)
    y=np.cross(np.array(up,float),f); y/=np.linalg.norm(y); z=np.cross(f,y)
    R=np.stack([f,y,z],axis=1); tr=R[0,0]+R[1,1]+R[2,2]; s=math.sqrt(tr+1)*2
    return ((R[2,1]-R[1,2])/s,(R[0,2]-R[2,0])/s,(R[1,0]-R[0,1])/s,0.25*s)

@configclass
class GalScene(LiftSceneCfg):
    cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/GalCam",
        offset=CameraCfg.OffsetCfg(pos=CP, rot=lookat(CP,CT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=24.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02,10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)

@configclass
class GalCfg(LiftEnvCfg):
    scene: GalScene = GalScene(num_envs=1, env_spacing=1.0, replicate_physics=True)

d=np.load(args_cli.samples)
Q=d["joints"]; CUBE=d["cube"]; ids=d["env_ids"]
with launch_simulation(GalCfg().sim, args_cli):
    cfg=GalCfg(); cfg.scene.num_envs=1; cfg.episode_length_s=600.0
    cfg.scene.robot.spawn.usd_path=args_cli.usd
    try: cfg.scene.cube.spawn.visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85,0.08,0.08))
    except Exception: pass
    env=ManagerBasedRLEnv(cfg)
    robot=env.scene["robot"]; cube=env.scene["cube"]; cam=env.scene["cam"]
    from PIL import Image
    os.makedirs(args_cli.out, exist_ok=True)
    for k in range(len(Q)):
        env.reset()
        jid=list(range(robot.num_joints))
        pos=torch.tensor(Q[k],dtype=torch.float32,device=env.device).unsqueeze(0)
        robot.write_joint_state_to_sim_index(position=pos, velocity=torch.zeros_like(pos), joint_ids=jid)
        robot.set_joint_position_target_index(target=pos, joint_ids=jid)
        # 方块放到该 env 原本位置（相对 base 的偏移）
        cp=torch.tensor(CUBE[k],dtype=torch.float32,device=env.device).unsqueeze(0)
        root=torch.cat([cp, torch.tensor([[1.,0,0,0]],device=env.device), torch.zeros(1,6,device=env.device)],1)
        cube.write_root_state_to_sim(root)
        for _ in range(8):
            robot.write_data_to_sim(); env.sim.step(); robot.update(env.sim.cfg.dt)
        cam.update(env.sim.cfg.dt)
        fr=cam.data.output["rgb"][0,...,:3].cpu().numpy().astype("uint8")
        Image.fromarray(fr).save(os.path.join(args_cli.out,f"env{int(ids[k]):04d}.png"))
    print("GALLERY_DONE", len(Q), "->", args_cli.out)
    env.close()
