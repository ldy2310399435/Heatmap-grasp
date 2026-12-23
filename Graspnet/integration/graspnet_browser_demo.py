#!/usr/bin/env python3
"""Run the official GraspNet baseline and export browser/PNG visualizations.

This script is perception-only. It does not publish ROS messages or send robot,
gripper, suction, servo, or MoveIt execution commands.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--baseline-dir",
        default="~/third_party/graspnet-baseline",
        help="Path to graspnet-baseline",
    )
    parser.add_argument(
        "--checkpoint-path",
        default="~/models/graspnet/checkpoint-rs.tar",
        help="GraspNet checkpoint",
    )
    parser.add_argument(
        "--data-dir",
        default=None,
        help="Folder containing color.png, depth.png, workspace_mask.png and meta.mat",
    )
    parser.add_argument(
        "--output-dir",
        default="~/graspnet_browser_result",
        help="Output folder",
    )
    parser.add_argument("--num-point", type=int, default=20000)
    parser.add_argument("--num-view", type=int, default=300)
    parser.add_argument("--collision-thresh", type=float, default=0.01)
    parser.add_argument("--voxel-size", type=float, default=0.01)
    parser.add_argument("--top-k", type=int, default=50)
    parser.add_argument("--viewer-points", type=int, default=18000)
    return parser.parse_args()


def expanded(path: str) -> Path:
    return Path(os.path.expanduser(path)).resolve()


def add_baseline_paths(root: Path) -> None:
    for relative in ("", "models", "dataset", "utils", "pointnet2", "knn"):
        sys.path.insert(0, str(root / relative))


def load_scene(data_dir: Path, num_point: int, device):
    import open3d as o3d
    import scipy.io as scio
    import torch
    from PIL import Image
    from data_utils import CameraInfo, create_point_cloud_from_depth_image

    color = np.asarray(Image.open(data_dir / "color.png"), dtype=np.float32) / 255.0
    depth = np.asarray(Image.open(data_dir / "depth.png"))
    workspace_mask = np.asarray(Image.open(data_dir / "workspace_mask.png"))
    meta = scio.loadmat(data_dir / "meta.mat")
    intrinsic = meta["intrinsic_matrix"]
    factor_depth = meta["factor_depth"]
    camera = CameraInfo(
        1280.0,
        720.0,
        intrinsic[0][0],
        intrinsic[1][1],
        intrinsic[0][2],
        intrinsic[1][2],
        factor_depth,
    )
    organized = create_point_cloud_from_depth_image(depth, camera, organized=True)
    mask = workspace_mask.astype(bool) & (depth > 0)
    points = organized[mask].astype(np.float32)
    colors = color[mask].astype(np.float32)
    if len(points) == 0:
        raise RuntimeError("No valid depth points were found in the workspace mask")

    rng = np.random.default_rng(0)
    if len(points) >= num_point:
        indices = rng.choice(len(points), num_point, replace=False)
    else:
        extra = rng.choice(len(points), num_point - len(points), replace=True)
        indices = np.concatenate((np.arange(len(points)), extra))

    sampled = torch.from_numpy(points[indices][None]).to(device)
    end_points = {
        "point_clouds": sampled,
        "cloud_colors": colors[indices],
    }
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    cloud.colors = o3d.utility.Vector3dVector(colors)
    return end_points, cloud, points, colors


def run_inference(args: argparse.Namespace, baseline: Path, checkpoint: Path, data_dir: Path):
    import torch
    from collision_detector import ModelFreeCollisionDetector
    from graspnet import GraspNet, pred_decode
    from graspnetAPI import GraspGroup

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable. This configured GraspNet environment expects the RTX GPU.")
    device = torch.device("cuda:0")
    net = GraspNet(
        input_feature_dim=0,
        num_view=args.num_view,
        num_angle=12,
        num_depth=4,
        cylinder_radius=0.05,
        hmin=-0.02,
        hmax_list=[0.01, 0.02, 0.03, 0.04],
        is_training=False,
    ).to(device)
    checkpoint_data = torch.load(checkpoint, map_location=device)
    net.load_state_dict(checkpoint_data["model_state_dict"], strict=True)
    net.eval()
    print(f"Loaded checkpoint epoch {checkpoint_data.get('epoch')} on {device}")

    end_points, cloud, points, colors = load_scene(data_dir, args.num_point, device)
    with torch.no_grad():
        decoded = pred_decode(net(end_points))[0].detach().cpu().numpy()
    grasps = GraspGroup(decoded)
    if args.collision_thresh > 0:
        detector = ModelFreeCollisionDetector(points, voxel_size=args.voxel_size)
        collisions = detector.detect(
            grasps,
            approach_dist=0.05,
            collision_thresh=args.collision_thresh,
        )
        grasps = grasps[~collisions]
    grasps.nms()
    grasps.sort_by_score()
    grasps = grasps[: args.top_k]
    if len(grasps) == 0:
        raise RuntimeError("No grasp candidates remain after filtering")
    print(f"Kept {len(grasps)} grasp candidates")
    return grasps, cloud, points, colors


def sample_viewer_cloud(points: np.ndarray, colors: np.ndarray, maximum: int):
    if len(points) <= maximum:
        return points, colors
    indices = np.random.default_rng(1).choice(len(points), maximum, replace=False)
    return points[indices], colors[indices]


def vec(value) -> list[float]:
    return [round(float(v), 6) for v in np.asarray(value).reshape(-1)]


def grasp_payload(grasps) -> list[dict]:
    payload = []
    for rank, grasp in enumerate(grasps):
        payload.append(
            {
                "rank": rank + 1,
                "score": round(float(grasp.score), 6),
                "width": round(float(grasp.width), 6),
                "height": round(float(grasp.height), 6),
                "depth": round(float(grasp.depth), 6),
                "translation": vec(grasp.translation),
                "rotation": [vec(row) for row in grasp.rotation_matrix],
            }
        )
    return payload


def save_png(path: Path, points: np.ndarray, colors: np.ndarray, grasps) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    p, c = sample_viewer_cloud(points, colors, 10000)
    fig = plt.figure(figsize=(13, 8), facecolor="#07131f")
    ax = fig.add_subplot(111, projection="3d", facecolor="#07131f")
    ax.scatter(p[:, 0], p[:, 1], p[:, 2], c=c, s=0.35, depthshade=False)
    for index, grasp in enumerate(grasps[:20]):
        t = np.asarray(grasp.translation)
        r = np.asarray(grasp.rotation_matrix)
        approach, jaw, vertical = r[:, 0], r[:, 1], r[:, 2]
        half = float(grasp.width) * 0.5
        depth = max(float(grasp.depth), 0.02)
        palm = t - approach * depth
        segments = (
            (palm - jaw * half, palm + jaw * half),
            (palm - jaw * half, t - jaw * half),
            (palm + jaw * half, t + jaw * half),
            (t - jaw * half, t + jaw * half),
            (t, t + vertical * 0.025),
        )
        color = plt.cm.turbo(index / max(1, min(len(grasps), 20) - 1))
        for a, b in segments:
            ax.plot(*zip(a, b), color=color, linewidth=1.4 if index else 2.8)
    ax.set_xlabel("camera X / m", color="#b9d8e8")
    ax.set_ylabel("camera Y / m", color="#b9d8e8")
    ax.set_zlabel("camera Z / m", color="#b9d8e8")
    ax.tick_params(colors="#83a5b7")
    ax.set_title("GraspNet candidates (ranked after collision filtering)", color="white", pad=18)
    ax.view_init(elev=-60, azim=-90)
    try:
        ax.set_box_aspect(np.ptp(p, axis=0))
    except Exception:
        pass
    fig.tight_layout()
    fig.savefig(path, dpi=160, bbox_inches="tight")
    plt.close(fig)


HTML_TEMPLATE = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>GraspNet 三维抓取结果</title>
<style>
:root{color-scheme:dark;font-family:Inter,"Microsoft YaHei",system-ui,sans-serif;background:#06111b;color:#eaf7ff}
*{box-sizing:border-box}body{margin:0;min-height:100vh;display:grid;grid-template-rows:auto 1fr;background:radial-gradient(circle at 70% 20%,#14364d,#06111b 50%)}
header{display:flex;gap:16px;align-items:center;justify-content:space-between;padding:14px 20px;border-bottom:1px solid #284b60;background:#071522e8;backdrop-filter:blur(12px)}
h1{font-size:18px;margin:0}.sub{font-size:12px;color:#8eb2c5;margin-top:4px}.badge{font-size:12px;padding:6px 10px;border:1px solid #2e8ead;border-radius:999px;color:#8ce6ff;background:#0e3040}
main{position:relative;min-height:0}canvas{display:block;width:100%;height:100%;min-height:620px;cursor:grab}canvas:active{cursor:grabbing}
.panel{position:absolute;left:16px;top:16px;width:min(330px,calc(100% - 32px));padding:14px;border:1px solid #315268;border-radius:14px;background:#071522df;box-shadow:0 16px 50px #0008;backdrop-filter:blur(10px)}
.row{display:grid;grid-template-columns:110px 1fr 44px;align-items:center;gap:8px;margin:10px 0;font-size:12px}.row output{text-align:right;color:#73e3ff;font-variant-numeric:tabular-nums}
input[type=range]{width:100%;accent-color:#38c9f2}.checks{display:flex;gap:14px;font-size:12px;color:#b8d2df;margin-top:12px}
button{border:1px solid #3a718d;background:#102c3c;color:#dff7ff;border-radius:9px;padding:7px 11px;cursor:pointer}button:hover{background:#174158}
.metrics{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-top:12px}.metric{padding:9px;border-radius:9px;background:#0b2535;border:1px solid #1e475c}.metric b{display:block;font-size:16px;color:#fff}.metric span{font-size:10px;color:#85a9bc}
.hint{position:absolute;right:15px;bottom:12px;color:#7fa6b9;font-size:11px;background:#06131dbb;padding:7px 10px;border-radius:8px}
</style>
</head>
<body>
<header><div><h1>GraspNet 三维抓取结果</h1><div class="sub">相机坐标系 · 仅感知可视化，不发送任何机械臂控制指令</div></div><div class="badge">GPU inference complete</div></header>
<main>
<canvas id="gl"></canvas>
<section class="panel">
  <div class="row"><label>显示抓取候选</label><input id="count" type="range" min="1" max="__MAX_GRASPS__" value="20"><output id="countOut">20</output></div>
  <div class="row"><label>点大小</label><input id="size" type="range" min="1" max="8" value="2" step="0.5"><output id="sizeOut">2</output></div>
  <div class="checks"><label><input id="cloud" type="checkbox" checked> 点云</label><label><input id="grippers" type="checkbox" checked> 抓取框</label><button id="reset">复位视角</button></div>
  <div class="metrics"><div class="metric"><b>__POINT_COUNT__</b><span>可视化点数</span></div><div class="metric"><b>__GRASP_COUNT__</b><span>有效抓取候选</span></div><div class="metric"><b>__BEST_SCORE__</b><span>最高分</span></div><div class="metric"><b>Top 1</b><span>彩色粗线为最佳候选</span></div></div>
</section>
<div class="hint">左键拖动旋转 · 右键拖动平移 · 滚轮缩放</div>
</main>
<script>
const DATA=__DATA__;
const canvas=document.getElementById('gl'); const gl=canvas.getContext('webgl',{antialias:true});
if(!gl) throw new Error('浏览器不支持 WebGL');
function shader(type,src){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(s));return s}
const vs=shader(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec3 c;uniform mat4 mvp;uniform float ps;varying vec3 v;void main(){gl_Position=mvp*vec4(p,1.0);gl_PointSize=ps;v=c;}');
const fs=shader(gl.FRAGMENT_SHADER,'precision mediump float;varying vec3 v;uniform float alpha;void main(){gl_FragColor=vec4(v,alpha);}');
const program=gl.createProgram();gl.attachShader(program,vs);gl.attachShader(program,fs);gl.linkProgram(program);gl.useProgram(program);
const loc={p:gl.getAttribLocation(program,'p'),c:gl.getAttribLocation(program,'c'),mvp:gl.getUniformLocation(program,'mvp'),ps:gl.getUniformLocation(program,'ps'),alpha:gl.getUniformLocation(program,'alpha')};
function buffer(data){const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(data),gl.STATIC_DRAW);return b}
const cloudP=buffer(DATA.points.flat()),cloudC=buffer(DATA.colors.flat());
function add(a,b){return a.map((v,i)=>v+b[i])} function sub(a,b){return a.map((v,i)=>v-b[i])} function mul(a,s){return a.map(v=>v*s)}
function colorFor(i,n){const t=i/Math.max(1,n-1);return [1-t*.75,.25+t*.65,.1+t*.85]}
function gripperLines(count){const p=[],c=[];for(let i=0;i<count;i++){const g=DATA.grasps[i],t=g.translation,R=g.rotation,a=[R[0][0],R[1][0],R[2][0]],j=[R[0][1],R[1][1],R[2][1]],z=[R[0][2],R[1][2],R[2][2]],h=g.width*.5,d=Math.max(g.depth,.02),palm=sub(t,mul(a,d)),lb=sub(palm,mul(j,h)),rb=add(palm,mul(j,h)),lt=sub(t,mul(j,h)),rt=add(t,mul(j,h));const seg=[[lb,rb],[lb,lt],[rb,rt],[lt,rt],[palm,t],[t,add(t,mul(z,.025))]];const col=i===0?[1,.15,.05]:colorFor(i,count);for(const [u,v] of seg){p.push(...u,...v);c.push(...col,...col)}}return{p,c}}
let line=gripperLines(20),lineP=buffer(line.p),lineC=buffer(line.c);
function norm(a){const l=Math.hypot(...a)||1;return a.map(v=>v/l)} function cross(a,b){return[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]} function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]}
function perspective(fovy,aspect,near,far){const f=1/Math.tan(fovy/2),nf=1/(near-far);return[f/aspect,0,0,0,0,f,0,0,0,0,(far+near)*nf,-1,0,0,2*far*near*nf,0]}
function lookAt(e,t,u){const z=norm(sub(e,t)),x=norm(cross(u,z)),y=cross(z,x);return[x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,e),-dot(y,e),-dot(z,e),1]}
function mm(a,b){const o=new Array(16).fill(0);for(let c=0;c<4;c++)for(let r=0;r<4;r++)for(let k=0;k<4;k++)o[c*4+r]+=a[k*4+r]*b[c*4+k];return o}
const center=DATA.center;let yaw=-1.45,pitch=-.72,dist=DATA.radius*2.35,pan=[0,0,0];
function reset(){yaw=-1.45;pitch=-.72;dist=DATA.radius*2.35;pan=[0,0,0]}
function bind(bp,bc){gl.bindBuffer(gl.ARRAY_BUFFER,bp);gl.enableVertexAttribArray(loc.p);gl.vertexAttribPointer(loc.p,3,gl.FLOAT,false,0,0);gl.bindBuffer(gl.ARRAY_BUFFER,bc);gl.enableVertexAttribArray(loc.c);gl.vertexAttribPointer(loc.c,3,gl.FLOAT,false,0,0)}
function draw(){const dpr=Math.min(devicePixelRatio||1,2),w=Math.floor(canvas.clientWidth*dpr),h=Math.floor(canvas.clientHeight*dpr);if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}gl.viewport(0,0,w,h);gl.clearColor(.018,.055,.085,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);const target=add(center,pan),eye=add(target,[dist*Math.cos(pitch)*Math.cos(yaw),dist*Math.cos(pitch)*Math.sin(yaw),dist*Math.sin(pitch)]),mvp=mm(perspective(Math.PI/4,w/h,.002,20),lookAt(eye,target,[0,0,1]));gl.uniformMatrix4fv(loc.mvp,false,new Float32Array(mvp));if(document.getElementById('cloud').checked){bind(cloudP,cloudC);gl.uniform1f(loc.ps,parseFloat(document.getElementById('size').value)*dpr);gl.uniform1f(loc.alpha,.92);gl.drawArrays(gl.POINTS,0,DATA.points.length)}if(document.getElementById('grippers').checked){bind(lineP,lineC);gl.uniform1f(loc.ps,1);gl.uniform1f(loc.alpha,1);gl.lineWidth(2);gl.drawArrays(gl.LINES,0,line.p.length/3)}requestAnimationFrame(draw)}
let drag=false,last=[0,0],button=0;canvas.oncontextmenu=e=>e.preventDefault();canvas.onpointerdown=e=>{drag=true;last=[e.clientX,e.clientY];button=e.button;canvas.setPointerCapture(e.pointerId)};canvas.onpointerup=()=>drag=false;canvas.onpointermove=e=>{if(!drag)return;const dx=e.clientX-last[0],dy=e.clientY-last[1];last=[e.clientX,e.clientY];if(button===2){const s=dist*.0015;pan[0]-=dx*s*Math.sin(yaw);pan[1]+=dx*s*Math.cos(yaw);pan[2]+=dy*s}else{yaw-=dx*.006;pitch=Math.max(-1.5,Math.min(1.5,pitch+dy*.006))}};canvas.onwheel=e=>{e.preventDefault();dist=Math.max(DATA.radius*.15,Math.min(DATA.radius*12,dist*Math.exp(e.deltaY*.001)))},{passive:false};
const count=document.getElementById('count'),countOut=document.getElementById('countOut');count.value=Math.min(20,DATA.grasps.length);countOut.textContent=count.value;count.oninput=()=>{countOut.textContent=count.value;line=gripperLines(+count.value);gl.deleteBuffer(lineP);gl.deleteBuffer(lineC);lineP=buffer(line.p);lineC=buffer(line.c)};const size=document.getElementById('size'),sizeOut=document.getElementById('sizeOut');size.oninput=()=>sizeOut.textContent=size.value;document.getElementById('reset').onclick=reset;reset();draw();
</script>
</body>
</html>'''


def write_html(
    path: Path,
    points: np.ndarray,
    colors: np.ndarray,
    grasps,
    viewer_point_limit: int,
) -> None:
    viewer_points, viewer_colors = sample_viewer_cloud(
        points, colors, viewer_point_limit
    )
    low = viewer_points.min(axis=0)
    high = viewer_points.max(axis=0)
    center = (low + high) * 0.5
    radius = max(float(np.linalg.norm(high - low) * 0.5), 0.1)
    payload = {
        "points": np.round(viewer_points, 5).tolist(),
        "colors": np.round(viewer_colors, 3).tolist(),
        "grasps": grasp_payload(grasps),
        "center": vec(center),
        "radius": round(radius, 6),
    }
    best_score = payload["grasps"][0]["score"]
    html = (
        HTML_TEMPLATE.replace("__DATA__", json.dumps(payload, separators=(",", ":")))
        .replace("__MAX_GRASPS__", str(len(grasps)))
        .replace("__POINT_COUNT__", f"{len(viewer_points):,}")
        .replace("__GRASP_COUNT__", str(len(grasps)))
        .replace("__BEST_SCORE__", f"{best_score:.3f}")
    )
    path.write_text(html, encoding="utf-8")


if __name__ == "__main__":
    args = parse_args()
    baseline_dir = expanded(args.baseline_dir)
    checkpoint_path = expanded(args.checkpoint_path)
    data_dir = expanded(args.data_dir) if args.data_dir else baseline_dir / "doc/example_data"
    output_dir = expanded(args.output_dir)
    if not baseline_dir.is_dir():
        raise SystemExit(f"Baseline directory not found: {baseline_dir}")
    if not checkpoint_path.is_file():
        raise SystemExit(f"Checkpoint not found: {checkpoint_path}")
    add_baseline_paths(baseline_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    grasps, cloud, points, colors = run_inference(
        args, baseline_dir, checkpoint_path, data_dir
    )
    np.save(output_dir / "grasps.npy", grasps.grasp_group_array)
    import open3d as o3d

    o3d.io.write_point_cloud(str(output_dir / "scene.ply"), cloud)
    save_png(output_dir / "graspnet-result.png", points, colors, grasps)
    write_html(
        output_dir / "graspnet-viewer.html",
        points,
        colors,
        grasps,
        args.viewer_points,
    )
    print("\nExport complete:")
    print(f"  Browser: {output_dir / 'graspnet-viewer.html'}")
    print(f"  Image:   {output_dir / 'graspnet-result.png'}")
    print(f"  Grasps:  {output_dir / 'grasps.npy'}")
    print("\nServe it with:")
    print(f"  python3 -m http.server 8766 --bind 0.0.0.0 --directory {output_dir}")
    print("Then open: http://127.0.0.1:8766/graspnet-viewer.html")
