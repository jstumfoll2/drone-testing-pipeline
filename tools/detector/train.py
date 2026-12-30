"""Train the V2/V3 learned marker detector and export it to ONNX.

A small fully-convolutional, CenterNet-style network (about 0.2 M parameters):
input a 320x240 grayscale frame (the down camera at half resolution), output a
marker-centre heatmap and the marker side length (pixels) at stride 4. It plays
the role of the paper's TPH-YOLO "is there a landing marker, and where" stage;
the ArUco decode then runs on an upscaled crop (dtp_perception.learned_detector).

  python3 tools/detector/train.py --data data/markers --out drone_ws/src/dtp_perception/models/marker_net.onnx

Needs PyTorch (CPU is enough: a few minutes for a few thousand images) and
OpenCV. The exported model runs with OpenCV's DNN module, so the robot needs
neither PyTorch nor a GPU. Licence: original code, Apache-2.0 like the repo.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

IN_W, IN_H, STRIDE = 320, 240, 4
OUT_W, OUT_H = IN_W // STRIDE, IN_H // STRIDE


def block(cin, cout, stride=1):
    return nn.Sequential(nn.Conv2d(cin, cout, 3, stride, 1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True))


class MarkerNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.s1 = nn.Sequential(block(1, 16, 2), block(16, 16))           # /2
        self.s2 = nn.Sequential(block(16, 32, 2), block(32, 32))          # /4
        self.s3 = nn.Sequential(block(32, 64, 2), block(64, 64))          # /8
        self.s4 = nn.Sequential(block(64, 96, 2), block(96, 96))          # /16
        self.up4 = block(96, 64)
        self.up3 = block(64 + 64, 48)
        self.fuse = block(48 + 32, 48)
        self.heat = nn.Conv2d(48, 1, 1)
        self.size = nn.Conv2d(48, 1, 1)
        nn.init.constant_(self.heat.bias, -2.2)

    def forward(self, x):
        f2 = self.s2(self.s1(x))
        f3 = self.s3(f2)
        f4 = self.s4(f3)
        u = F.interpolate(self.up4(f4), scale_factor=2.0, mode="nearest")
        u = self.up3(torch.cat([u, f3], 1))
        u = F.interpolate(u, scale_factor=2.0, mode="nearest")
        u = self.fuse(torch.cat([u, f2], 1))
        return torch.sigmoid(self.heat(u)), F.softplus(self.size(u))  # size in units of 10 px


def load(data):
    rows = [json.loads(l) for l in open(os.path.join(data, "labels.jsonl"))]
    return rows


def make_target(markers, sx, sy):
    heat = np.zeros((OUT_H, OUT_W), np.float32)
    size = np.zeros((OUT_H, OUT_W), np.float32)
    mask = np.zeros((OUT_H, OUT_W), np.float32)
    ys, xs = np.mgrid[0:OUT_H, 0:OUT_W]
    for m in markers:
        c = np.array(m["corners"]) * [sx, sy]
        cx, cy = c.mean(0) / STRIDE
        side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))  # input px
        if not (0 <= cx < OUT_W and 0 <= cy < OUT_H) or side < 3:
            continue
        sigma = max(0.8, side / STRIDE / 4)
        g = np.exp(-((xs - cx) ** 2 + (ys - cy) ** 2) / (2 * sigma ** 2))
        heat = np.maximum(heat, g)
        ix, iy = int(cx), int(cy)
        size[iy, ix] = side / 10.0
        mask[iy, ix] = 1.0
    return heat, size, mask


def augment(img, markers, rng):
    """Photometric augmentation (geometry comes from the renderer)."""
    img = img.astype(np.float32)
    img = img * rng.uniform(0.55, 1.35) + rng.uniform(-35, 35)
    if rng.random() < 0.4:  # gamma
        img = 255 * (np.clip(img, 0, 255) / 255) ** rng.uniform(0.6, 1.6)
    if rng.random() < 0.35:
        k = int(rng.choice([3, 5]))
        img = cv2.GaussianBlur(img, (k, k), 0)
    if rng.random() < 0.3:  # motion blur
        k = int(rng.integers(3, 8))
        ker = np.zeros((k, k), np.float32)
        ker[k // 2, :] = 1.0 / k
        M = cv2.getRotationMatrix2D((k / 2, k / 2), rng.uniform(0, 180), 1)
        img = cv2.filter2D(img, -1, cv2.warpAffine(ker, M, (k, k)))
    if rng.random() < 0.5:
        img = img + rng.normal(0, rng.uniform(2, 14), img.shape)
    if rng.random() < 0.3:  # cast shadow band
        h, w = img.shape
        x0 = rng.integers(0, w)
        img[:, x0:x0 + int(rng.integers(20, 160))] *= rng.uniform(0.45, 0.8)
    if rng.random() < 0.5:  # horizontal flip
        img = img[:, ::-1]
        w = img.shape[1]
        markers = [{"corners": [[w - 1 - x, y] for x, y in m["corners"]]} for m in markers]
    return np.clip(img, 0, 255).astype(np.uint8), markers


class Data(torch.utils.data.Dataset):
    def __init__(self, data, rows, train):
        self.data, self.rows, self.train = data, rows, train
        self.rng = np.random.default_rng(0 if not train else None)

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, i):
        r = self.rows[i]
        img = cv2.imread(os.path.join(self.data, "images", r["image"]), cv2.IMREAD_GRAYSCALE)
        markers = r["markers"]
        if self.train:
            img, markers = augment(img, markers, self.rng)
        sx, sy = IN_W / img.shape[1], IN_H / img.shape[0]
        x = cv2.resize(img, (IN_W, IN_H), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
        heat, size, mask = make_target(markers, sx, sy)
        return torch.from_numpy(x[None]), torch.from_numpy(heat[None]), torch.from_numpy(size[None]), torch.from_numpy(mask[None])


def focal(pred, gt):
    pos = gt.ge(0.99).float()
    neg = 1 - pos
    pred = pred.clamp(1e-4, 1 - 1e-4)
    pl = -torch.log(pred) * (1 - pred) ** 2 * pos
    nl = -torch.log(1 - pred) * pred ** 2 * (1 - gt) ** 4 * neg
    n = pos.sum().clamp(min=1)
    return (pl.sum() + nl.sum()) / n


def peaks(heat, thr):
    h = torch.from_numpy(heat)[None, None]
    m = F.max_pool2d(h, 3, 1, 1)
    keep = ((h == m) & (h > thr))[0, 0].numpy()
    return np.argwhere(keep)


def evaluate(model, loader, thr=0.35):
    model.eval()
    tp = fp = fn = 0
    with torch.no_grad():
        for x, heat, size, mask in loader:
            ph, _ = model(x)
            for b in range(x.shape[0]):
                gt = np.argwhere(mask[b, 0].numpy() > 0)
                pr = peaks(ph[b, 0].numpy(), thr)
                used = set()
                for g in gt:
                    d = [np.abs(p - g).max() for p in pr]
                    j = int(np.argmin(d)) if d else -1
                    if j >= 0 and d[j] <= 2 and j not in used:
                        tp += 1
                        used.add(j)
                    else:
                        fn += 1
                fp += len(pr) - len(used)
    model.train()
    return tp / max(1, tp + fp), tp / max(1, tp + fn)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data/markers")
    ap.add_argument("--out", default="marker_net.onnx")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--threads", type=int, default=os.cpu_count())
    a = ap.parse_args()
    torch.set_num_threads(a.threads)
    torch.manual_seed(0)
    rows = load(a.data)
    random.Random(0).shuffle(rows)
    # hold out whole worlds (filename prefix) so validation scenes are unseen
    worlds = sorted({r["image"].split("_")[0] for r in rows})
    val_w = set(worlds[:: max(2, len(worlds) // 6)])
    tr = [r for r in rows if r["image"].split("_")[0] not in val_w]
    va = [r for r in rows if r["image"].split("_")[0] in val_w]
    print(f"train {len(tr)} images, val {len(va)} images ({len(val_w)} held-out worlds)", flush=True)
    dl = torch.utils.data.DataLoader(Data(a.data, tr, True), batch_size=a.batch, shuffle=True, num_workers=2)
    vl = torch.utils.data.DataLoader(Data(a.data, va, False), batch_size=a.batch, num_workers=2)
    model = MarkerNet()
    print("parameters:", sum(p.numel() for p in model.parameters()), flush=True)
    opt = torch.optim.AdamW(model.parameters(), 2e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, 3e-3, total_steps=a.epochs * len(dl))
    for ep in range(a.epochs):
        tot = 0.0
        for x, heat, size, mask in dl:
            ph, ps = model(x)
            loss = focal(ph, heat) + 0.1 * (F.l1_loss(ps * mask, size * mask, reduction="sum") / mask.sum().clamp(min=1))
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            tot += loss.item()
        if ep % 5 == 4 or ep == a.epochs - 1:
            p, r = evaluate(model, vl)
            print(f"epoch {ep + 1}: loss {tot / len(dl):.3f} val precision {p:.3f} recall {r:.3f}", flush=True)
        else:
            print(f"epoch {ep + 1}: loss {tot / len(dl):.3f}", flush=True)
    model.eval()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    torch.onnx.export(model, torch.zeros(1, 1, IN_H, IN_W), a.out, input_names=["image"],
                      output_names=["heat", "size"], opset_version=11)
    print("exported", a.out, os.path.getsize(a.out), "bytes")


if __name__ == "__main__":
    main()
