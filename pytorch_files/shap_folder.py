import argparse
import re
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import shap
import torch
from PIL import Image
from scipy.ndimage import gaussian_filter

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str((HERE / ".." / "carla_tests").resolve()))

from pilot_common import build_transform, crop_sky, describe, load_checkpoint

SEED = 123
WEIGHT_PATH = str(HERE / "fastvit/TOWN01_2WEATHERS_ST_FASTVIT_045_DIVIDED_100_EPOCHS/TOWN01_2WEATHERS_ST_FASTVIT_045_DIVIDED_100_EPOCHS.pth")
BATCH = 10 
N_BACKGROUND = 64
NSAMPLES = 200
SMOOTH_SIGMA = 3
IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".bmp"}
OUTPUT_NAMES = ["steer", "throttle"]

DEVICE = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")

def natural_key(path):
    digits = re.findall(r"\d+", path.name)
    return (int(digits[-1]) if digits else 0, path.name)


def find_images(folder):
    if (folder / "images").is_dir():
        folder = folder / "images"
    images = sorted((p for p in folder.iterdir() if p.suffix.lower() in IMAGE_EXTS),
                    key=natural_key)
    if not images:
        raise FileNotFoundError(f"No images found in {folder}")
    return images


def load_labels(folder):
    candidates = [folder, folder.parent] if folder.name == "images" else [folder]
    for base in candidates:
        for csv_name, img_col, steer_col in [("labels.csv", "image", "steering"),
                                             ("data.csv", "image_name", "steer")]:
            path = base / csv_name
            if not path.exists():
                continue
            df = pd.read_csv(path)
            if img_col not in df or steer_col not in df:
                continue
            throttle = df["throttle"] if "throttle" in df else pd.Series(np.nan, index=df.index)
            print(f"Labels: {path}")
            return {Path(str(n)).name: (s, t)
                    for n, s, t in zip(df[img_col], df[steer_col], throttle)}
    print("Labels: none found (only predictions will be shown)")
    return {}


def load_tensors(paths, transform, crop_pct):
    return torch.stack([transform(crop_sky(Image.open(p).convert("RGB"), crop_pct))
                        for p in paths])


def denormalize(batch, cfg):
    mean = torch.tensor(cfg["mean"]).view(1, 3, 1, 1)
    std = torch.tensor(cfg["std"]).view(1, 3, 1, 1)
    return (batch.cpu() * std + mean).clamp(0, 1).permute(0, 2, 3, 1).numpy()


def to_per_output(shap_values, n_outputs):
    if isinstance(shap_values, list):
        return [np.asarray(v) for v in shap_values]
    arr = np.asarray(shap_values)
    return [arr[..., k] for k in range(n_outputs)]


def attention_map(shap_vals):
    heat = np.abs(shap_vals).sum(axis=1)
    if SMOOTH_SIGMA:
        heat = np.stack([gaussian_filter(h, sigma=SMOOTH_SIGMA) for h in heat])
    top = np.percentile(heat, 99.5, axis=(1, 2), keepdims=True)
    return np.clip(heat / np.maximum(top, 1e-12), 0, 1)

def plot_batch(paths, rgb, preds, per_output, labels, title, out_path):
    n = len(paths)
    heats = [attention_map(v) for v in per_output]

    fig, axes = plt.subplots(1 + len(OUTPUT_NAMES), n,
                             figsize=(3.2 * n, 3.0 * (1 + len(OUTPUT_NAMES))),
                             squeeze=False)
    for i, path in enumerate(paths):
        text = f"{path.name}\npred st {preds[i, 0]:+.3f} th {preds[i, 1]:.3f}"
        if path.name in labels:
            st, th = labels[path.name]
            text += f"\ntrue st {st:+.3f}" + ("" if pd.isna(th) else f" th {th:.3f}")
        axes[0, i].imshow(rgb[i])
        axes[0, i].set_title(text, fontsize=8)
        axes[0, i].axis("off")

        for k, name in enumerate(OUTPUT_NAMES):
            ax = axes[k + 1, i]
            ax.imshow(rgb[i])
            im = ax.imshow(heats[k][i], cmap="jet", vmin=0, vmax=1, alpha=0.5)
            ax.axis("off")
            if i == 0:
                ax.text(-0.05, 0.5, name, transform=ax.transAxes, rotation=90,
                        ha="right", va="center", fontsize=11)

    cbar = fig.colorbar(im, ax=axes.ravel().tolist(), shrink=0.5, pad=0.01)
    cbar.set_label("attention (blue = low, red = high)")
    fig.suptitle(title, fontsize=12)
    plt.savefig(out_path, dpi=120, bbox_inches="tight")
    plt.close(fig)

def parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", help="folder with the images (or with an images/ subfolder)")
    parser.add_argument("--weights", default=WEIGHT_PATH, help="FastViT .pth checkpoint")
    parser.add_argument("--out", default=None,
                        help="base output folder; each run creates <weights>_<timestamp>/ inside "
                             "(default: shap_folder_results/<folder name>)")
    parser.add_argument("--batch", type=int, default=BATCH, help="images per saved figure")
    parser.add_argument("--background", type=int, default=N_BACKGROUND,
                        help="number of reference images sampled from the folder")
    parser.add_argument("--nsamples", type=int, default=NSAMPLES,
                        help="gradient samples per image (higher = less noisy, slower)")
    return parser.parse_args()


def main():
    args = parse_args()
    torch.manual_seed(SEED)

    folder = Path(args.folder).resolve()
    images = find_images(folder)
    labels = load_labels(images[0].parent)

    model, cfg = load_checkpoint(args.weights, DEVICE)
    transform = build_transform(cfg)
    net_name = Path(args.weights).stem

    base_dir = Path(args.out) if args.out else HERE / "shap_folder_results" / folder.name
    out_dir = base_dir / f"{net_name}_{time.strftime('%Y%m%d_%H%M%S')}"
    out_dir.mkdir(parents=True, exist_ok=False)

    print(f"Device: {DEVICE}")
    print(f"Preprocessing: {describe(cfg)}")
    print(f"{len(images)} images in {folder} -> {out_dir} ({args.batch} per figure)")

    rng = np.random.default_rng(SEED)
    bg_idx = rng.choice(len(images), size=min(args.background, len(images)), replace=False)
    background = load_tensors([images[i] for i in bg_idx], transform, cfg["crop_pct"])
    explainer = shap.GradientExplainer(model, background.to(DEVICE), batch_size=args.batch)

    rows = []
    n_batches = (len(images) + args.batch - 1) // args.batch
    for b, start in enumerate(range(0, len(images), args.batch)):
        paths = images[start:start + args.batch]
        tensors = load_tensors(paths, transform, cfg["crop_pct"])

        with torch.no_grad():
            preds = model(tensors.to(DEVICE)).float().cpu().numpy()
        values = explainer.shap_values(tensors.to(DEVICE), nsamples=args.nsamples)
        per_output = to_per_output(values, len(OUTPUT_NAMES))

        out_path = out_dir / f"shap_{b:04d}.png"
        plot_batch(paths, denormalize(tensors, cfg), preds, per_output, labels,
                   f"{net_name} — SHAP — images {start + 1}-{start + len(paths)} "
                   f"of {len(images)}", out_path)
        print(f"[{b + 1}/{n_batches}] saved {out_path}")

        for i, p in enumerate(paths):
            st, th = labels.get(p.name, (np.nan, np.nan))
            rows.append({"figure": out_path.name, "image": p.name,
                         "pred_steer": preds[i, 0], "pred_throttle": preds[i, 1],
                         "true_steer": st, "true_throttle": th})
        pd.DataFrame(rows).to_csv(out_dir / "predictions.csv", index=False)

        if DEVICE.type == "cuda":
            torch.cuda.empty_cache()

    print(f"Done: {n_batches} figures in {out_dir}")


if __name__ == "__main__":
    main()
