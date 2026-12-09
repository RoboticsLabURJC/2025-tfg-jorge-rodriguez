import argparse
import gc
import os
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import shap
import torch
from PIL import Image
from torch.utils.data import DataLoader, Dataset

try:
    HERE = Path(__file__).resolve().parent
except NameError:
    HERE = Path.cwd()

COMMON_DIR = (HERE / ".." / "carla_tests").resolve()
sys.path.insert(0, str(COMMON_DIR))

from pilot_common import build_transform, crop_sky, describe, load_checkpoint
from shap_fastvit import (CHUNK_SIZE, TEST_FRAC, attention_map, denormalize, natural_key,
                          to_per_output, training_test_split)

# --------------------------------------------------------------------------
# Config
# --------------------------------------------------------------------------

SEED = 123

# Checkpoints to evaluate, in order. crop_pct is the fraction of the top of
# the image removed — it MUST match what the model was trained with.
# Optional per-model keys: "test_folders", "use_split" (override the globals
# below, useful when a model was trained on different datasets).
MODELS = [
    {"path": HERE / "fastvit/TOWN01_2WEATHERS_ST_FASTVIT_045_DIVIDED/TOWN01_2WEATHERS_ST_FASTVIT_045_DIVIDED.pth", "crop_pct": 0.45},
    {"path": HERE / "fastvit/TOWN01_2WEATHERS_ST_FASTVIT_NO_CROP_DIVIDED/TOWN01_2WEATHERS_ST_FASTVIT_NO_CROP_DIVIDED.pth", "crop_pct": 0.00},
]

DATASET_ROOT = "/media/jrguezg/DATA/DATASETS"

# Folders (inside DATASET_ROOT) with a data.csv (image_name, steer, throttle).
TEST_FOLDERS = ["TOWN2_TEST_0"]

# True: TEST_FOLDERS is the training dataset -> keep only the block-wise test
# split of fastvit_training.ipynb (frames the model never saw).
# False: TEST_FOLDERS is a held-out dataset (other town/weather) -> use it all.
# Note: the split is only reproduced exactly if TEST_FOLDERS equals the
# DATASET_FOLDERS the model was trained with.
USE_TRAINING_TEST_SPLIT = False

# How "worst" is measured: "steer", "throttle" or "combined" (weighted sum of
# absolute errors, same weights as the training loss).
RANK_BY = "steer"
W_STEER = 0.65
W_THROTTLE = 0.35

N_WORST = 15

MIN_FRAME_GAP = 50

BATCH_SIZE = 64
NUM_WORKERS = 8

N_BACKGROUND = 64       # reference images for expected gradients
NSAMPLES = 200          # gradient samples per image (higher = less noisy)
SHAP_BATCH = 8

N_COLS = 5              # figure layout: N_COLS frames per row block

OUT_DIR = HERE / "shap_worst_results"

OUTPUT_NAMES = ["steer", "throttle"]

DEVICE = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")


# --------------------------------------------------------------------------
# Models from the command line
# --------------------------------------------------------------------------

def guess_crop(path):
    name = Path(path).stem.upper()
    if "NO_CROP" in name:
        return 0.0
    match = re.search(r"_0(\d{2})(?:_|$)", name)
    if match:
        return int(match.group(1)) / 100
    raise ValueError(f"Cannot guess crop_pct from '{Path(path).name}'. "
                     f"Pass it explicitly as path.pth:0.45")


def parse_models(args):
    if not args:
        return MODELS
    models = []
    for arg in args:
        path, sep, crop = arg.rpartition(":")
        if not sep or not re.fullmatch(r"[0-9.]+", crop):
            path, crop = arg, None
        path = Path(path)
        if not path.is_absolute() and not path.exists():
            path = HERE / path
        models.append({"path": path,
                       "crop_pct": guess_crop(path) if crop is None else float(crop)})
    return models


# --------------------------------------------------------------------------
# Data
# --------------------------------------------------------------------------

def load_frames(folders):
    dfs = []
    for folder in folders:
        path = os.path.join(DATASET_ROOT, folder)
        csv_path = os.path.join(path, "data.csv")
        if not os.path.exists(csv_path):
            print(f"Warning: no data.csv in {path}")
            continue
        sub = pd.read_csv(csv_path)
        sub["folder_path"] = path
        dfs.append(sub)
    if not dfs:
        raise FileNotFoundError(f"No data.csv found for {folders}")
    return pd.concat(dfs, ignore_index=True)


class FrameDataset(Dataset):
    def __init__(self, frame, transform, crop_pct):
        self.paths = [os.path.join(f, n) for f, n in
                      zip(frame["folder_path"], frame["image_name"])]
        self.transform = transform
        self.crop_pct = crop_pct

    def __len__(self):
        return len(self.paths)

    def __getitem__(self, idx):
        img = Image.open(self.paths[idx]).convert("RGB")
        return self.transform(crop_sky(img, self.crop_pct))


def load_images(frame, transform, crop_pct):
    ds = FrameDataset(frame, transform, crop_pct)
    return torch.stack([ds[i] for i in range(len(ds))])


@torch.no_grad()
def predict(model, frame, transform, crop_pct):
    loader = DataLoader(FrameDataset(frame, transform, crop_pct),
                        batch_size=BATCH_SIZE, shuffle=False,
                        num_workers=NUM_WORKERS, pin_memory=DEVICE.type == "cuda")
    preds = []
    for i, images in enumerate(loader):
        preds.append(model(images.to(DEVICE, non_blocking=True)).float().cpu().numpy())
        if (i + 1) % 20 == 0 or i + 1 == len(loader):
            print(f"  inference {min((i + 1) * BATCH_SIZE, len(frame))}/{len(frame)}")
    return np.concatenate(preds)


# --------------------------------------------------------------------------
# Ranking
# --------------------------------------------------------------------------

def add_errors(frame, preds):
    frame = frame.copy()
    for k, name in enumerate(OUTPUT_NAMES):
        frame[f"pred_{name}"] = preds[:, k]
        frame[f"err_{name}"] = (preds[:, k] - frame[name]).abs()
    if RANK_BY == "combined":
        frame["error"] = W_STEER * frame["err_steer"] + W_THROTTLE * frame["err_throttle"]
    elif RANK_BY in OUTPUT_NAMES:
        frame["error"] = frame[f"err_{RANK_BY}"]
    else:
        raise ValueError(f"RANK_BY must be steer, throttle or combined, not {RANK_BY}")
    return frame.sort_values("error", ascending=False)


def pick_worst(ranked):
    if MIN_FRAME_GAP <= 0:
        return ranked.head(N_WORST)
    picked, taken = [], {}
    for idx, row in ranked.iterrows():
        order = natural_key(row["image_name"])
        near = taken.setdefault(row["folder_path"], [])
        if any(abs(order - o) < MIN_FRAME_GAP for o in near):
            continue
        near.append(order)
        picked.append(idx)
        if len(picked) == N_WORST:
            break
    return ranked.loc[picked]


def summarize(ranked, net_name, crop_pct, n_frames):
    lines = [f"Net: {net_name}", f"Crop: {crop_pct}", f"Test frames: {n_frames}"]
    for name in OUTPUT_NAMES:
        err = ranked[f"err_{name}"]
        lines.append(f"{name:9s} MAE {err.mean():.5f} | RMSE {np.sqrt((err ** 2).mean()):.5f} "
                     f"| p95 {err.quantile(0.95):.5f} | max {err.max():.5f}")
    return "\n".join(lines)


# --------------------------------------------------------------------------
# SHAP
# --------------------------------------------------------------------------

def explain(model, background, images):
    explainer = shap.GradientExplainer(model, background.to(DEVICE),
                                       batch_size=SHAP_BATCH)
    per_output = [[] for _ in OUTPUT_NAMES]
    for start in range(0, len(images), SHAP_BATCH):
        chunk = images[start:start + SHAP_BATCH].to(DEVICE)
        values = explainer.shap_values(chunk, nsamples=NSAMPLES)
        for k, v in enumerate(to_per_output(values, len(OUTPUT_NAMES))):
            per_output[k].append(v)
        print(f"  explained {min(start + SHAP_BATCH, len(images))}/{len(images)}")
    return [np.concatenate(v) for v in per_output]


def outputs_to_plot():
    return OUTPUT_NAMES if RANK_BY == "combined" else [RANK_BY]


# --------------------------------------------------------------------------
# Plot
# --------------------------------------------------------------------------

def plot_worst(shap_vals, rgb, worst, output_idx, net_name, model_desc, path):
    """Blocks of N_COLS frames: photo row on top, attention heatmap below."""
    name = OUTPUT_NAMES[output_idx]
    n = len(rgb)
    n_blocks = int(np.ceil(n / N_COLS))
    heat = attention_map(shap_vals)

    fig, axes = plt.subplots(2 * n_blocks, N_COLS,
                             figsize=(3.4 * N_COLS, 3.3 * 2 * n_blocks),
                             squeeze=False)
    for ax in axes.ravel():
        ax.axis("off")

    im = None
    for i, (_, row) in enumerate(worst.iterrows()):
        r, c = 2 * (i // N_COLS), i % N_COLS
        axes[r, c].imshow(rgb[i])
        axes[r, c].set_title(
            f"#{i + 1}  {row['image_name']}  err {row['error']:.3f}\n"
            f"steer  true {row['steer']:+.3f}  pred {row['pred_steer']:+.3f}\n"
            f"throt  true {row['throttle']:+.3f}  pred {row['pred_throttle']:+.3f}",
            fontsize=8)
        axes[r + 1, c].imshow(rgb[i])
        im = axes[r + 1, c].imshow(heat[i], cmap="jet", vmin=0, vmax=1, alpha=0.5)

    cbar = fig.colorbar(im, ax=axes.ravel().tolist(), shrink=0.4, pad=0.01)
    cbar.set_label("attention (blue = low, red = high)")
    fig.suptitle(f"{net_name}\n{n} worst frames (ranked by {RANK_BY} error) — "
                 f"SHAP attention for {name}\n{model_desc}", fontsize=13)
    plt.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {path}")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def run_model(spec):
    weight_path = str(spec["path"])
    crop_pct = float(spec["crop_pct"])
    net_name = Path(weight_path).stem
    folders = spec.get("test_folders", TEST_FOLDERS)
    use_split = spec.get("use_split", USE_TRAINING_TEST_SPLIT)
    out_dir = OUT_DIR / net_name
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"\n{'=' * 70}\n{net_name}\n{'=' * 70}")
    model, cfg = load_checkpoint(weight_path, DEVICE)
    # Only img_size / mean / std come from the checkpoint config; the crop is
    # forced to the value given for this model.
    cfg = {**cfg, "crop_pct": crop_pct}
    transform = build_transform(cfg)
    print(f"Preprocessing: {describe(cfg)}")

    frames = load_frames(folders)
    if use_split:
        pool_bg, pool_test = training_test_split(frames)
    else:
        pool_bg, pool_test = frames, frames
    pool_test = pool_test.reset_index(drop=True)
    if pool_test.empty:
        raise ValueError(
            f"No test frames in {folders}. The training split keeps "
            f"{TEST_FRAC:.0%} of {CHUNK_SIZE}-frame blocks, which is 0 blocks "
            f"for a small dataset. For a held-out dataset set "
            f"USE_TRAINING_TEST_SPLIT = False (or 'use_split': False).")
    print(f"Test frames: {len(pool_test)} ({', '.join(folders)}, "
          f"{'training test split' if use_split else 'all frames'})")

    preds = predict(model, pool_test, transform, crop_pct)
    ranked = add_errors(pool_test, preds)
    ranked.drop(columns=["group"], errors="ignore").to_csv(
        out_dir / "predictions_sorted.csv", index=False)

    summary = summarize(ranked, net_name, crop_pct, len(pool_test))
    print(summary)
    (out_dir / "summary.txt").write_text(summary + "\n")

    worst = pick_worst(ranked)
    print(f"Worst {len(worst)} {RANK_BY} errors: "
          f"{worst['error'].max():.4f} .. {worst['error'].min():.4f}")

    # Background never overlaps the explained frames.
    pool_bg = pool_bg.drop(index=worst.index, errors="ignore") if not use_split else pool_bg
    bg_frame = pool_bg.sample(n=min(N_BACKGROUND, len(pool_bg)), random_state=SEED)
    background = load_images(bg_frame, transform, crop_pct)
    images = load_images(worst, transform, crop_pct)

    print(f"Running GradientExplainer on {len(images)} images "
          f"({len(background)} background, nsamples={NSAMPLES})...")
    per_output = explain(model, background, images)

    rgb = denormalize(images, cfg)
    for name in outputs_to_plot():
        k = OUTPUT_NAMES.index(name)
        plot_worst(per_output[k], rgb, worst, k, net_name, describe(cfg),
                   out_dir / f"worst_{len(worst)}_shap_{name}.png")

    np.savez_compressed(
        out_dir / "worst_shap_values.npz",
        **{f"shap_{name}": per_output[k] for k, name in enumerate(OUTPUT_NAMES)},
        preds=worst[[f"pred_{n}" for n in OUTPUT_NAMES]].to_numpy(),
        targets=worst[OUTPUT_NAMES].to_numpy(),
        errors=worst["error"].to_numpy(),
        image_names=worst["image_name"].to_numpy(),
        folders=worst["folder_path"].to_numpy(),
    )

    del model, background, images, per_output
    gc.collect()
    if DEVICE.type == "cuda":
        torch.cuda.empty_cache()
    return summary


def main():
    parser = argparse.ArgumentParser(description="Worst test errors + SHAP for FastViT pilots")
    parser.add_argument("models", nargs="*",
                        help="checkpoints as path.pth or path.pth:crop_pct")
    models = parse_models(parser.parse_args().models)

    torch.manual_seed(SEED)
    print(f"Device: {DEVICE} | {len(models)} model(s) | ranking by {RANK_BY}")

    summaries = []
    for spec in models:
        if not Path(spec["path"]).exists():
            print(f"Skipping missing checkpoint {spec['path']}")
            continue
        summaries.append(run_model(spec))

    print(f"\n{'=' * 70}\nSUMMARY\n{'=' * 70}")
    print("\n\n".join(summaries))


if __name__ == "__main__":
    main()
