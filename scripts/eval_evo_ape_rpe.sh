#!/usr/bin/env bash
set -euo pipefail

GT_FILE="${1:?Usage: $0 <gt_kitti.txt> <est_kitti.txt> <out_dir>}"
EST_FILE="${2:?}"
OUT_DIR="${3:?}"

mkdir -p "$OUT_DIR"

echo "Line counts (GT vs EST):"
wc -l "$GT_FILE" "$EST_FILE"

# APE with SE(3) Umeyama alignment
evo_ape kitti "$GT_FILE" "$EST_FILE" \
  -va --plot_mode xz \
  --save_plot "$OUT_DIR/ape.png" \
  --save_results "$OUT_DIR/ape.zip"

# RPE (delta=1 frame) without -a to avoid distorting relative pairs
evo_rpe kitti "$GT_FILE" "$EST_FILE" \
  -v --plot_mode xz \
  --save_plot "$OUT_DIR/rpe.png" \
  --save_results "$OUT_DIR/rpe.zip"

evo_res "$OUT_DIR/ape.zip" "$OUT_DIR/rpe.zip" --use_rel_time | tee "$OUT_DIR/evo_summary.txt"