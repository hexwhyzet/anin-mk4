#!/usr/bin/env bash
# Trains ACT on the recorded pieces, on a machine with an NVIDIA GPU (Linux, CUDA driver installed).
#
#   1. copy this script and datasets/demo_lerobot into one folder there
#   2. bash train_act.sh            (needs uv: curl -LsSf https://astral.sh/uv/install.sh | sh)
#   3. bring outputs/act_ar4/checkpoints/last/pretrained_model back: inference runs on the Mac
#
# LeRobot is pinned to the Mac's version, or the checkpoint may not load there.
#
# Where things go, each can be overridden: SRC (the dataset copied here), VENV (the Python environment), DATA (where
# it is read from), OUT (checkpoints).
# On RunPod /workspace is an S3-backed FUSE volume: no environment can be installed there and reading video from it at
# random is slow, so there: VENV=/root/venv DATA=/root/demo_lerobot OUT=/workspace/ar4/outputs/act_ar4 (the script
# copies the dataset next to it to DATA first).
set -euo pipefail
cd "$(dirname "$0")"
SRC=${SRC:-demo_lerobot} VENV=${VENV:-venv} DATA=${DATA:-$SRC} OUT=${OUT:-outputs/act_ar4}

[ -d "$VENV" ] || uv venv -p 3.12 "$VENV"
VIRTUAL_ENV=$VENV uv pip install "lerobot[dataset,training]==0.7.0"
"$VENV"/bin/python -c "import torch; assert torch.cuda.is_available(), 'CUDA is not available'; print(torch.cuda.get_device_name(0))"
if [ ! -d "$DATA" ]; then cp -r "$SRC" "$DATA"; fi

# batch 8 and 80k steps: ACT's usual for ~50 demonstrations; a checkpoint every 10k, so a run cut short still leaves one.
# image_transforms: random brightness, contrast, small shifts, so the background seen by the wrist camera matters less.
# num_workers 8: with the default 4 the GPU waited a third of each step for video decoding (3090 pod: 4.5 h -> 3 h).
# Not more than the pod's CPU quota minus one (cat /sys/fs/cgroup/cpu.max): workers past it starve the main process.
# image_transforms.backend=gpu: the augmentations run on the GPU, the workers only decode video (5-core pod: 0.17 -> 0.135 s).
# trackio: loss curves; on the training machine `trackio show --project ar4`, from the Mac through an SSH tunnel.
"$VENV"/bin/lerobot-train \
  --dataset.repo_id=local/demo \
  --dataset.root="$DATA" \
  --dataset.image_transforms.enable=true \
  --dataset.image_transforms.backend=gpu \
  --policy.type=act \
  --policy.device=cuda \
  --policy.push_to_hub=false \
  --batch_size=8 \
  --num_workers=8 \
  --trackio.enable=true \
  --trackio.project=ar4 \
  --steps=80000 \
  --save_freq=10000 \
  --output_dir="$OUT" \
  --job_name=act_ar4 \
  "$@"
