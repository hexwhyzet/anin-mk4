"""FastACT v1: the trained ACT as Core ML FP16, for the Neural Engine. No retraining: the same weights.

  venv/bin/python fastact.py act_ar4/pretrained_model      -> act_ar4/pretrained_model/fastact.mlpackage

Exported: policy.model only (normalized state and images in, normalized 100x7 actions out). Normalization stays in
LeRobot's pre/post processors, as in act_worker.py. Then: where each op runs, Core ML vs PyTorch outputs, timings.
"""
import sys
import time
from collections import Counter
from pathlib import Path

import coremltools as ct
import numpy as np
import torch
from lerobot.policies.act.modeling_act import ACTPolicy


class Core(torch.nn.Module):
  """ACT.forward at inference (no VAE: latent 0), with one cat instead of LeRobot's per-token list (traced, that list
  became ~660 slice ops and the ANE compiler refused the graph). What does not depend on the input is computed once."""

  def __init__(self, model, shapes):
    """shapes: of each camera's image, in the order of config.image_features (LeRobot stacks them so)."""
    super().__init__()
    self.m = model
    with torch.no_grad():
      latent = model.encoder_latent_input_proj(torch.zeros(1, model.config.latent_dim))  # (1, D)
      pos = [model.encoder_1d_feature_pos_embed.weight.unsqueeze(1)]  # latent, state
      for shape in shapes:
        f = model.backbone(torch.zeros(1, *shape))["feature_map"]
        pos.append(model.encoder_cam_feat_pos_embed(f).flatten(2).permute(2, 0, 1))
    self.register_buffer("latent", latent.unsqueeze(0))  # (1, 1, D)
    self.register_buffer("pos", torch.cat(pos))  # (S, 1, D)
    self.register_buffer("dec_pos", model.decoder_pos_embed.weight.detach().unsqueeze(1))  # (100, 1, D)

  def tokens(self, img):
    f = self.m.encoder_img_feat_input_proj(self.m.backbone(img)["feature_map"])
    return f.flatten(2).permute(2, 0, 1)  # (h*w, 1, D)

  def forward(self, obs_state, *images):
    x = torch.cat([self.latent, self.m.encoder_robot_state_input_proj(obs_state).unsqueeze(0),
                   *(self.tokens(img) for img in images)])
    enc = self.m.encoder(x, pos_embed=self.pos)
    dec = self.m.decoder(torch.zeros_like(self.dec_pos), enc, encoder_pos_embed=self.pos, decoder_pos_embed=self.dec_pos)
    return self.m.action_head(dec.transpose(0, 1))


def cameras(policy):
  """The camera names (top, wrist, goal...) in the order LeRobot's ACT stacks their images."""
  return [k.split(".")[-1] for k in policy.config.image_features]


def inputs(policy, seed=0):
  g = torch.Generator().manual_seed(seed)
  feats = policy.config.input_features
  return (torch.randn(1, *feats["observation.state"].shape, generator=g),
          *(torch.randn(1, *feats[f"observation.images.{c}"].shape, generator=g) for c in cameras(policy)))


def bench(fn, n=20):
  fn()
  fn()  # warm-up
  t = time.perf_counter()
  for _ in range(n):
    fn()
  return (time.perf_counter() - t) / n * 1000


def placement(mlmodel):
  plan = ct.models.compute_plan.MLComputePlan.load_from_path(mlmodel.get_compiled_model_path(), compute_units=ct.ComputeUnit.ALL)
  where, cost = Counter(), Counter()
  for op in plan.model_structure.program.functions["main"].block.operations:
    u = plan.get_compute_device_usage_for_mlprogram_operation(op)
    if u is None:
      continue
    dev = type(u.preferred_compute_device).__name__.replace("MLComputeDevice", "").replace("ML", "")
    c = plan.get_estimated_cost_for_mlprogram_operation(op)
    where[dev] += 1
    cost[dev] += c.weight if c else 0
    if "NeuralEngine" not in dev and c and c.weight > 0.005:
      print(f"  off ANE: {op.operator_name} on {dev}, {c.weight:.1%} of the cost")
  print("ops per device:", dict(where), " share of cost:", {k: f"{v:.0%}" for k, v in cost.items()})


def main(path):
  path = Path(path)
  policy = ACTPolicy.from_pretrained(path).to("cpu").eval()
  x = inputs(policy)
  core = Core(policy.model, [t.shape[1:] for t in x[1:]]).eval()
  lerobot = lambda m, s, *imgs: m({"observation.state": s, "observation.images": list(imgs)})[0]  # noqa: E731  as it runs now
  with torch.no_grad():
    ref = lerobot(policy.model, *x).numpy()
    assert np.abs(core(*x).numpy() - ref).max() < 1e-4, "Core is not the same computation as LeRobot's ACT"
    traced = torch.jit.trace(core, x)

  names = ["obs_state", *cameras(policy)]
  mlmodel = ct.convert(traced, inputs=[ct.TensorType(name=n, shape=t.shape) for n, t in zip(names, x)],
                       outputs=[ct.TensorType(name="actions")], convert_to="mlprogram",
                       compute_precision=ct.precision.FLOAT16, compute_units=ct.ComputeUnit.ALL,
                       minimum_deployment_target=ct.target.macOS13)
  out = path / "fastact.mlpackage"
  mlmodel.save(str(out))
  print("saved", out)

  placement(mlmodel)

  feed = {n: t.numpy() for n, t in zip(names, x)}
  diff = np.abs(mlmodel.predict(feed)["actions"] - ref)
  print(f"Core ML vs PyTorch (normalized actions): max {diff.max():.4f}, mean {diff.mean():.4f}")
  assert diff.max() < 0.1, "FP16 Core ML drifts from the PyTorch model"  # ~0.1 std of an action: a fraction of a degree

  t = {}
  for unit in ["ALL", "CPU_AND_NE", "CPU_AND_GPU", "CPU_ONLY"]:
    m = ct.models.MLModel(str(out), compute_units=getattr(ct.ComputeUnit, unit))
    t[f"coreml {unit}"] = bench(lambda: m.predict(feed))
  mps = ACTPolicy.from_pretrained(path).to("mps").eval().model
  xm = [a.to("mps") for a in x]
  with torch.no_grad():
    t["pytorch mps fp32"] = bench(lambda: lerobot(mps, *xm).cpu())  # act_worker.py today
  for k, v in t.items():
    print(f"{k:>20}: {v:6.1f} ms")


if __name__ == "__main__":
  main(sys.argv[1])
