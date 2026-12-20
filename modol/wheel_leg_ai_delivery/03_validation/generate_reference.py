"""Recompute golden outputs from the delivered TorchScript, then optionally check ONNX."""
import argparse
from pathlib import Path
import numpy as np
import torch

def generate(x, actor_path):
    model = torch.jit.load(str(actor_path), map_location="cpu").eval()
    assert x.dtype == np.float32 and x.ndim == 2 and x.shape[1] == 35 and np.isfinite(x).all()
    with torch.inference_mode():
        y = model(torch.from_numpy(x)).numpy()
    assert y.dtype == np.float32 and y.shape == (len(x), 6) and np.isfinite(y).all()
    return y

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--check-onnx", action="store_true")
    p.add_argument("--write-reference", action="store_true", help="replace reference_outputs.npy")
    args = p.parse_args()
    here = Path(__file__).resolve().parent
    model_dir = here.parent / "01_model"
    x = np.load(here / "test_inputs.npy", allow_pickle=False)
    y = generate(x, model_dir / "reference_actor.torchscript.pt")
    if args.write_reference:
        np.save(here / "reference_outputs.npy", y, allow_pickle=False)
    else:
        archived = np.load(here / "reference_outputs.npy", allow_pickle=False)
        np.testing.assert_allclose(y, archived, rtol=1e-5, atol=1e-5)
    if args.check_onnx:
        import onnxruntime as ort
        s = ort.InferenceSession(str(model_dir / "policy.onnx"), providers=["CPUExecutionProvider"])
        actual = s.run(["raw_action"], {"observation": x})[0]
        assert actual.shape == y.shape and actual.dtype == np.float32 and np.isfinite(actual).all()
        np.testing.assert_allclose(actual, y, rtol=1e-5, atol=1e-5)
        print(f"PASS: {len(x)} rows, max absolute error {np.max(np.abs(actual-y)):.9g}")
