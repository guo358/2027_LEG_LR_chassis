# Model Info — `R6_1850`

- **Model ID**: `R6_1850`
- **Source Checkpoint**: `2026-12-25_04-27-24_ag_jump_final_polish_r6_1225/model_1850.pt`
- **Training Lineage**: `C2_800` → `r2` → `r3` → `r4` (`tall395`) → `r5` (`SCUT_JUMP_STEP20_TUCK=1`, `model_1800.pt`) → `r6` (`final_polish`, `model_1850.pt`)
- **Architecture**: `MLP 35 → 256 → 128 → 64 → 6 (ELU)` (pure proprioceptive, no raycast)
- **ONNX Contract**: FP32, opset 17, `observation [N, 35]` → `raw_action [N, 6]`
- **Assist**: `assist.enabled = False` throughout training and evaluation (pure motor)
- **Verification**:
  - `onnx.checker.check_model(..., full_check=True)`: PASS
  - `generate_reference.py --check-onnx`: PASS (`1081` rows, `max_abs_err = 2.384e-6`)
  - `rl_reference_vectors_r6_1850.h`: PASS (`6` rows, `max_abs_err = 9.537e-7`)
  - TorchScript vs PyTorch: `max_diff = 0.000e+00` (`N=1` and `N=128`)
