# Model Info — `R8_2150`

- **Model ID**: `R8_2150`
- **Source Checkpoint**: `2026-12-25_18-08-32_ag_jump_antiflutter_r8_1225/model_2150.pt`
- **Training Lineage**: `C2_800` → `r2` → `r3` → `r4` (`tall395`) → `r5` (`SCUT_JUMP_STEP20_TUCK=1`, `model_1800.pt`) → `r6` (`final_polish`, `model_1850.pt`) → `r7` (`SCUT_JUMP_ANTI_FLUTTER=1`, `model_1950.pt`) → `r8` (`antiflutter_r8`, `model_2150.pt`)
- **Architecture**: `MLP 35 → 256 → 128 → 64 → 6 (ELU)` (pure proprioceptive, no raycast)
- **ONNX Contract**: FP32, opset 17, `observation [N, 35]` → `raw_action [N, 6]`
- **Assist**: `assist.enabled = False` throughout training and evaluation (pure motor)
- **Verification**:
  - `onnx.checker.check_model(..., full_check=True)`: PASS
  - `generate_reference.py --check-onnx`: PASS (`1081` rows, `max_abs_err = 2.384e-6`)
  - `rl_reference_vectors_r8_2150.h`: PASS (`6` rows, `max_abs_err = 3.576e-7`)
  - TorchScript vs PyTorch: `max_diff = 0.000e+00` (`N=1081`)
