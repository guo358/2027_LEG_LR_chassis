# Model Info — `R14_3150`（跳跃专项版）

- **Model ID**: `R14_3150`
- **Source Checkpoint**: `2026-12-26_14-13-30_ag_jump_peak_tuck_r14_1226/model_3150.pt`
- **Training Lineage**: `C2_800` → `r2`–`r6` → `r7`–`r11` → `r13` (`model_2900.pt`) → `r14` (`SCUT_JUMP_SPECIALIST=1`, `airborne_tuck_no_extend=-260.0`, `model_3150.pt`)
- **Architecture**: `MLP 35 → 256 → 128 → 64 → 6 (ELU)` (pure proprioceptive, no raycast)
- **ONNX Contract**: FP32, opset 17, `observation [N, 35]` → `raw_action [N, 6]`
- **Assist**: `assist.enabled = False` throughout training and evaluation (pure motor)
- **Verification**:
  - `onnx.checker.check_model(..., full_check=True)`: PASS
  - `generate_reference.py --check-onnx`: PASS (`1081` rows, `atol=rtol=1e-5`)
  - `rl_reference_vectors_r14_3150.h`: PASS (`6` rows, `atol=rtol=1e-5`)
  - TorchScript vs PyTorch: `max_diff = 0.000e+00` (`N=1081`)
