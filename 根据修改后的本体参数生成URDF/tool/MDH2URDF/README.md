# mdh2urdf

把 MDH 标定写进 URDF 的小工具。

## 使用步骤

1. **标定参数写在 JSON**里，默认文件：`config/mdh_calibration.json`，只需一个 `MDH` 数组：

   ```json
   {
     "MDH": [
       { "a_im1": 0.0, "alpha_im1": 0.0, "d": 0.2855, "theta": 0.0 },
       "..."
     ]
   }
   ```

   每行字段：`a_im1`、`alpha_im1`、`d`、`theta`（长度 **m**，角度 **rad**）。行数等于关节数；若多一行，则最后一行作为 TCP（末端固定行）。

2. **原始 URDF 放在 `urdf/` 目录下**。

3. **执行脚本**（需已安装 `numpy`）：

   ```bash
   pip install numpy
   python scripts/apply_mdh_to_urdf.py
   ```

   生成的新 URDF 也在 **`urdf/`** 下，文件名为 **`原文件名_mdh.urdf`**（若已存在会自动加 `_v2`、`_v3`…）。

`urdf/` 里有多个 `.urdf` 时，请指定输入输出，例如：

```bash
python scripts/apply_mdh_to_urdf.py --in urdf/某文件.urdf --out urdf/某文件_mdh.urdf
```
