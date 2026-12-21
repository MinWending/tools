# 根据修改后的本体参数生成 URDF

用一台人形左右臂标定后的 DH，生成 Mech-Viz 可直接加载的整机 URDF 包。

## 目录

```
根据修改后的本体参数生成URDF/
  生成整机URDF.bat          双击启动，弹出目录选择窗口
  README.md
  tool/
    gen_machine_urdf.py     生成脚本
    half_body_template.urdf 半身标参模板
    meshes/                 带底盘人形网格
    half_meshes/            半身人形网格
  14/ 15/ 16/ 19/           带底盘人形的本机参数（不入库）
  半身2号/                   半身人形的本机参数（不入库）
```

每台机器一个文件夹。文件夹里放左右臂各一份标定 xlsx，可以再套一层序列号目录。

## 使用

1. 双击 `生成整机URDF.bat`，选择一台机器目录，或选择包含多台机器的本目录。
2. 也可以命令行：

```bat
D:\billy\project\Mech-Center_python\python.exe tool\gen_machine_urdf.py 半身2号
D:\billy\project\Mech-Center_python\python.exe tool\gen_machine_urdf.py .
```

脚本使用 `D:\billy\project\Mech-Center_python\python.exe`（Python 3.9）。

生成结果写在所选机器目录下，例如：

- 带底盘：`14\Rokae_Robot_2.1_AR5_14\`
- 半身：`半身2号\MeiKa1.1.2_半身2号\`

包内有 `urdf\` 和 `meshes\`，网格路径为 `package://包名/meshes/...`。

## 机器目录规则

| 目录名 | 机型 | 躯干和头 |
|--------|------|----------|
| 纯数字，如 `14` | 带底盘人形 | 6 轴 |
| 名称含「半身」，如 `半身2号` | 半身人形，无底盘 | 4 轴 |

目录名不符合上面两种时，脚本会拒绝生成。

## 输入 xlsx 规则

- 每台必须正好一条左臂、一条右臂。
- 读取工作表「标定汇总」。
- 「机器人型号」里带 `0.8L` / `08L` 的是左臂，带 `0.8R` / `08R` 的是右臂。
- DH 取 Joint 1 到 Joint 7 的 `α`、`a`、`d`、`θ`。`α`、`θ` 单位是度，`a`、`d` 单位是毫米。
- 第 8 行及 RMSE、TCP 等其它表不参与生成。

## 生成规则

两种机型都只改左右臂 7 个转动关节。躯干、头、肩部安装、法兰、轮子、相机沿用对应机型标参。

### 带底盘人形

- 标参来自脚本内的 `Rokae_Robot_2.1_AR5_v1.1`。
- 网格来自 `tool\meshes`。
- 关节名是 `left_joint_1`…`left_joint_7`、`right_joint_1`…`right_joint_7`。
- 把标定 DH 转成 URDF 关节 origin，7 个臂关节轴都写成 `0 0 1`。
- 关节坐标系变化后，同步改臂连杆的 visual、collision 和 inertial，使网格仍对齐。

### 半身人形

- 标参来自 `tool\half_body_template.urdf`，规则与现场半身 CAD 模型一致。
- 网格来自 `tool\half_meshes`。臂网格是毫米单位，`scale` 为 `0.001`。
- 左臂关节名 `AR5-5_08L-W4C5C11_joint_1`…`7`，右臂 `AR5-5_08R-W4C5C11_joint_1`…`7`。
- 关节轴保持 CAD：J1/J3/J5 为 `0 0 1`，J2/J4/J6 为 `0 1 0`，J7 为 `1 0 0`。
- 只把标定 DH 写进这 14 个臂关节的 origin。visual、collision 仍在 CAD 连杆系，origin 保持 0。
- `body_joint_*`、`head_joint_*`、`left_fixed`、`right_fixed` 和法兰 `xyz="0 0 0.09"` 保持模板原文。

## 不入库内容

`.gitignore` 忽略：

- Python 编译缓存 `__pycache__/`、`*.pyc`
- 各台人形数据目录：数字编号目录，以及名称含「半身」的目录。这些目录里的 xlsx、rpa 和生成出的 URDF 包都不提交。
