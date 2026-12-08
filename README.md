# GMSL 四相机 360° 环视

在树莓派 5 上，将车体前、后、左、右四路 GMSL 相机画面合成为实时 2D 鸟瞰图。项目包含四路预览、镜头标定、地面投影和拼接调整。

![树莓派上的四路鸟瞰融合效果，中央黑区是相机未覆盖的区域](images/birdview-result.png)

## 目录结构

```text
gmsl_surround_view/
├── calibration/   # 相机内参标定和地面投影标定
├── preview/       # 四路预览、相机方向绑定和鸟瞰融合
├── yaml/          # 方向映射、各路标定参数和鸟瞰布局
├── images/        # README 配图
└── README.md
```

## 运行准备

- 树莓派 5、支持四路输入的 GMSL 扩展板和四个广角摄像头。本案例使用 **1280×960、UYVY** 采集。
- 先安装适配扩展板的 GMSL 驱动，断电接好四路摄像头，再上电确认驱动能识别它们。使用已预装驱动和依赖的配套镜像时，可直接进入项目目录。
- 准备一块平整的棋盘格标定板。本例使用 **10×7 个方格、9×6 个内角点、每格 20 mm** 的棋盘。自行打印时请实测方格边长。
- 从树莓派图形桌面打开终端，先关闭占用同一组相机的其他程序。切换操作步骤前，先退出上一个窗口。

如果自行搭建 Raspberry Pi OS，安装已启用桌面显示的 OpenCV 和本项目所需的 Python 库、媒体配置工具。

```bash
sudo apt update
sudo apt install python3-opencv python3-numpy python3-yaml v4l-utils
```

以下命令在项目根目录运行。如果项目位于用户主目录，可以这样进入。

```bash
cd ~/gmsl_surround_view
```

## 快速启动

如果这套相机的接线、安装位置和标定参数都已确认，可以直接启动实时鸟瞰。

```bash
python3 preview/align_birdview.py
```

四路就绪后窗口显示 `Live`。首次使用请依次完成下面四步。

| 步骤 | 启动命令 | 保存内容 |
| --- | --- | --- |
| 1. 绑定方向 | `python3 preview/preview.py` | `yaml/camera_routes.yaml` |
| 2. 标定内参 | `python3 calibration/calibrate_camera.py` | 各路内参、畸变系数和所选镜头模型 |
| 3. 标定地面投影 | `python3 calibration/calibrate_projection.py` | 各路 YAML 内的地面投影矩阵 |
| 4. 对齐并融合 | `python3 preview/align_birdview.py` | `yaml/birdview_layout.yaml` 内的位姿和显示比例 |

## 1. 绑定相机方向

```bash
python3 preview/preview.py
```

1. 确认四路都有实时图像。短暂遮住一枚镜头，观察哪块画面变暗，以此对应它在车体上的实际位置。
2. 点击窗口，按 **M**，再依次点击 **前（`front`）→ 后（`back`）→ 左（`left`）→ 右（`right`）**。左右以面向车头时为准。选错时按 **Esc** 取消，然后重新选择。
3. 按 **Enter** 保存。看到 `Mapping saved` 后再次核对方向，按 **Q** 退出。

`yaml/camera_routes.yaml` 记录的是 CSI 总线 `bus` 和采集通道 `channel`。程序根据两者查找当前的 `/dev/videoN`。更换接线后，请重新确认方向，并检查标定文件是否仍对应各自的镜头。

## 2. 标定镜头内参和畸变

```bash
python3 calibration/calibrate_camera.py
```

1. 从前摄开始，把完整棋盘放入画面。出现彩色角点后保持约半秒，程序会自动采样。每次采样后移动、倾斜棋盘或改变距离，让样本覆盖画面中部和四周。
2. 每路采满 **12 组**后会自动计算并显示校正预览。两种模型都计算成功时，可按 **M** 比较普通针孔（`pinhole`）和鱼眼（`fisheye`）的结果。重点看边缘直线是否平直，同时参考 `RMS`。
3. 如果还需补样，按 **Space** 回到采样界面，移动棋盘后再按 **Space** 采一组，按 **C** 重新计算。
4. 按 **S** 保存当前模型。看到 `Saved front.yaml` 后，按 **R** 切换下一路。四路分别保存后，按 **Esc** 退出。

![镜头内参标定时的棋盘角点](images/intrinsic-corners.png)

各方向使用同名的 YAML 文件。相机内参矩阵保存在 `camera_matrix`，畸变系数保存在 `dist_coeffs`。重新保存内参后，该路需要重新做第 3 步的地面投影。

退出标定窗口后，可以同时检查四路去畸变效果。检查完成按 **Q**。

```bash
python3 preview/preview.py --undistorted
```

![前后左右四路去畸变预览](images/undistorted-preview.png)

## 3. 标定地面投影

将棋盘平放在当前相机正前方的水平地面上，左右居中，长边横向。保持相机固定，按实际尺寸核对 `yaml/birdview_layout.yaml` 中的 `board` 参数。

| 参数 | 示例值 | 含义 |
| --- | --- | --- |
| `inner_corners` | `[9, 6]` | 本版本使用的横向和纵向内角点数量 |
| `square_mm` | `20` | 方格实际边长，单位为毫米 |
| `near_edge_mm` | `90` | 从镜头正下方沿地面量到黑白图案近边的距离，白边不计入 |

例如，图案近边距镜头地面落点 90 mm，近排内角点再往前一格，所以近排距原点 110 mm。按同样的尺寸，远排距原点 210 mm，左右两列距中心线各 80 mm。这四个实际位置是程序计算投影矩阵的参照。

```bash
python3 calibration/calibrate_projection.py
```

1. 在去畸变画面中确认棋盘清晰，按 **Space** 冻结。
2. 依次点击 **近左 → 近右 → 远左 → 远右**。选择距黑白图案边缘各一格的四个外围内角点。图中的红框标示选点区域。
3. 第四点选完后进入实时地面投影。检查棋盘边线是否平行、近远方格大小是否接近。按 **1–4** 选择角点，点击右侧 **X/Y** 的加减按钮，每次微调一个原图像素。需要重选时按 **Space** 重新冻结。
4. 按 **S** 保存。看到 `Saved front.yaml` 或相应方向的文件名后，按 **R** 换路。四路都保存后按 **Q** 退出。

![地面投影选点，红框标出四个外围内角点围成的区域](images/projection-corner-order.png)

![完成四点后检查棋盘俯视图，并在右侧微调角点](images/projection-adjustment.png)

`project_matrix` 是从去畸变像素到相机局部地面坐标的 3×3 单应矩阵。地面坐标以毫米为单位，向右为 X 正方向，向前为 Y 正方向。

退出投影标定后，可以单独查看四路地面投影。这个窗口中每路相机朝外的方向都朝上，显示比例为每像素 1 mm。检查完成按 **Q**。

```bash
python3 preview/preview.py --projected
```

![四路各自的地面投影预览](images/projected-preview.png)

## 4. 对齐并融合四路画面

先在相邻相机都能拍到的地面上找一条地砖缝，或者贴一段直胶带，作为拼接参照。

```bash
python3 preview/align_birdview.py
```

1. 四路画面就绪后会自动实时合成，车头朝向画面上方。按 **1 / 2 / 3 / 4** 分别选中前、后、左、右相机。
2. 用**鼠标拖动**或**方向键**移动当前相机的投影视图。标线有夹角时，按 **[ / ]** 微调旋转，每次 **0.5°**。逐一检查相邻画面中的标线是否接得上。
3. 按 **B** 比较两种融合过渡，默认使用较窄的过渡。按 **-** 扩大显示范围，按 **+** 或 **=** 放大查看细节。
4. 确认后按 **S** 保存，看到 `Saved` 后按 **Q** 退出。下次可以直接启动本脚本。

布局保存到 `yaml/birdview_layout.yaml`。每路相机的位置和朝向是 `x_mm`、`y_mm`、`heading_deg`，显示比例是 `birdview.mm_per_pixel`。拼接的车体坐标向右为 X 正方向、向前为 Y 正方向，朝向角从 X 正方向逆时针计算。**B** 选择的过渡方式在当前窗口内生效。

## 核心流程

```mermaid
flowchart LR
    A[四路 GMSL 原图] --> C[映射到同一地面画布]
    B[内参、畸变、地面投影和相机位姿] --> C
    C --> D[估计重叠区域亮度差]
    D --> E[亮度补偿与加权融合]
    E --> F[实时彩色鸟瞰图]
```

- **定位并取图**。四个采集线程分别更新最新帧，[camera_routes.py](preview/camera_routes.py) 根据物理通道分配方向，[preview.py](preview/preview.py) 提供四路预览。
- **计算查找表**。[calibrate_camera.py](calibration/calibrate_camera.py) 估计镜头参数，[calibrate_projection.py](calibration/calibrate_projection.py) 根据去畸变图中的四个点求地面投影。拼接时，程序从输出地面位置反查各路原图坐标，再用 OpenCV `remap` 采样。落在有效视野和原图边界内的像素才参与融合。
- **补偿亮度并融合**。[align_birdview.py](preview/align_birdview.py) 根据重叠区域的亮度估计每路增益，目标增益限制在 0.7–1.4，补偿应用于彩色图像。融合权重来自输出像素到各路有效区边缘的距离。例如两路距离分别是 20 和 10 像素，默认平方权重为 80% 和 20%。

## 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 没有弹窗 | 在树莓派图形桌面打开终端运行，确认 OpenCV 支持窗口显示。 |
| 无法绑定方向，或一直显示 `Waiting for four live frames` | 关闭占用相机的程序，用原始四路预览逐路检查。断电后核对扩展板、线缆和驱动。 |
| 报错提示先保存地面投影 | 检查四个方向的 YAML，确认每路都已完成第 3 步并按 **S**。仓库中的示例参数需与当前镜头、接线、安装位置匹配。 |
| 去畸变后直线仍弯曲 | 补采棋盘在边缘、不同远近和倾角下的样本，重新选择模型后保存，再更新该路地面投影。 |
| 俯视棋盘仍呈梯形 | 检查棋盘是否平放、`near_edge_mm` 是否量到图案近边，以及四个角点的选择顺序。 |
| 地砖缝错位，或者行人和桌腿有双影 | 地砖缝错位时先核对单路投影，再调整拼接平移和角度。高出地面的物体存在视差，可用贴在地面上的标线判断对齐效果。 |
| 车体附近或画面边缘出现黑区 | 该区域没有有效相机画面覆盖。检查镜头角度和投影范围，调整安装后重新标定受影响的相机。 |
