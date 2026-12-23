# Auto Aim 2.0

一个用 C++17 和 OpenCV 4 实现的机器人装甲板视觉识别项目。可以用图片、录像、普通摄像头或 RealSense 观察红蓝灯条，逐帧输出图像坐标和可用的深度信息。程序只输出识别结果，不发送设备控制指令。

本分支沿用 [2019 年原版](https://github.com/Shangzheng98/auto_aim/tree/9adf03eecc6488286abf28ce88c016963645a874) 的轮廓、椭圆拟合和灯条几何配对思路。原版最后一次提交提到了鲁棒性测试。现在有一个无需相机就能复现第 101 帧行为的例子。

## 快速开始

需要 C++17 编译器（建议 GCC 9+）、CMake 3.16+、OpenCV 4 的开发包。默认构建无需图形界面或 RealSense SDK。以下命令适用于 Ubuntu 22.04 / 24.04。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake git libopencv-dev
git clone --branch auto-aim-v2 --single-branch https://github.com/Shangzheng98/auto_aim.git
cd auto_aim
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
./build/auto_aim --demo --config config/default.yml > demo.csv
```

已在本地克隆仓库时，可在干净的工作区执行 `git fetch origin` 和 `git switch auto-aim-v2`，从 CMake 配置步骤继续。

**看第 101 帧。** 演示第 1 帧只有一对红灯条，中心为 (120, 240)。从第 2 帧起，另一对灯条出现在 (320, 240)，此后画面保持不变。用下列命令查看全图复扫前后的输出。

```bash
awk -F, 'NR == 1 || ($1 >= 100 && $1 <= 102)' demo.csv
```

| 帧号 | 搜索范围 | 配对数 | 选中中心 u_px |
| --- | --- | ---: | ---: |
| 100 | 局部 | 1 | 120 |
| 101 | 全图 | 2 | 120 |
| 102 | 局部 | 1 | 120 |

全图复扫会扩大搜索范围，选取结果时仍参照最近一次有效观测。这里的预期是优先保持连续性。首次识别、显式重置、画面尺寸变化或连续丢失达到上限时，从画面中心重新选择。

## 输入与输出

一次选择一种输入，可附加 `--limit N` 限制帧数，或用 `--quiet` 只看汇总。输入文件需替换成本机的实际路径。

```bash
./build/auto_aim --input frame.png
./build/auto_aim --input session.mp4 --config config/default.yml > session.csv
./build/auto_aim --camera 0 --limit 300 --quiet
./build/auto_aim --help
```

标准输出为 CSV，诊断和计时汇总走标准错误。未检出时 `found=0`，坐标列留空。普通图片、视频和 USB 摄像头只有二维结果。

| CSV 列 | 含义 |
| --- | --- |
| frame, found, candidates | 从 1 起算的帧号、本帧是否有观测、当前搜索范围内去重后的候选数 |
| u_px, v_px | 图像左上为原点的全图像素坐标，向右和向下为正 |
| depth_m | 对齐深度图上中心邻域内有限正值的中位数，单位米 |
| x_m, y_m, z_m | 反投影得到的相机坐标，单位米。缺少有效内参或反投影失败时留空 |
| roi_x, roi_y, roi_w, roi_h | 本帧实际搜索区域，单位像素 |
| process_ms | 单帧识别、选择和深度采样耗时，单位毫秒 |

汇总中 `frames` 和 `detected` 统计整次运行，P50 和 P95 统计最近至多 4096 帧。计时排除采集等待、RGB-D 配准、预览、文件读写和 CSV 输出。检测帧数不代表识别准确率，合成演示的耗时也不能推算设备端到端帧率。

### 可选预览

```bash
cmake -S . -B build-gui -DCMAKE_BUILD_TYPE=Release -DAUTOAIM_WITH_GUI=ON
cmake --build build-gui --parallel
./build-gui/auto_aim --input session.mp4 --show --quiet
```

需要 OpenCV highgui 和图形会话。橙框表示搜索区域，绿框和白点表示当前观测。单图按键退出，视频或相机按 Q（小写）或 Esc 退出。回放按处理速度运行。

### 可选 RealSense

安装带 `realsense2Config.cmake` 的 [librealsense 2 SDK](https://github.com/realsenseai/librealsense)。确保相机支持给定的 BGR8 和 Z16 组合。默认沿用原版请求的 640×480、60 FPS，可按设备调整。

```bash
cmake -S . -B build-rs -DCMAKE_BUILD_TYPE=Release -DAUTOAIM_WITH_REALSENSE=ON
cmake --build build-rs --parallel
./build-rs/auto_aim --realsense --width 640 --height 480 --fps 30 --limit 300 > rgbd.csv
```

适配器按实际行跨度读取数据，先将深度对齐到彩色画面，再换算成米。它使用对齐后的内参反投影，不按传感器数组下标设置增益、曝光或激光功率。遇到无法逆投影的 Modified Brown-Conrady 模型时保留有效深度，XYZ 留空。请用已知距离的静态标记独立验证配准、空洞和边界误差。小窗口的中位数仍可能受背景影响。

## 配置和代码结构

[config/default.yml](config/default.yml) 使用 OpenCV YAML 格式。省略字段继承内置默认值，未知键、重复键和不合法的类型或范围会报错。保留第一行的格式声明。例如，检测画面中的蓝色灯条并关闭局部搜索时可用下面的配置。

```yaml
%YAML:1.0
---
color: blue
use_roi: 0
```

| 模块 | 责任 |
| --- | --- |
| [app/source.cpp](app/source.cpp)、[app/realsense.cpp](app/realsense.cpp) | 接入文件、摄像头和可选 RGB-D 数据，管理帧内存 |
| [src/detector.cpp](src/detector.cpp) | 用峰值通道筛选亮区，按轮廓上满足颜色条件的点占比过滤，再拟合椭圆 |
| [src/matcher.cpp](src/matcher.cpp) | 用对称高度比、当前灯条对的倾角差和中间区域亮度筛选，按代价贪心去重 |
| [src/pipeline.cpp](src/pipeline.cpp) | 保存单路视频的历史观测，管理逐级扩张的 ROI、全图复扫和丢失恢复 |
| [src/depth.cpp](src/depth.cpp) | 处理边界、无效深度和中位数采样 |
| [app/main.cpp](app/main.cpp) | 解析参数、运行演示、输出 CSV 和可选预览 |

**集成到其他程序**时，每个输入流各建一个 `autoaim::Pipeline`。将 CV_8UC3 的 BGR 图像放进 `autoaim::Frame` 后调用 `process`，切换视频或跳转到新时间点后调用 `reset()`。如果提供深度，必须先对齐到彩色图，使用同尺寸的 CV_32FC1 米制深度。只在有有效深度和反投影函数时尝试生成 XYZ。

## 回归测试与局限

- [视觉测试](tests/vision_test.cpp) 覆盖单像素扰动、白条误报、红蓝区分、配对排列、周期复扫、丢失恢复、重置和分辨率变化。
- [深度测试](tests/depth_test.cpp) 用合成深度与已知投影验证单位、边缘采样和缺失值传播，无需设备。
- [输入测试](tests/source_test.cpp) 验证中文路径单图、灰度转换、视频结束和错误路径。系统缺少 MJPEG 编解码器时会明确跳过视频样例。
- [配置测试](tests/config_test.cpp) 验证默认值、部分覆盖以及非法配置。CTest 还会运行内置演示和参数冲突检查。

当前使用几何规则和最近观测位置，交叉、遮挡或强反光下仍可能发生误配。轮廓颜色占比 0.5、最短与最长灯条高度比 0.7、满 15 帧丢失后恢复全图等是起始值。建议保留一组固定实拍片段，对比空场每分钟误报数、可见帧漏检率、身份切换次数、恢复帧数与 P95 处理时间，再调整参数。
