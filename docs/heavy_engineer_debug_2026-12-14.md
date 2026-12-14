# 重装 heavy_engineer 调试记录（2026-12-14）

基线：`feature/vision-va-protocol` @ `0b7f45c`（已包含 `311d050` 移植重装、`124121d`/`8dc4f28` 网页共享内存 seqlock、`790bb32` EKF R(1,1) 修复）。
本次工作分支：`feature/heavy_engineer`。

环境：NUC（i7-1260P，Ubuntu 22.04），相机 Hikrobot MV-CS016-10UC（SN `DA1465128`），串口 by-id
`...2066328A4232-if00`，OpenVINO 检测模型 `opt-1208-001.onnx`（`device_name: CPU`），OpenCV 4.5.4d。

## 一、今晚解决的问题

### 1. 网页端/整机“突然卡死”

**现象**：打开网页调试、目标进入画面后，整机突然失去响应（SSH 连上但等不到 banner），只能拔电。

**定位**：

- `journalctl` 抓到：
  `traps: heavy_engineer[...] general protection fault ... in libopencv_imgproc.so.4.5.4d`
- gdb 抓到的崩溃栈：
  - `detect_net → utils::letterbox → cv::resize → cv::hal::resize → cv::parallel_for_ → imgproc worker`
  - 给聚焦 ROI 加 clone 后，崩溃变成 `detect_net → cv::Mat::clone → copyTo → memcpy`
  - 两次都是**读相机帧像素**时崩的；关闭调试绘制（`debug=false`）照样崩，排除叠加层因素
- 崩溃发生时 `max_infer_num = 5`（最多 5 路检测并行）。进程同时加载两套 TBB：
  `libtbb.so.2`（OpenCV 依赖）和 `libtbb.so.12`（项目 Scheduler 依赖），
  链接时已有 `may conflict` 警告。并发检测 + 双 TBB 环境会破坏帧内存/堆。
- 每次崩溃后 `guard.sh` 一秒重启，重启要重新编译 3 个 OpenVINO 模型（数秒），
  且曾出现重启后 `camera=0`、RSS 以约 400MB/s 上涨（疑似相机帧队列在调度停摆时积压），
  最终把整机拖到换页卡死。

**处理（已在分支中）**：

- `armor_detector.max_infer_num` 5 → **1**（检测串行）。实测 `detect 60 / track 90 / camera 90`，
  延迟 18~20ms，RSS ~780MB 稳定，连续运行 5 分钟以上无崩溃。
- 保留的防护：
  - `src/tasks/base/web.cpp`：目标状态非有限/越界时跳过目标叠加绘制（之前 EKF 发散到 1e7 时会把
    OpenCV 画崩）；aim 点也做有限性检查。
  - `src/tasks/auto_aim/armor_track/armor_target.cpp`：`get_net_focus_roi` 状态合法性检查，
    过小 ROI（<64px）回退全图；`match_armor` 增加代价分项/id 诊断日志。
  - `src/tasks/auto_aim/armor_detect/armor_detector.cpp`：`detect_net` 对非连续聚焦 ROI 先 clone。
- 系统级（NUC 上，未入库）：`~/watchdog.sh`（RSS > 1.5GB 时结束 guard+vision，避免再次拖死整机）、
  `~/direct_run.sh` / `direct_run_args.sh`（加载源码环境后直接运行，不经 guard 重启风暴）。

> 注意：`max_infer_num=1` 是**规避**，不是根因修复；详见“未解决问题 3”。

### 2. 距离解算

- 曾出现显示 3.06m 而实测约 5m；EKF 发散时 `distance_m` 甚至到 1e7。
- 结论：距离是目标中心到 ODOM 原点（云台）的模长，那个 1e7 是 tracker 反复 reset/发散后的旧状态，
  不是标定错误。
- 当前稳定运行时读数 **3.5~3.9m**，与卷尺实测 3~5m 一致（用户确认“距离数据是对的”）。
- 内参（`fx≈2367.18, fy≈2368.17, cx≈740.27, cy≈538.68`）与手眼外参（`tf.camera_in_gimbal` 更新）
  都来自当天的标定结果，本次未再改。

### 3. fire gate / 串口

- 串口重新启用（`serial.enable: true`），`fire_gate_enable: true`；
  无有效追踪时实测 `tracking=false / fire=false`，fire gate 处于 blocked，不会放行。
- `command_guard.profile` 目前仍是 `raw`（绕过所有下发保护），仅调试用；
  **上实弹前必须改回 custom/默认阈值**。

## 二、尚未解决的问题 / 待修改

### 1. 追踪一直 DETECTING ↔ LOST（核心）

状态机：`LOST → init → DETECTING → 连续 10 帧匹配成功 → TRACKING →
超时/失配 → TEMP_LOST → LOST`。

当前实测：`ekf_frames` 始终为 0，每秒十几次 `init target`，状态在 `DETECTING ↔ LOST` 间反复。

诊断日志（`match out of gate`）显示每次匹配代价 255~366，而门限是 50/100，且分项为：

| 项 | 典型值 | 权重 | 贡献 |
|---|---|---|---|
| center_err | 50~72 px | 5 | **250~360（主因）** |
| angle_err | 0.2~0.6 rad | 10 | 2~6 |
| side_err | 0.002~0.12 | 1 | 可忽略 |

并且**最小代价候选始终是 `id=3`，而不是 init 时使用的 `id=0`**。

解读：每次 init 后预测的 0 号板位置与检测到的板差 8~12cm、且匹配器选中的是 3 号板，
说明“状态里的车/板 id 布置”和“检测到的板”不在同一个约定上。待验证的可能原因：

1. init 的 `armor_in_car`（`-r,0,0` + 15° pitch）与 `armor_pose()` 对 0 号板朝向的约定不自洽，
   状态整体转了约 90°（或 yaw 符号相反），预测位置偏一个半径分量；
2. 2 号靶的板宽（133mm）/灯条长（50mm）/15° 倾角与实际不符，PnP 解出的车中心整体偏移；
3. 每次 init 把 `vyaw` 清零，慢速自转速度永远学不出来，形成“init→预测跟不上→失配→LOST”的死循环。

**下一步**：在 `match_armor` 里打印每个候选 id 的“预测投影中心 vs 实测中心”（像素），
先确认 0 号板预测中心是否与检测中心重合；再核对 `armor_pose`/init 约定；
必要时检查/重测装甲板尺寸与倾角。目标已确认：四块都是 2 号板，慢速自转、无平移，画面里通常可见两块。

### 2. 数字分类跳变

- `no2` 为主，但偶发 `no4 / outpost / sentry / no1`（实测一次 35s 窗口：no2 918、outpost 108、no1 11）；
  每次跳变都会触发 init 并重置 `vyaw`。
- 建议：类别迟滞/投票（连续 N 帧同类别才切换），检查数字图（20×28 灰度）的曝光/二值化质量，
  并尽量让遮挡（人腿/身体）离开画面。

### 3. OpenCV 崩溃的根因未修

- `max_infer_num=1` 只是规避，代价是检测率 90→60Hz（`try_acquire` 会跳过部分帧）。
- 待评估/待做：
  - `max_infer_num=2` 是否稳定；
  - 两套 TBB 彻底统一（让 OpenCV 与项目使用同一 TBB / 换 OpenCV 构建 / 避免 OpenCV 在并发路径上用并行）；
  - 或检测改成单线程、不跳帧的消费队列。

### 4. 崩溃后 guard 重启的异常（内存暴涨）

- 崩溃后 guard 重启的进程曾出现 `camera=0 / detect=0`、RSS 约 400MB/s 上涨到 2.9GB 后整机换页卡死。
- 原因未最终确认：怀疑相机帧在 Scheduler 停摆/重启后未消费导致队列积压。
- 目前靠 `watchdog.sh` + 不自动重启规避，需查清重启后流水线为何不消费帧。

### 5. 配置/环境清理

- `command_guard.profile: raw` 待改回安全配置；`fire_gate_enable: true` 保持。
- 配置 `bullet_speed: 13.0`，电调回传为 11.6，请按实际弹速确认。
- 硬断电后相机偶发不枚举（`No USB cameras found`），需重新插拔 USB3 相机。
- 测试用临时配置（`/tmp/he_test*.yaml`、`/tmp/he_fire.yaml`）与 `~/watchdog.sh`、`~/direct_run*.sh`
  未入库；建议整理进仓库 `scripts/`。
- 内参标定倾角范围只有 10~23°（fx 的约束偏弱）；当前距离已验证正确，
  若远距离精度不满意可重新采集带更大倾角的标定数据。

## 三、本次分支文件

- `src/tasks/base/web.cpp`：发散状态跳过目标绘制、aim 点有限性检查。
- `src/tasks/auto_aim/armor_detect/armor_detector.cpp`：非连续聚焦 ROI 先 clone。
- `src/tasks/auto_aim/armor_track/armor_target.cpp`：聚焦 ROI 安全回退 + 匹配代价分项/id 诊断日志。
- `config/heavy_engineer.yaml`：相机 SN / 串口 by-id / 手眼外参 / OpenVINO CPU /
  `ekf_update_stride=5`、`esekf_iter_num=3` / `fire_gate_enable=true` / `record.enable=false` /
  `bullet_speed=13.0`，以及 `armor_detector.max_infer_num: 1`（本次规避崩溃）。
- `config/calibration.yaml`：标定板改棋盘格（11×8，35mm）。
- 本文档。

## 四、回归验证

- 启动：`./run.sh race heavy_engineer heavy_engineer true`（本次测试用临时配置，串口开关按需）+
  `python3 web.py`（`http://192.168.1.101:9000`）。
- 稳定运行：`detect 60 / track 90 / camera 90`，`avg_latency 18~20ms`，RSS ~780MB，
  5 分钟以上无 segfault；网页 MJPEG 实时刷新正常。
- 距离：3.5~3.9m，与实测一致。
- fire gate：无有效追踪时 `fire=false`，gate blocked。
