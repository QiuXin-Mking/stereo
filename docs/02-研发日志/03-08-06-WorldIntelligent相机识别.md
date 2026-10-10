# World Intelligent 相机识别

> 研发日志子需求 · 由 git 提交历史重构（stereo 无 Trellis PRD）
> 落地提交：`fea5e21`（identify frames）· `ac2187a`（resolve profiles）· `08999e0`（show status），均 2026-08-06
> 核心文件：`src/stereo_calibrator/camera_profile.py`、`camera_backend.py`、`headless.py`、`capture.py`、`README.md`（「World Intelligent 相机识别」章节）

## Goal

自动识别「World Intelligent」双目相机：通过左侧 160px 码带特征检测确认设备身份，并采用固定裁剪布局（`160:2080` 左眼 / `2080:4000` 右眼）分割左右眼，保证标定与实际运行使用完全一致的裁剪范围。

## Background / 已确认事实

- 2026-08-06 落地三步：`fea5e21` 帧级识别、`ac2187a` RK3588 上解析 profile、`08999e0` 状态展示。
- World Intelligent 相机单帧 `4000×1200` SBS，左侧 160px 为 IMU 码带，左右眼各 `1920×1200`。
- 设备 V4L2 名称历史上为 `DECXIN Camera` / `SLZH USB3.0 Camera`，现场部署为 `Kilen LynxEye T1`，均共享同一套已验证的 `4000×1200 + 160px` 布局。

## Requirements

### 160px 码带特征检测（`camera_profile.py`）

- `has_world_intelligent_code_band`：灰度化后统计左侧 160px 带内暗像素（灰度 `< 12`）比例 ≥ 0.35，且比相邻 160px 带的暗像素比例高出 ≥ 0.25，即确认码带存在。
- `WORLD_INTELLIGENT_BAND_WIDTH = 160` 作为固定码带宽度常量。

### 相机 profile 解析

- `detect_camera_profile` 按「设备名 + 尺寸」双重匹配：名称命中 `decxin camera` / `slzh usb3.0 camera` / `kilen lynxeye t1` / `lynxeye t1` 之一，且帧尺寸严格等于 `4000×1200`，再通过码带检测即返回 `world` profile（`per_eye 1920×1200`、`split_kind "world"`）；否则返回通用 `generic stereo`（`per_eye width//2`、`split_kind "equal"`）。
- 名称与尺寸匹配但码带检测失败时抛错，阻止退化为普通等分裁剪。

### 固定裁剪布局

- `split_profile_frame`：`world` 布局固定为 `left = frame[:, 160:2080]`、`right = frame[:, 2080:4000]`，校验左右眼尺寸为 `1200×1920`，并支持 `swap_eyes` 交换；`equal` 布局走 `split_sbs` 对半切。

### 状态展示（`08999e0`）

- headless 状态机与 Web 页面新增 `camera_label`、`per_eye`、`code_band` 三项，实时展示设备标签、单眼分辨率与码带检测结果；README 记录识别三条件与固定布局。

## Acceptance Criteria

- [x] 三条件全部满足（设备名 + `4000×1200` + 160px 码带检测）才设 `world intelligent`（`fea5e21` + `tests/test_camera_profile.py`）。
- [x] 固定裁剪 `160:2080` / `2080:4000` 正确分割左右眼并校验尺寸（`split_profile_frame`）。
- [x] 名称+尺寸匹配但码带失败时显式报错，不执行普通等分（`detect_camera_profile` 抛错路径）。
- [x] 状态展示设备标签、单眼分辨率、码带检测结果（`ac2187a` / `08999e0` + `tests/test_headless.py` / `tests/test_web.py`）。
- [x] 现场部署设备 `Kilen LynxEye T1` 被正确识别为 World Intelligent（`WORLD_INTELLIGENT_DEVICE_NAMES` 覆盖该名称）。

## Key Decisions

1. **码带特征检测作为最终判据（不只靠设备名）**：用帧级暗带特征确认码带真实存在，识别准确率更高、结果更可靠。
2. **固定裁剪布局写死 160 / 2080 / 4000**：左右眼主点与校正映射稳定，标定与生产运行使用同一裁剪范围，内参可直接复用。
3. **名称+尺寸匹配但码带失败即停止**：宁可停止采集也不错误等分，保证进入标定的数据一定是正确的裁剪。
