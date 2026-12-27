# 房间地图 / 重定位使用教程

这份文档面向使用者，讲怎么从零开始让 Pimax Crystal 在 Linux 上记住房间，并在下次启动时恢复原点。设计细节见 [`ROOM-MAP.md`](ROOM-MAP.md)，代码在 [`roommap/`](../roommap/)。

## 它解决什么问题

Basalt（`pimax_p3c` 用的 VIO）每次启动都会新建一个世界坐标系，原点在头显启动时的位置。于是：

- SteamVR 的 chaperone（安全区）每次都被认为“移动了”，要重画。
- WayVR 的窗口、桌面位置每次都要重新摆。

这个功能会：

1. 第一次使用时保存一张房间地图（关键帧 + 3D 点 + ORB 描述子）。
2. 之后每次启动识别房间，算出一个 yaw + 平移偏移。
3. 把偏移写进 `pimax-anchor.offset`，Monado 把它应用到 head pose。

结果就是：**原点、窗口、安全区都回到上次的位置**。

## 前置条件

- 已安装带 roommap 的包（`p3c-extended`，`/usr/bin/p3c-roommap`）或通过 `scripts/install.sh` 安装（`~/.local/bin/p3c-roommap`）。
- Monado 的 `pimax_p3c` 带 `PIMAX_ANCHOR` 和 `PIMAX_ROOMMAP_FRAMES`（本仓库锁定的 Monado fork 已包含，本地修复见 `patches/local/monado/0006`）。
- Envision 带房间地图钩子（本仓库锁定的 Envision fork 已包含；配置路径、手动重定位和显式尺寸由本地 `envision/0002` 叠加在上游 Capture 上提供）。
- 不需要手动准备标定文件：Monado 启动 SLAM 后会写出 `$XDG_RUNTIME_DIR/pimax-p3c/calibration.json`；也可以用 `--calib` 指定其他 JSON（格式见 `ROOM-MAP.md` 的 “Calibration JSON”，也接受 Basalt 的 `intrinsics` + `T_imu_cam`）。

检查二进制：

```bash
p3c-roommap 2>&1 | head          # 不带参数时打印用法
strings "$(command -v monado-service)" | grep -E 'PIMAX_ANCHOR|PIMAX_ROOMMAP_FRAMES'
```

## 配置

默认不需要设置任何环境变量：

- `PIMAX_ROOMMAP` 默认开启（`1`）；设为 `0` 关闭房间地图、anchor、帧环和 Envision 钩子。
- `PIMAX_ANCHOR` 和 `PIMAX_ROOMMAP_FRAMES` 默认跟随 `PIMAX_ROOMMAP`；各自设为 `0` 可单独关闭 anchor 偏移或相机帧环。
- `PIMAX_ROOMMAP_BIN`：默认先找 `~/.local/bin/p3c-roommap`，否则在 `PATH` 中找 `p3c-roommap`（发行包安装在 `/usr/bin/p3c-roommap`）。
- `PIMAX_ROOMMAP_MAP`：默认 `${XDG_DATA_HOME:-~/.local/share}/pimax-roommap/room`；目录内有 `map.bin`、`room.json` 和后续的 `room-setup.toml`。
- `PIMAX_ROOMMAP_CALIB`：默认 `$XDG_RUNTIME_DIR/pimax-p3c/calibration.json`；Monado 启动时自动写出。
- `PIMAX_ROOMMAP_BUILD`：默认 `1`；设为 `0` 可禁止无地图时自动运行 60 秒建图。
- `PIMAX_ROOMMAP_MIN_POINTS`：默认 `100`；低于该点数的地图会被视为需要重建。
- `PIMAX_ROOMMAP_DRIFT_FIX`：默认 `1`；设为 `0` 关闭会话内周期漂移校正（仍保留启动时的单次定位）。
- `PIMAX_ROOMMAP_DRIFT_INTERVAL_S`：默认 `30` 秒（限制 5–300 秒）；会话内重新识别房间并校正慢漂移的间隔。

需要覆盖路径时，在 Envision 的环境变量里写**绝对路径**（这些值不会做 shell 展开，`~` 不会变成主目录）。例如使用包安装时通常无需设置 `PIMAX_ROOMMAP_BIN`，因为 `PATH` 已能找到 `/usr/bin/p3c-roommap`。自动钩子读取所选 profile 的有效环境（profile 覆盖全局偏好）；Environment 页的手动按钮和地图摘要目前只读取全局偏好。

## 第一次使用：自动建图

1. 戴上头显，按 Envision 的 **Play** 或 **Work**。
2. Monado 启动后，Envision 等待 head ring 出现活着的 `monado-service`，再等标定文件写出（最多 5 秒）。
3. 如果默认地图目录的 `map.bin` 不存在（或点数低于 `PIMAX_ROOMMAP_MIN_POINTS`），且 `PIMAX_ROOMMAP_BUILD` 未设为 `0`，它会自动运行 `p3c-roommap live-build --out <地图目录> --calib <标定> --seconds 60 --min-points 100`。
4. 在这 60 秒里：
   - 慢慢转头，看四周的墙、家具、天花板、地板。
   - 慢慢走动，让 4 个相机都看到有纹理的表面。
   - 不要只站着转，也不要跑太快。
5. 60 秒后地图保存，然后自动 `live-apply` 应用偏移。

之后每次启动先做一次 `live-apply`，通常几秒内完成。默认还会在会话中按间隔重新识别房间并平滑消除缓慢的世界漂移（见下文“会话内防漂移”）。

## 手动建图（可选）

不想等 Envision 自动跑，或者想用录制的数据：

```bash
# 从头显实时建图（Monado 正在跑）
p3c-roommap live-build \
  --out ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" \
  --seconds 60

# `--seconds` 是采集上限：至少 15 秒后，若已有至少 8 个关键帧、200 个三视角以上候选地标、
# 至少 6 个 30° 朝向分区和 0.4 m 的位置跨度，并且当前地图已经能自动识别地面、推断出
# 四边有障碍覆盖的可活动区域，live-build 才会提前结束并开始精化；
# 否则继续采集到 `--seconds` 上限。结束时打印总耗时和精化耗时。

# 或从离线帧序列 + tracking.csv
p3c-roommap build \
  --frames frames \
  --tracking tracking.csv \
  --calib calib.json \
  --out room/
```

帧目录格式：

```
frames/000000/cam0.pgm ... cam3.pgm
frames/000001/cam0.pgm ...
```

也支持 `.png`，或 `frames/000000_cam0.png` 这种扁平命名。

构建会并行提取每个关键帧各相机的特征，并在结束时并行精化多视角地标。帧携带的头部姿态四元数会在 Monado 写入和 roommap 解析两端归一化；无法构成有效旋转的帧会被跳过，不会再让整个地图在保存阶段失败。

如果自动检测地面或活动区仍然失败，Envision 的 **地面与房间中心** 行会显示 `setup capture` 返回的具体原因；按提示在 **游玩区域宽度/深度** 填入实测的安全尺寸后重新 Capture，不需要删掉地图。

`tracking.csv` 每行：

```csv
time_ns,px,py,pz,qx,qy,qz,qw
```

## 日常使用

直接按 Play/Work。Envision 会在 Monado 起来后：

1. 等 `pimax-anchor.head` 的 pid 属于活着的 `monado-service`（默认最多 120 秒，`PIMAX_ROOMMAP_WAIT` 可改）。
2. 等 `calibration.json` 出现（最多 5 秒）。
3. 需要时先自动建图；随后每 2 秒重试 `p3c-roommap live-apply --map ... --calib ... --apply`（从钩子启动起总计 300 秒预算）。
4. 成功时写 `$XDG_RUNTIME_DIR/pimax-anchor.offset`，Monado 应用到头部、手柄和 gaze。
5. 默认开启会话内防漂移时，成功后再每隔 `PIMAX_ROOMMAP_DRIFT_INTERVAL_S`（默认 30 秒）运行一次 `live-apply --apply --seconds 2 --min-frames 3 --min-correction-cm 3 --min-correction-deg 0.5 --max-correction-cm 300 --max-correction-deg 45`，直到 `monado-service` 退出。

首次定位阶段钩子会在 Monado 运行期间持续重试 `live-apply`，最多 5 分钟预算：服务刚起来时通常还没戴头显，
前几次只能看到桌面/天花板，失败是正常的；戴上头显、看向房间后，下一次尝试就会成功。

## 会话内防漂移

Basalt/SLAM 只有视觉惯性相对定位，长会话里世界帧会缓慢累积平移/偏航漂移；启动时的 `pimax-anchor.offset` 只应用一次，之后的漂移不会被约束。开启 `PIMAX_ROOMMAP_DRIFT_FIX`（默认开启）后：

- 首次定位成功后，钩子每个间隔在后台（`nice -n 10`）重新匹配已保存房间地图。候选偏移相对当前偏移在当前头部位置的平移差和偏航差都低于 `3 cm / 0.5°` 时跳过；超过 `300 cm / 45°` 视为错误匹配并拒绝写入；中间范围写回偏移。
- 漂移检查现在采满整个时间窗，用每帧曝光时刻随帧记录的原始 SLAM 位姿，把窗口内所有帧的 2D-3D 观测联合拟合到同一个 `room_from_slam`（偏航+平移），而不是把逐帧独立 PnP 结果平均。日志会打印联合解：内点数、帧数、RMS、95% 位置/偏航误差以及时间窗前后两半的差异。
- 只有联合解的 95% 误差不超过位置 `1 cm`、偏航 `0.15°`，且前后两半在不确定度内一致，并且地图是带多视角质量标记的新版地图（至少 100 个经三视角以上精化、残差达标的地标）时，候选才可能被用于校正。否则记录 `live: drift skip: recognition precision insufficient` 或地图未验证并跳过。
- **自动写入目前处于验收前保护状态**：即使上述门限全部通过，也只有设置 `PIMAX_ROOMMAP_DRIFT_PRECISION_ACK=1`（仅用于实机重复性/运动精度验收）才会写偏移；默认只记录候选。完成实机静态重复性、变速度运动和时间对齐验收前，不要设置该变量。
- **地图必须重建**：新版地图格式会在每个地图点保存地标编号，`build` 和 `live-build` 会把跨帧观测关联到同一地标并用多视角重投影精化，记录多视角地标数和 `drift trusted`。旧版地图仍可读取和用于启动/手动定位，但不会触发自动漂移校正。重建时可使用 `p3c-roommap live-build`（新帧带曝光时刻 SLAM 位姿）或带时间戳帧和追踪 CSV 的 `build`（追踪位姿按帧时间插值）。
- 在线帧环格式同步升级为 version 2（每帧携带曝光时刻原始 SLAM 位姿，Monado 本地补丁 `0010`）；新 roommap 会拒绝旧版帧环，Monado 驱动与 roommap 必须一起更新。
- 漂移校正写出的偏移带可选行 `smooth 1`。Monado 的 `Anchor` 会把旧偏移到新偏移的过渡限制在 `0.15 m/s`、`6°/s` 且至少 `0.5 s`，对头部、双手柄和 gaze 同步平滑应用，不产生瞬移。旧的三行偏移文件（无 `smooth 1`）和启动/手动重定位仍即时生效。
- 钩子日志记录 `live: drift correction ...`、跳过的 `live: drift skip ...`（限速记录）和失败原因；失败或用户正在快速运动导致帧不一致时不会写文件，下一轮重试。

**GUI**：Envision → **环境 → 房间与追踪** 新增 **使用中持续校正世界漂移** 开关、**漂移校正间隔（秒）** 和 **上次漂移校正** 状态行，后者显示本会话最近一次自动校正量。更改在下次启动时生效。

## 排查钩子

钩子每次按 Play 都会重写自己的日志文件（不在 Envision 的日志轮转里）：`$XDG_RUNTIME_DIR/p3c-roommap-hook.log`（通常是 `/run/user/<uid>/p3c-roommap-hook.log`）。

```bash
cat "$XDG_RUNTIME_DIR/p3c-roommap-hook.log"
```

每行带 `+N.NNs` 相对时间，最后一次运行完整留痕。按顺序看：

1. 文件不存在或为空 → 钩子没被调用（Play 没走到 `start_xrservice`，或装的 Envision 没有钩子）。
2. `skipped: no Pimax USB headset detected`、`disabled by configuration`，或 `disabled; p3c-roommap binary not found` / `FAIL: configured PIMAX_ROOMMAP_BIN not found: ...` → 启动时没有识别到头显、`PIMAX_ROOMMAP`/`PIMAX_ANCHOR`/`PIMAX_ROOMMAP_FRAMES` 关闭了钩子，或二进制路径不对。
3. 看 `bin=... map=... calib=... calib.exists=... bin.exists=...` 一行，或 `FAIL: calibration file missing: ...` → 路径不对，或 5 秒内标定文件未写出。
4. `FAIL: no live monado-service in the head ring after 120 s (last pid N)` → Monado 没起、没写
   ring（`XDG_RUNTIME_DIR` 不同），或没拿到 `PIMAX_ANCHOR=1`。
5. `head ring pid N` 出现后又变成别的 pid → Monado 重启过；以最后一行活着的 pid 为准。
6. 只有 `attempt ...` + `FAIL: attempt N exit=... stdout=... stderr=...` → 帧/PnP/一致性不达标，
   看 stderr 里的 `reloc:` 统计。
7. `OK: live: ...` 但世界没对齐 → offset 已写，问题在 Monado 侧读取（pid/路径）。
8. 只有启动时一条 `OK: ...`、之后没有 `following room drift ...` → `PIMAX_ROOMMAP_DRIFT_FIX=0` 或旧钩子；出现 `drift follower stopped` 表示 `monado-service` 已退出/更换 pid。

同样的行也会进 Envision 的 tracing 日志 `~/.cache/envision/logs/log.<日期>` 和 stderr。

## 环形缓冲区什么时候算“就绪”

ring 文件比进程活得久：按 Play 之后文件里还是上一次会话的 pid，Monado 要等驱动打开 ring
才会重写头部。所以钩子不再“文件存在就开工”，而是轮询头部 pid，直到它属于一个活着的
`monado-service`（校验 `/proc/<pid>/cmdline`）。默认最多等 120 秒，可用
`PIMAX_ROOMMAP_WAIT=<秒>` 调整。

手动运行：

```bash
p3c-roommap live-apply \
  --map ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" \
  --apply
```

## 房间设置（地板、中心、朝向、游玩区）

地图只恢复房间原点，不知道游玩区中心在哪、游戏该朝哪、地板在哪。`setup capture` 量出这些值，
存到 `room/room-setup.toml`：

```bash
# Monado 运行中，且 PIMAX_ROOMMAP 未关闭（PIMAX_ANCHOR/PIMAX_ROOMMAP_FRAMES 默认跟随它）。
# 站在游玩区中间，看向希望游戏朝的方向。
p3c-roommap setup capture --map ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" --apply
```

- 用实时帧环连续采集并重定位，采集 `--seconds` 秒（默认 20），期间慢慢环顾房间；
  至少 `--min-frames` 帧（默认 3）一致
- 识别成功后站到游玩区中间别动；等 `--stand-seconds` 秒（默认 5）后读当前头部位置作为
  游玩区中心（x/z），头部朝向作为 forward（yaw）
- 地板取地图点里最低的、支撑足够的水平层（低于头 0.7–2.2 m，且水平面积至少 0.7 m²）；`--floor Y` 可覆盖。
  `setup capture` 会打印选中的层（支撑点数、长宽）、被跳过的更高层，以及由此得到的头顶高度——
  拿它和你的真实身高对一下，地板的误差就正好是这个差值。不想重新采集的话：
  `--floor <旧地板> - (<你的身高> - <打印的头顶高度>)`。
- 游玩区取中心周围持续存在的地图几何推断出的自由矩形（每边从 0.4 m 开始、每次 5 cm、最多 2.5 m，
  碰到墙/家具停止）。初始中心要求一个 7.5 cm 空间单元至少有 12 个关键帧观测，四侧扩展则
  分别接受至少 6 个关键帧；散射的三角化伪点会被过滤。评估区域最多 4 个未确认单元仍按
  障碍拒绝，以保护孤立物体。
  `--width`/`--depth` 可覆盖推断
- `--apply` 写 `$XDG_RUNTIME_DIR/pimax-anchor.offset`
  （`setup_from_room * floor_shift * room_from_slam`）和 `$XDG_RUNTIME_DIR/pimax-stage-bounds`

VR 运行时也可在 **Envision → 环境 → 房间与追踪** 中通过上游 **Floor & room center** 的
**Capture** 执行同样的采集，或点击 **手动重定位** 执行 `live-apply --apply`。两者都会使用
配置的 `PIMAX_ROOMMAP_BIN`、`PIMAX_ROOMMAP_MAP` 和 `PIMAX_ROOMMAP_CALIB`，在后台运行，
并在 GUI 中显示进度和最终结果。**Capture** 旁还提供可选的 **游玩区宽度/深度**：两者为 `0`
时自动检测；如果已知几何使自动安全推断失败，请测量实际无遮挡区域并同时填写两个值
（0.3–50 米），等价于显式传入 `--width W --depth D`。

如果自动推断报 `known obstacle lies inside the minimum 0.8 x 0.8 m play area`，说明初始矩形内
存在持续观测到的几何，或评估区域只有最多 4 个未确认单元而为保护孤立物体予以保留。桌面等
低于头部、但占据身体活动空间的表面也会计入。使用同一二进制和地图重复采集仍会检查相同几何。请先核对
输出的头顶高度，再移动实际中心位置，或填写实测无遮挡区域的尺寸。如果当前安装的 Envision
没有这两个尺寸输入框，可在 VR 运行时直接执行：

```bash
p3c-roommap setup capture \
  --map ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" \
  --width W --depth D --apply
```

把 `W` 和 `D` 换成实测区域的**完整**宽度和深度（米），不是中心到边缘的距离。显式尺寸会跳过
基于地图的空闲区域推断，表示由你确认该区域无遮挡；重定位、地板检测和静止检查仍会执行。

查看或删除：

```bash
p3c-roommap setup show --map ~/.local/share/pimax-roommap/room
p3c-roommap setup clear --map ~/.local/share/pimax-roommap/room
```

`live-apply` 会自动读取 `room-setup.toml`，所以每次 Play/Work 都会恢复同一套地板、中心和朝向，
并刷新 STAGE bounds。没有这个文件时保持旧行为：只用地图原点和 yaw。

`live-apply` 现在会连续轮询两个 ring，默认采集 `--seconds 6` 秒，而不是只读一次 8 槽快照；
拿到 `--min-frames 3` 帧一致、且时间跨度至少 0.5 秒就提前结束。

手动测试漂移刷新（不加 `--apply` 时只打印候选偏移，不写文件）：

```bash
p3c-roommap live-apply \
  --map ~/.local/share/pimax-roommap/room \
  --calib "$XDG_RUNTIME_DIR/pimax-p3c/calibration.json" \
  --seconds 2 --min-frames 3 \
  --min-correction-cm 3 --min-correction-deg 0.5 \
  --max-correction-cm 300 --max-correction-deg 45
```

## 查看和导出

```bash
p3c-roommap info ~/.local/share/pimax-roommap/room
p3c-roommap export ~/.local/share/pimax-roommap/room room.json
```

`info` 会显示设备、相机、会话数、关键帧数、点数、锚点数。

## 安全区（STAGE bounds）

锁定的 `pimax_p3c` Monado fork 会让 `xrGetReferenceSpaceBoundsRect(STAGE)` 返回游玩区尺寸（路径可用 `PIMAX_STAGE_BOUNDS_FILE` 覆盖）。写文件：

```bash
p3c-roommap stage-bounds --width 2.0 --depth 2.5
```

SteamVR 或 OpenXR 应用就能拿到边界。宽度/深度是游玩区的物理尺寸（米）。

如果存在 `room-setup.toml`，`live-apply` 会按里面的 `play_area` 自动写这个文件，不需要手动运行。

## 故障排查

### `no frames captured`

- `PIMAX_ROOMMAP` 被关闭，或 `PIMAX_ROOMMAP_FRAMES=0`，或 Monado 没重启。
- 检查 `$XDG_RUNTIME_DIR/p3c-cam.frames` 是否存在。
- 头显是否真的在出图（SLAM 是否启动）。

### `no head samples`

- `PIMAX_ROOMMAP` 被关闭，或 `PIMAX_ANCHOR=0`，或 Monado 没重启。
- 检查 `$XDG_RUNTIME_DIR/pimax-anchor.head`。

### `relocalization failed on every frame`

- 房间纹理太少（白墙、玻璃），或光线变化太大。
- 建图时走得太快、视角覆盖不够。
- 删除地图重扫：

```bash
rm -rf ~/.local/share/pimax-roommap/room
```

### 偏移不对 / 窗口位置偏

- 地图是在另一个房间或家具移动后建的：重扫。
- 头显启动位置和建图时差太远：重定位仍会工作，但原点定义不同；建议在同一个房间、相近位置启动。

### `no Monado pid`

- `--pid` 没给，且 head ring 不存在。
- Monado 必须先启动并开 `PIMAX_ANCHOR=1`。

### 安全区不生效

- `pimax-stage-bounds` 文件里的 pid 必须是当前 Monado 进程的 pid。
- 使用本仓库锁定或更新后的 Monado（`PIMAX_STAGE_BOUNDS` 已包含）。

### 手柄偏移

- 当前 Monado 会把 `PIMAX_ANCHOR` 的 room offset 同时应用到头部、手柄和 gaze；如果手柄仍和头显错位，说明安装的 Monado 还是旧版，需要重新构建或安装更新后的包。
- 只应用了 `live-apply`、没有重编 Monado 时，旧 Monado 可能只偏移头显，手柄会留在 SLAM 原始帧。

## 数据位置

| 内容 | 路径 |
|---|---|
| 地图 | `${XDG_DATA_HOME:-~/.local/share}/pimax-roommap/room/map.bin` |
| 地图摘要 | `${XDG_DATA_HOME:-~/.local/share}/pimax-roommap/room/room.json` |
| 房间设置 | `${XDG_DATA_HOME:-~/.local/share}/pimax-roommap/room/room-setup.toml` |
| 相机帧环 | `$XDG_RUNTIME_DIR/p3c-cam.frames` |
| 标定 JSON | `$XDG_RUNTIME_DIR/pimax-p3c/calibration.json` |
| Head pose ring | `$XDG_RUNTIME_DIR/pimax-anchor.head` |
| 偏移 | `$XDG_RUNTIME_DIR/pimax-anchor.offset` |
| 安全区尺寸 | `$XDG_RUNTIME_DIR/pimax-stage-bounds` |
| 钩子日志 | `$XDG_RUNTIME_DIR/p3c-roommap-hook.log` |

`$XDG_RUNTIME_DIR` 通常是 `/run/user/<uid>`，重启后清空，所以偏移/环不需要手动清理。

## 限制

- 一张地图对应一个房间。多房间需要多个地图目录（目前不自动切换）。
- 房间家具大改、光线剧变后，建议重扫。
- 建图需要 4 个相机和 IMU 都正常；SLAM 没起来时 roommap 没有输入。
- 房间地图默认启用；遇到问题先看 Envision 的日志、钩子日志和 `journalctl --user -b`。
