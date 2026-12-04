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

- 已安装带 roommap 的包（`p3c-extended 2026.12.03-1` 或更新），`/usr/bin/p3c-roommap` 存在。
- Monado 的 `pimax_p3c` 带 `PIMAX_ANCHOR` 和 `PIMAX_ROOMMAP_FRAMES`（本包的 Monado 已包含）。
- Envision 带 `PIMAX` 房间钩子（本包的 Envision 已包含）。
- 一份 Crystal Light 的标定 JSON（`calib.json`）。

检查二进制：

```bash
p3c-roommap --help 2>&1 | head
strings /usr/bin/monado-service | grep -E 'PIMAX_ANCHOR|PIMAX_ROOMMAP_FRAMES'
```

## 配置

在 Envision 的 profile 环境变量里加：

```bash
PIMAX_ANCHOR=1
PIMAX_ROOMMAP_FRAMES=1
PIMAX_ROOMMAP_BIN=/usr/bin/p3c-roommap
PIMAX_ROOMMAP_MAP=~/.local/share/p3c/room
PIMAX_ROOMMAP_CALIB=~/.config/p3c/calib.json
```

说明：

- `PIMAX_ANCHOR=1`：Monado 读 offset 文件，并写 head pose ring。
- `PIMAX_ROOMMAP_FRAMES=1`：Monado 把 4 路相机帧写进共享内存环。
- `PIMAX_ROOMMAP_BIN`：`p3c-roommap` 的路径。
- `PIMAX_ROOMMAP_MAP`：地图目录（里面会有 `map.bin` 和 `room.json`）。
- `PIMAX_ROOMMAP_CALIB`：标定 JSON。

> 标定 JSON 的格式见 `ROOM-MAP.md` 的 “Calibration JSON”。也接受 Basalt 的 `calibration.json`（`intrinsics` + `T_imu_cam`）。

## 第一次使用：自动建图

1. 戴上头显，按 Envision 的 **Play** 或 **Work**。
2. Monado 启动后，Envision 发现 `PIMAX_ROOMMAP_MAP/map.bin` 不存在。
3. 它会自动运行 `p3c-roommap live-build --seconds 60`。
4. 在这 60 秒里：
   - 慢慢转头，看四周的墙、家具、天花板、地板。
   - 慢慢走动，让 4 个相机都看到有纹理的表面。
   - 不要只站着转，也不要跑太快。
5. 60 秒后地图保存，然后自动 `live-apply` 应用偏移。

之后每次启动只做 `live-apply`，几秒内完成。

## 手动建图（可选）

不想等 Envision 自动跑，或者想用录制的数据：

```bash
# 从头显实时建图（Monado 正在跑）
p3c-roommap live-build \
  --out ~/.local/share/p3c/room \
  --calib ~/.config/p3c/calib.json \
  --seconds 60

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

`tracking.csv` 每行：

```csv
time_ns,px,py,pz,qx,qy,qz,qw
```

## 日常使用

直接按 Play/Work。Envision 会在 Monado 起来后：

1. 等 `pimax-anchor.head` 出现（最多 60 秒）。
2. 等 2 秒让帧环有数据。
3. 运行 `p3c-roommap live-apply --apply`。
4. 写 `$XDG_RUNTIME_DIR/pimax-anchor.offset`，Monado 应用。

钩子会在 Monado 运行期间持续重试 `live-apply`，最多 5 分钟：服务刚起来时通常还没戴头显，
前几次只能看到桌面/天花板，失败是正常的；戴上头显、看向房间后，下一次尝试就会成功。

## 排查钩子

钩子每次按 Play 都会重写自己的日志文件（不在 Envision 的日志轮转里）：

```bash
cat /run/user/1000/p3c-roommap-hook.log
```

每行带 `+N.NNs` 相对时间，最后一次运行完整留痕。按顺序看：

1. 文件不存在或为空 → 钩子没被调用（Play 没走到 `start_xrservice`，或装的 Envision 没有钩子）。
2. `FAIL: disabled; ...` → 三个 `PIMAX_ROOMMAP_*` 没同时拿到。
3. `calib.exists=false` / `bin.exists=false` → 路径不对。
4. `FAIL: no live monado-service in the head ring after 120 s (last pid N)` → Monado 没起、没写
   ring（`XDG_RUNTIME_DIR` 不同），或没拿到 `PIMAX_ANCHOR=1`。
5. `head ring pid N` 出现后又变成别的 pid → Monado 重启过；以最后一行活着的 pid 为准。
6. 只有 `attempt ...` + `FAIL: attempt N exit=... stderr=...` → 帧/PnP/一致性不达标，
   看 stderr 里的 `reloc:` 统计。
7. `OK: live: ...` 但世界没对齐 → offset 已写，问题在 Monado 侧读取（pid/路径）。

同样的行也会进 Envision 的 tracing 日志 `~/.cache/envision/logs/log.<日期>` 和 stderr。

## 环形缓冲区什么时候算“就绪”

ring 文件比进程活得久：按 Play 之后文件里还是上一次会话的 pid，Monado 要等驱动打开 ring
才会重写头部。所以钩子不再“文件存在就开工”，而是轮询头部 pid，直到它属于一个活着的
`monado-service`（校验 `/proc/<pid>/cmdline`）。默认最多等 120 秒，可用
`PIMAX_ROOMMAP_WAIT=<秒>` 调整。

手动运行：

```bash
p3c-roommap live-apply \
  --map ~/.local/share/p3c/room \
  --calib ~/.config/p3c/calib.json \
  --apply
```

## 房间设置（地板、中心、朝向、游玩区）

地图只恢复房间原点，不知道游玩区中心在哪、游戏该朝哪、地板在哪。`setup capture` 量出这些值，
存到 `room/room-setup.toml`：

```bash
# Monado 运行中，且开了 PIMAX_ANCHOR=1 和 PIMAX_ROOMMAP_FRAMES=1。
# 站在游玩区中间，看向希望游戏朝的方向。
p3c-roommap setup capture --map ~/.local/share/p3c/room \
  --calib ~/.config/p3c/calibration.json --apply
```

- 用实时帧环连续采集并重定位，采集 `--seconds` 秒（默认 20），期间慢慢环顾房间；
  至少 `--min-frames` 帧（默认 3）一致
- 识别成功后站到游玩区中间别动；等 `--stand-seconds` 秒（默认 5）后读当前头部位置作为
  游玩区中心（x/z），头部朝向作为 forward（yaw）
- 地板取地图点里最低的、支撑足够的水平层（低于头 0.7–2.2 m，且水平面积至少 0.7 m²）；`--floor Y` 可覆盖。
  `setup capture` 会打印选中的层（支撑点数、长宽）、被跳过的更高层，以及由此得到的头顶高度——
  拿它和你的真实身高对一下，地板的误差就正好是这个差值。不想重新采集的话：
  `--floor <旧地板> - (<你的身高> - <打印的头顶高度>)`。
- 游玩区取中心周围地图点推断出的自由矩形（每边从 0.4 m 开始、每次 5 cm、最多 2.5 m，
  碰到墙/家具停止）；`--width`/`--depth` 可覆盖
- `--apply` 写 `$XDG_RUNTIME_DIR/pimax-anchor.offset`
  （`setup_from_room * floor_shift * room_from_slam`）和 `$XDG_RUNTIME_DIR/pimax-stage-bounds`

查看或删除：

```bash
p3c-roommap setup show --map ~/.local/share/p3c/room
p3c-roommap setup clear --map ~/.local/share/p3c/room
```

`live-apply` 会自动读取 `room-setup.toml`，所以每次 Play/Work 都会恢复同一套地板、中心和朝向，
并刷新 STAGE bounds。没有这个文件时保持旧行为：只用地图原点和 yaw。

`live-apply` 现在会连续轮询两个 ring，默认采集 `--seconds 6` 秒，而不是只读一次 8 槽快照；
拿到 `--min-frames 3` 帧一致、且时间跨度至少 0.5 秒就提前结束。

## 查看和导出

```bash
p3c-roommap info ~/.local/share/p3c/room
p3c-roommap export ~/.local/share/p3c/room room.json
```

`info` 会显示设备、相机、会话数、关键帧数、点数、锚点数。

## 安全区（STAGE bounds）

Monado 的 `PIMAX_STAGE_BOUNDS` 补丁会让 `xrGetReferenceSpaceBoundsRect(STAGE)` 返回游玩区尺寸。写文件：

```bash
p3c-roommap stage-bounds --width 2.0 --depth 2.5
```

SteamVR 或 OpenXR 应用就能拿到边界。宽度/深度是游玩区的物理尺寸（米）。

如果存在 `room-setup.toml`，`live-apply` 会按里面的 `play_area` 自动写这个文件，不需要手动运行。

## 故障排查

### `no frames captured`

- `PIMAX_ROOMMAP_FRAMES=1` 没设，或 Monado 没重启。
- 检查 `$XDG_RUNTIME_DIR/p3c-cam.frames` 是否存在。
- 头显是否真的在出图（SLAM 是否启动）。

### `no head samples`

- `PIMAX_ANCHOR=1` 没设。
- 检查 `$XDG_RUNTIME_DIR/pimax-anchor.head`。

### `relocalization failed on every frame`

- 房间纹理太少（白墙、玻璃），或光线变化太大。
- 建图时走得太快、视角覆盖不够。
- 删除地图重扫：

```bash
rm -rf ~/.local/share/p3c/room
```

### 偏移不对 / 窗口位置偏

- 地图是在另一个房间或家具移动后建的：重扫。
- 头显启动位置和建图时差太远：重定位仍会工作，但原点定义不同；建议在同一个房间、相近位置启动。

### `no Monado pid`

- `--pid` 没给，且 head ring 不存在。
- Monado 必须先启动并开 `PIMAX_ANCHOR=1`。

### 安全区不生效

- `pimax-stage-bounds` 文件里的 pid 必须是当前 Monado 进程的 pid。
- Monado 必须包含 `PIMAX_STAGE_BOUNDS` 补丁（本包的 Monado 已包含）。

### 手柄偏移

- `PIMAX_ANCHOR` 的 room offset 现在也应用到手柄位姿（补丁 `0106`）；如果手柄仍和头显错位，
  说明安装的 Monado 还是旧版，需要重新构建整个包。
- 只应用了 `live-apply`、没有重编 Monado 时，旧 Monado 只偏移头显，手柄会留在 SLAM 原始帧。

## 数据位置

| 内容 | 路径 |
|---|---|
| 地图 | `~/.local/share/p3c/room/map.bin` |
| 地图摘要 | `~/.local/share/p3c/room/room.json` |
| 相机帧环 | `$XDG_RUNTIME_DIR/p3c-cam.frames` |
| Head pose ring | `$XDG_RUNTIME_DIR/pimax-anchor.head` |
| 偏移 | `$XDG_RUNTIME_DIR/pimax-anchor.offset` |
| 安全区尺寸 | `$XDG_RUNTIME_DIR/pimax-stage-bounds` |

`$XDG_RUNTIME_DIR` 通常是 `/run/user/<uid>`，重启后清空，所以偏移/环不需要手动清理。

## 限制

- 一张地图对应一个房间。多房间需要多个地图目录（目前不自动切换）。
- 房间家具大改、光线剧变后，建议重扫。
- 建图需要 4 个相机和 IMU 都正常；SLAM 没起来时 roommap 没有输入。
- 这是实验性功能；遇到问题先看 Envision 的日志和 `journalctl --user -b`。
