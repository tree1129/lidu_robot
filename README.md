# 丽都自主巡检机器人 · 大头

BSD 动力参赛队基于维他动力 Vbot 开发的商业综合体自主巡检系统。系统支持基于 V2 地图的自主导航、五点本地签到、到点拍照和机载语音播报。

[自主巡检路线与播报](route/README.md) · [离线验证结果](rehearsal/自主巡检离线验证.json) · [现场相册与回执](field/README.md) · [实测报告 PDF](field/巡检流程与实测记录.pdf) · [程序说明](vbot_patrol/README.md)

[![V2 自主巡检参考路线，从右侧起点经坡底和 P1 至 P5 到达左上方终点](route/v2-patrol-map.png)](route/v2-patrol-map.png)

**V2 巡检路线**　起点 → 坡底 → P1 → P2 → P3 → P4 → P5 → 终点。紫色虚线为规划路线，点击图片可查看原图。

## 自主巡检流程

| 阶段 | 程序行为 |
|---|---|
| 定位与发车 | [比赛控制台](vbot_patrol/race_console.py)检查 V2 定位、起点位置和朝向。预检通过并确认发车后，开始执行路线。 |
| 自主导航 | [导航模块](vbot_patrol/navigation.py)按序处理 47 个路线点，持续核对距离、朝向和停稳状态。参考路线约 130.69 米。 |
| 到点执行 | 在 P1 至 P5 依次记录本地签到，在六处观察位采集图像。[巡检程序](vbot_patrol/app.py)选取到点照片，触发机载播报，并独立判断视觉异常。 |
| 终点复核 | 到达 END 后核对签到顺序和完整性，保存照片、语音状态与任务记录。 |

**离线验证结果**　五点试跑程序在合成位姿回放中完成 5 次本地签到、6 次观察停留，生成 12 条到点播报请求。[查看逐点文案](route/README.md#到点任务)

## 现场采集与验证

| 一号垃圾桶 · 14:09:56 | 自行车 · 14:10:21 | 绿化带 · 14:12:31 |
|:---:|:---:|:---:|
| [![一号垃圾桶](field/photos/afternoon/大头_20261225_140956_781240_1_一号垃圾桶.jpg)](field/photos/afternoon/大头_20261225_140956_781240_1_一号垃圾桶.jpg) | [![自行车](field/photos/afternoon/大头_20261225_141021_836916_2_自行车.jpg)](field/photos/afternoon/大头_20261225_141021_836916_2_自行车.jpg) | [![绿化带](field/photos/afternoon/大头_20261225_141231_743872_6_绿化带.jpg)](field/photos/afternoon/大头_20261225_141231_743872_6_绿化带.jpg) |

2026 年 12 月 25 日共保存 **34 张相机原图**。文件名和拍摄时间已保留，可以从[照片时间线](field/README.md)逐张查看。

| 时段 | 照片 | 语音与记录 |
|---|---:|---|
| [上午建图与采点](field/morning.csv) | 9 张 | 模拟火源、道路障碍、二号垃圾桶和绿化带有 4 份机载播放完成回执。 |
| [下午现场采集](field/afternoon.csv) | 25 张 | 17 张关联点位播报文案，8 张独立拍摄。现场人员选择了记录标签，未保存逐次播放回执或录音。 |

上午 09:23:49 的[模拟火源照片](field/photos/morning/FIRE_20261225_092349.jpg)对应播报“此处有异常火源。”，设备于 09:24:13 返回[播放完成](field/photos/morning/FIRE_20261225_092349.voice.json)。

当天下午 13:58 的[起点预检](field/preflight.json)未通过，这一轮的[自动到点记录](field/arrival-events.json)为空。现有现场记录无法确认全程自主完赛。

## 离线查看

下载并解压仓库，保留目录结构，用浏览器打开下列 HTML。GitHub 文件页显示源码，交互功能在本地运行。

| 入口 | 可查看的内容 |
|---|---|
| [现场相册](field/index.html) | 按时间浏览原图、筛选上下午、查看回执。试听使用电脑本地中文合成语音，取决于设备已安装的音色。 |
| [V2 地图与点位](route/地图与点位.html) | 125 个关键帧，栅格分辨率 5 厘米，当前参考折线约 130.69 米。含 5 个签到点、6 个观察位和独立终点。 |
| [首程与返程回放](vbot_patrol/saved_tracks/V2_20261225_1014/index.html) | 首程建图轨迹、返程记录与补采的 P3。返程含定位中断，仅用来回放。 |
| [全程模拟](rehearsal/丽都V2全程模拟.html) | 47 步、15 个预设播报节点。另有 [MP4 演练视频](rehearsal/丽都V2全程演练.mp4)、[演练音频](rehearsal/voice/)及[模拟流程表](rehearsal/赛前流程表.csv)。 |

P3 在自行车与模拟火源之间补采，后两个签到点顺延为 P4、P5。原始建图起点和后选的发车参考点均保留。这里的栅格和轨迹可用于核对路线，机载 SLAM 原生地图数据库没有导出。

## 自主巡检模块

- [点云复核](vbot_patrol/cloud_start.py)与[起点比对](vbot_patrol/compare_line_history.py)用于核对实测起点和 V2 地图。
- [五点巡检](vbot_patrol/trial_route.py)加载实测路线，[机载语音](vbot_patrol/announcements.py)跟踪播报请求与完成事件。
- [独立到点监听](vbot_patrol/arrival_watch.py)在定位有效、连续采样确认进入目标范围后自动触发拍照和播报。每轮每点只触发一次，监听模块不控制行走。

## 离线校验和测试

在仓库根目录运行以下命令。第一条只用 Python 标准库，检查照片、语音回执、栅格和路线。后两条使用 Node.js 验证模拟流程。

```bash
python3 tools/verify_archive.py
(cd rehearsal && node verify.cjs && node replay-test.cjs)
```

以下步骤供开发者在 macOS 下复现 Python 测试。现场使用 Python 3.9。模型较大，仓库提供[固定版本下载与校验脚本](vbot_patrol/fetch_models.sh)，首次下载时需要联网。示例地址仅用于离线测试。

```bash
cd vbot_patrol
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
cp -n 大头地址.example.txt 大头地址.txt
bash fetch_models.sh
.venv/bin/python -B -m unittest discover
```

实机操作还需要对应的机载环境、设备配置和现场确认。设备地址、SSH 主机记录、凭据及本机环境均未随仓库发布。详见[设备与部署说明](vbot_patrol/README.md)。
