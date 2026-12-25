# 丽都巡检机器人 · 大头

BSD 动力参赛队在丽都商业综合体巡检赛道使用维他动力 Vbot 采集的 V2 地图、巡检照片和语音记录。项目包含 Mac 比赛控制台、机器人端程序、五点参考路线和离线演练。

[现场图文记录](field/README.md) · [巡检流程与实测报告 PDF](field/巡检流程与实测记录.pdf) · [播报按键表](field/manual-phrases.csv) · [47 步路线](route/47步路线与按键.csv) · [程序说明](vbot_patrol/README.md)

| 一号垃圾桶 · 14:09:56 | 自行车 · 14:10:21 | 绿化带 · 14:12:31 |
|:---:|:---:|:---:|
| [![一号垃圾桶](field/photos/afternoon/大头_20261225_140956_781240_1_一号垃圾桶.jpg)](field/photos/afternoon/大头_20261225_140956_781240_1_一号垃圾桶.jpg) | [![自行车](field/photos/afternoon/大头_20261225_141021_836916_2_自行车.jpg)](field/photos/afternoon/大头_20261225_141021_836916_2_自行车.jpg) | [![绿化带](field/photos/afternoon/大头_20261225_141231_743872_6_绿化带.jpg)](field/photos/afternoon/大头_20261225_141231_743872_6_绿化带.jpg) |

## 现场记录

2026 年 12 月 25 日共保存 **34 张相机原图**。文件名和拍摄时间已保留，可以从[照片时间线](field/README.md)逐张查看。

| 时段 | 照片 | 语音与记录 |
|---|---:|---|
| [上午建图与采点](field/morning.csv) | 9 张 | 模拟火源、道路障碍、二号垃圾桶和绿化带有 4 份机载播放完成回执。 |
| [下午手动操作](field/afternoon.csv) | 25 张 | 17 张带播报按键标签，8 张只拍照。文案按当时程序还原，未找到下午逐次播放回执或现场录音。 |

例如，上午 09:23:49 拍摄的[模拟火源照片](field/photos/morning/FIRE_20261225_092349.jpg)对应播报“此处有异常火源。”，设备在 09:24:13 返回[播放完成](field/photos/morning/FIRE_20261225_092349.voice.json)。下午的按键标签由操作员选择，14:10:54 和 14:11:35 两处标注有待复核。

当天下午的[起点预检](field/preflight.json)未通过，[自动到点监听记录](field/arrival-events.json)为空。仓库未收录官方签到或判分回执，不能据此认定自主完赛。

## 离线查看

下载并解压仓库，保留目录结构，用浏览器打开下列 HTML。GitHub 文件页显示源码，交互功能在本地运行。

| 入口 | 可查看的内容 |
|---|---|
| [现场相册](field/index.html) | 按时间浏览原图、筛选上下午、查看回执。试听使用电脑本地中文合成语音，取决于设备已安装的音色。 |
| [V2 地图与点位](route/地图与点位.html) | 125 个关键帧，栅格分辨率 5 厘米，当前参考折线约 130.69 米。含 5 个签到点、6 个观察位和独立终点。 |
| [首程与返程回放](vbot_patrol/saved_tracks/V2_20261225_1014/index.html) | 首程建图轨迹、返程记录与补采的 P3。返程含定位中断，仅用来回放。 |
| [全程模拟](rehearsal/丽都V2全程模拟.html) | 47 步、15 个预设播报节点。另有 [MP4 演练视频](rehearsal/丽都V2全程演练.mp4)、[演练音频](rehearsal/voice/)及[模拟流程表](rehearsal/赛前流程表.csv)。 |

P3 在自行车与模拟火源之间补采，后两个签到点顺延为 P4、P5。原始建图起点和后选的发车参考点均保留。这里的栅格和轨迹可用于核对路线，机载 SLAM 原生地图数据库没有导出。

## 程序入口

- [比赛控制台](vbot_patrol/race_console.py)提供状态监看、起点预检与交互启动。[机载到点监听](vbot_patrol/arrival_watch.py)按有效定位判断是否进入目标点。
- [手动播报台](vbot_patrol/manual_voice.py)与[机载播报拍照模块](vbot_patrol/manual_speaker.py)提供两组共 12 个播报按键及独立快门。
- [点云复核](vbot_patrol/cloud_start.py)与[起点比对](vbot_patrol/compare_line_history.py)用于诊断地图和雷达匹配。公开版使用脱敏的回放数据，保留原机载路线和程序的校验要求。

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
