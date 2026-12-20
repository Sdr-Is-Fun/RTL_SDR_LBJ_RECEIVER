# RTL-SDR LBJ 接收程序 V16.5

用 RTL-SDR 接收棒在 Android 手机、Windows 或 Linux 电脑上接收 LBJ 信号，显示车次、方向、速度、公里标、机车和线路。支持关注车次、设置本站公里标和估算到达时间。

在 GitHub 打开 [rtl_sdr_lbj_receiver.py](rtl_sdr_lbj_receiver.py)，点 **Download raw file** 下载脚本。按下面的步骤连接接收棒后，直接运行脚本即可，无需手动设置增益。

[Android 手机](#android-手机) · [Windows 电脑](#windows-电脑) · [Linux 电脑](#linux-电脑) · [接收状态](#接收状态) · [连接问题](#连接问题) · [常用按键](#常用按键)

## Android 手机

**首次安装**

1. 安装 [Termux](https://f-droid.org/packages/com.termux/) 和 RTL-SDR Driver（[Google Play](https://play.google.com/store/apps/details?id=marto.rtl_tcp_andro) 或 [F-Droid](https://f-droid.org/en/packages/marto.rtl_tcp_andro/)）。
2. 将 `rtl_sdr_lbj_receiver.py` 放在手机内部存储的 `Download` 文件夹。
3. 打开 Termux，依次执行以下命令。出现存储访问提示时选择允许。

```sh
pkg update
pkg install python python-numpy python-scipy
termux-setup-storage
```

**每次启动**

通过 OTG 连接接收棒，在 Termux 中执行以下命令。

```sh
cd ~/storage/shared/Download
python rtl_sdr_lbj_receiver.py
```

手机提示选择应用时，选择 RTL-SDR Driver。允许驱动访问 USB 设备后，返回 Termux 查看接收界面。

## Windows 电脑

**首次安装**

1. 安装 [Python 3](https://www.python.org/downloads/windows/)，确认能在 PowerShell 中运行 `python`。
2. 下载并解压 [RTL-SDR Windows 工具包](https://github.com/rtlsdrblog/rtl-sdr-blog/releases)。把 `rtl_sdr_lbj_receiver.py` 放到 `rtl_tcp.exe` 所在的文件夹，保留同目录的 DLL 文件。
3. 在该文件夹中打开 PowerShell，安装依赖。

```powershell
python -m pip install numpy scipy
```

**每次启动**

插入接收棒，在上述文件夹中打开两个 PowerShell 窗口。第一个窗口运行以下命令。

```powershell
.\rtl_tcp.exe -a 127.0.0.1 -p 1234
```

看到 `listening...` 后保持窗口打开，在第二个窗口运行主程序。

```powershell
python rtl_sdr_lbj_receiver.py
```

## Linux 电脑

**首次安装（Debian / Ubuntu）**

```sh
sudo apt update
sudo apt install rtl-sdr python3-numpy python3-scipy
```

**每次启动**

插入接收棒，在第一个终端启动服务并保持运行。

```sh
rtl_tcp -a 127.0.0.1 -p 1234
```

在脚本所在目录打开第二个终端，运行主程序。

```sh
python3 rtl_sdr_lbj_receiver.py
```

## 接收状态

**看到“已连接　等待信号”就说明接收棒已经开始传送数据。** 暂时没有车次时，保持程序运行即可。

| 界面提示 | 说明 |
| --- | --- |
| 正在连接接收棒 | 程序正在等待接收棒传送数据。手机如有 USB 授权提示，请选择允许 |
| 已连接　正在接收信号 | 程序正在读取信号。成功识别后会自动显示车次等信息 |
| 最近收到的列车信息 | 这是上次收到的内容，按 `C` 可清屏 |
| 连接失败、连接已断开 | 接收已停止，提示会保留在屏幕上。按 `Q` 退出，按下表排查后重新运行脚本 |

## 连接问题

| 现象 | 处理方法 |
| --- | --- |
| 手机没有弹出 USB 授权窗口且无法连接 | 确认已安装 RTL-SDR Driver。检查手机的 OTG 开关和转接线，重新插拔接收棒后运行脚本 |
| 手机提示“连接被拒”或“等待数据流超时” | 检查接收棒和 OTG 转接线，确认已允许驱动访问 USB。返回 Termux 后重新运行脚本 |
| 电脑提示“连接被拒” | 查看第一个窗口。确认 `rtl_tcp` 已启动并显示 `listening...`，再启动第二个窗口的主程序 |
| 收到过数据，随后提示“连接已断开” | 重新插好接收棒。手机上确认 USB 授权，电脑上确认 `rtl_tcp` 仍在运行，必要时先重启它 |
| 只显示关注的车次或机车 | 按 `M` 恢复显示全部车次。也可以按 `F` 后直接回车，清空关注列表 |
| Windows 能找到接收棒，但打开失败或报 `-12` | 关闭其他 SDR 软件。在 [Zadig](https://zadig.akeo.ie/) 中选择 `Options → List All Devices`，核对 USB ID，只为接收棒的数据接口安装 WinUSB。重新插拔后启动 `rtl_tcp` |
| `No supported devices found` | 检查 USB 连接，换一个接口直连。Linux 可用 `lsusb` 检查系统是否识别设备 |
| 提示设备已占用或 `usb_claim_interface` 失败 | 退出占用接收棒的程序及多余的 `rtl_tcp` 进程。Linux 还需检查系统电视接收驱动是否占用设备 |
| `No such file or directory` 或 `can't open file` | 用 `ls` 或 `dir` 核对文件名和目录，检查文件名末尾是否多了 `.txt`。手机还需检查存储权限 |
| `No module named 'numpy'` 或 `No module named 'scipy'` | 在运行脚本的同一终端，重新执行对应系统的依赖安装命令 |

## 常用按键

| 按键 | 功能 |
| --- | --- |
| `H` | 打开或关闭菜单 |
| `D` | 在简洁界面和详细接收数据之间切换，默认显示简洁界面 |
| `T` | 更改接收频率，单位为 MHz |
| `G` | 查看可用增益档位，输入数值后回车。直接回车保留当前值 |
| `F` | 设置关注的车次或机车，多个关键词用英文逗号分隔，留空取消关注 |
| `M` | 在高亮关注项和只显示关注项之间切换 |
| `K` | 设置本站公里标，例如 `京沪线=123.4KM`。已有当前线路时，直接回车会清除该线路的设置 |
| `C` | 清空当前显示，继续接收 |
| `Q` | 退出接收程序。电脑端可在服务窗口按 `Ctrl+C` 停止 `rtl_tcp` |

## 帮助与启动选项

按需选择一条命令，在脚本所在目录执行。Linux 用户将 `python` 换成 `python3`。

| 用途 | 命令 |
| --- | --- |
| 查看常用选项 | `python rtl_sdr_lbj_receiver.py --help` |
| 查看全部选项和高级设置 | `python rtl_sdr_lbj_receiver.py --help-all` |
| 启动接收时直接显示详情 | `python rtl_sdr_lbj_receiver.py --details` |

## 版权与许可

Copyright (C) 2026 Sdr-Is-Fun

本程序采用 **GPL-3.0-or-later** 许可。你可以按照 GNU 通用公共许可证第 3 版或你选择的任何后续版本使用、修改和再分发本程序。第 3 版全文见 [LICENSE](LICENSE)。

## 致谢和免责

本项目参考了 FLN1021/SX1276_Receive_LBJ。

本项目基于 GNU GPL 开源。发布或分发基于本项目的修改版本时，应遵循相同协议开源。

本项目按“原样（AS IS）”提供，不提供任何明示或暗示的担保，包括但不限于特定用途适用性及非侵权性的担保。

禁止用于非法用途。本项目仅作为学习 POCSAG 解码和 RTL-SDR 无线接收链路的示例。

请遵守当地法律法规，在获得授权的范围内开展接收实验。**接收结果和预计到达时间仅供参考，请勿用于行车或人身安全判断。**

在法律允许的最大范围内，项目作者或贡献者不对因使用本项目或无法使用本项目而导致的任何直接、间接、附带、特殊、惩罚性或后果性损害承担责任，包括但不限于数据丢失、法律责任等。

使用本项目即表示您已理解并同意自行承担所有使用风险。
