# C 板远程烧录（SSH）

本文回答：**怎么不改硬件、不碰 NUC、不碰 C 板，远程把固件烧进去。**

---

## 0. 为什么能全远程

关键前提（我确认过 librmcs 的实现）：

| 模式 | 配置 | 说明 |
|---|---|---|
| app（正常跑） | `CFG_TUD_DFU_RUNTIME=1`，`CFG_TUD_DFU=0` | 暴露 **DFU Runtime** 接口 |
| bootloader | `CFG_TUD_DFU=1` | 暴露 **DFU 下载** 接口 |

app 里注册了 `tud_dfu_runtime_reboot_to_dfu_cb()`（`firmware/c_board/app/src/usb/vendor.cpp:27`），
收到 **DFU_DETACH** 就写 boot mailbox 然后 `NVIC_SystemReset()`。

所以 `dfu-util -e`（等价于 DFU_DETACH）就能让板子**自己软重启进 bootloader**，
**不需要按任何按键、不需要拔插、不需要 ST-Link。**

完整的远程烧录链路：

```
开发机 ──ssh──> NUC ──docker exec──> 容器里的 dfu-util ──USB──> C 板
                                              │
                                    ① dfu-util -e   让 app 重启进 DFU
                                    ② 等重新枚举
                                    ③ dfu-util -D   下载固件
                                    ④ 等回到 app 模式
```

---

## 1. 一次性准备

### NUC 侧

```bash
# NUC 上
sudo apt install -y openssh-server
sudo systemctl enable --now ssh
```

开发机配免密：

```bash
ssh-copy-id <user>@<nuc-ip>
ssh <user>@<nuc-ip> 'echo ok'      # 验证
```

### 开发机侧

```bash
export SENTRY_NUC=<user>@<nuc-ip>          # 或写进 ~/.bashrc
export SENTRY_CONTAINER=sentry-rmcs        # 默认就是这个名字
```

---

## 2. 烧录

### 2.1 先看板子状态（不动手）

```bash
./firmware/tools/remote-flash.sh --list
```

输出会告诉你板子在哪个模式：

```
==> NUC = user@192.168.1.100
==> 容器 = sentry-rmcs
==> 容器在运行 ✓
==> 设备探测（a11c:d401）
    Found Runtime: [a11c:d401] ... DFU Runtime
==> 状态：app 模式（有 DFU Runtime），烧录时会自动切到 DFU
```

### 2.2 烧镜像自带的固件

```bash
./firmware/tools/remote-flash.sh
```

会问你一次（"确保车是架起来的"），然后自动完成 ①~④。

### 2.3 烧指定的固件（比如换了新版本）

```bash
./firmware/tools/remote-flash.sh --fw /path/to/new-firmware.dfu
```

脚本会先 `scp` 到 NUC，再 `docker cp` 进容器，再烧。

### 2.4 Windows 开发机

不用 Git Bash，直接用 PowerShell：

```powershell
$env:SENTRY_NUC = "user@192.168.1.100"
.\firmware\tools\remote-flash.ps1 -List        # 看状态
.\firmware\tools\remote-flash.ps1              # 烧
.\firmware\tools\remote-flash.ps1 -Fw C:\fw\new.dfu
```

### 2.5 已经 ssh 到 NUC 上了

```bash
docker exec -it sentry-rmcs sentry-flash              # 烧自带的
docker exec -it sentry-rmcs sentry-flash --list       # 看状态
docker exec -it sentry-rmcs sentry-flash /tmp/x.dfu   # 烧指定的
```

---

## 3. 烧录失败怎么办

| 现象 | 原因 | 处理 |
|---|---|---|
| `没找到 RMCS C 板` | USB 没通 / 板子没电 | NUC 上 `lsusb -d a11c:`；确认容器是 `--privileged` + `-v /dev:/dev` |
| `没能自动进入 DFU` | 板子上不是 librmcs bootloader | 先按 `docs/FLASH_C_BOARD.md` 用 ST-Link 烧 bootloader |
| `烧写失败` | USB 抖动 / 线材差 | 换根短一点的 USB 线，重试 |
| 烧完停在 DFU 模式 | 固件启动失败 | 板子可能进不了 app；重新烧，或检查固件版本是否匹配 SD K |
| `ssh 连不上` | 网络 / 免密 | `ssh -v <host>` 看细节；确认 NUC 在同一网段 |

### 紧急恢复

如果烧坏了进不去 app，**还是要接 ST-Link**：

1. 板子断电，接 ST-Link
2. STM32CubeProgrammer → **Full chip erase**
3. 烧回备份的 `sentry_standardrobotpp_*.hex`（起始 `0x08000000`）

所以**第一次烧之前一定要备份原固件**，见 `docs/FLASH_C_BOARD.md` 第 1 节。

---

## 4. ⚠️ Docker Desktop on Windows 的坑

**如果你在 Windows 上用 Docker Desktop 的容器去烧 C 板，是烧不了的。**

原因：Docker Desktop 的 Linux 虚拟机**默认不透传 USB**。我实测过：

```
$ docker run --rm --privileged -v /dev:/dev ... lsusb
（空）
$ ls /dev/bus/usb/*/*
（0 个条目）
```

即使加了 `--privileged` 和 `-v /dev:/dev` 也一样——因为宿主 VM 里根本没有那些设备。

**这不影响正常使用**，因为：

- **NUC 是原生 Linux**，`--privileged` + `-v /dev:/dev` 就能看到真实 USB 设备 → 烧录没问题
- Windows 上的容器只用来**开发/构建**，不用来烧板子

如果你确实想在 Windows 上烧，有两条路：

1. **走远程烧录**（推荐）：`remote-flash.ps1`，让 NUC 上的容器去烧
2. 装 [usbipd-win](https://github.com/dorssel/usbipd-win) 把 USB 设备转接进 WSL/Docker Desktop

---

## 5. 这条链路顺带能做的事

既然容器里已经有 `dfu-util` 和 USB 访问权限，下面这些也都能远程做：

```bash
# 看板子有没有枚举
docker exec sentry-rmcs lsusb -d a11c: -v | grep -E 'idProduct|iProduct|iSerial'

# 看板子的序列号（多板时用它区分）
#   ⚠️ 填 docker/.env 的 SENTRY_BOARD_SERIAL（launch 会在它非空时覆盖
#      sentry.yaml 的 board_serial；只有 env 为空时才以 yaml 为准）
docker exec sentry-rmcs lsusb -d a11c: -v | grep iSerial

# 看固件版本
docker exec sentry-rmcs ros2 topic echo /sentry/board_status --once
```