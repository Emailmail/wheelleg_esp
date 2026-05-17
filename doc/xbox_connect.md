# ESP32 连接 Xbox 蓝牙手柄指南

## 支持的手柄型号

- Xbox Series X/S 手柄（带蓝牙）
- Xbox One 手柄（第三代，带蓝牙，耳机孔下方有塑料包围）
- Xbox Elite 无线控制器 Series 2

不支持初代 Xbox One 手柄（无蓝牙功能）。

## 所需硬件

- ESP32-S3 开发板（本项目使用 `esp32-s3-devkitc-1`）
- 支持蓝牙的 Xbox 手柄

## 连接原理

ESP32 通过 BLE（低功耗蓝牙）与手柄通信，使用以下软件栈：

| 层级 | 组件 | 说明 |
|------|------|------|
| BLE 协议栈 | [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) | ESP32 上的轻量级 BLE 库 |
| 手柄驱动 | `XboxSeriesXControllerESP32_asukiaaa` | 封装了 Xbox 手柄的 HID Report 协议 |
| 按键解析 | `XboxControllerNotificationParser` | 解析手柄发来的 16 字节 HID 数据 |

关键文件：

- [ble.cpp](../src/ble.cpp) — 手柄连接与输入处理
- [XboxSeriesXControllerESP32_asukiaaa.hpp](../src/XboxSeriesXControllerESP32_asukiaaa.hpp) — BLE 连接核心实现
- [XboxControllerNotificationParser.cpp](../src/XboxControllerNotificationParser.cpp) — HID 数据解析

## 第一步：获取手柄 MAC 地址

### 方法一：Windows 电脑查看

**通过设备管理器：**

1. 手柄连接电脑后，打开 **设备管理器**
2. 展开 **蓝牙** 节点，找到 Xbox 手柄
3. 右键 → **属性** → **详细信息** 选项卡
4. 属性下拉选择 **蓝牙设备地址**
5. 记下这串 12 位十六进制数字（如 `9d4c88f7fd72`）
6. 加上冒号分隔（每两个字符一组），得到 `9D:4C:88:F7:FD:72`

**通过 PowerShell 快速查询：**

```powershell
Get-PnpDevice -Class Bluetooth | Where-Object {$_.FriendlyName -like "*Xbox*"} | ForEach-Object {
    $instanceId = $_.InstanceId
    $addr = ($instanceId -split "&")[1] -replace "^0", ""
    Write-Output $addr
}
```

### 方法二：Android 手机查看

1. 手机连接蓝牙手柄
2. 安装 **nRF Connect**（Nordic Semiconductor 出品）
3. 在设备列表中找到已连接的手柄，点开查看 MAC 地址

### 方法三：ESP32 自动发现（无需 MAC 地址）

代码支持不指定 MAC 地址的连接模式。将 [ble.cpp:11](../src/ble.cpp#L11) 改为：

```cpp
XboxSeriesXControllerESP32_asukiaaa::Core xboxController("");
```

传入空字符串后，库会自动扫描外观特征码（Appearance `964`）和制造商数据（`060000`）来识别 Xbox 手柄，会连接到扫描到的第一个手柄。

## 第二步：修改代码中的 MAC 地址

编辑 [src/ble.cpp](../src/ble.cpp) 第 11 行：

```cpp
// 替换为你的Xbox手柄MAC地址
XboxSeriesXControllerESP32_asukiaaa::Core xboxController("81:45:FC:64:7A:28");
```

把 `"81:45:FC:64:7A:28"` 替换为你在第一步获取到的 MAC 地址。

## 第三步：编译烧录

```bash
pio run --target upload
```

烧录完成后，ESP32 会自动开始扫描并连接手柄。

## 第四步：手柄配对

1. ESP32 上电后，按住 Xbox 手柄顶部的 **配对按钮**（Sync Button）约 3 秒
2. 手柄的 Xbox 灯开始快速闪烁，表示正在配对模式
3. ESP32 会自动扫描到并连接手柄
4. 连接成功后，Xbox 灯常亮，串口输出无额外提示

## 连接状态监控

连接流程状态机（定义在 [XboxSeriesXControllerESP32_asukiaaa.hpp](../src/XboxSeriesXControllerESP32_asukiaaa.hpp)）：

```
Scanning → Found → WaitingForFirstNotification → Connected
```

- **Scanning**: 正在扫描周围 BLE 设备，寻找符合 Xbox 特征的设备
- **Found**: 已发现目标设备，正在尝试连接
- **WaitingForFirstNotification**: 已建立 BLE 连接，等待第一个 HID 数据包
- **Connected**: 已收到手柄通知，可以正常使用

### 断开重连

如果手柄断开连接：

- ESP32 自动回到扫描状态重新搜索
- 连接失败次数超过 3 次后，ESP32 自动重启（见 [ble.cpp:160](../src/ble.cpp#L160)）
- 运动目标值会在断连时自动归零，防止小车失控

## 调试

### 开启调试日志

在 [XboxSeriesXControllerESP32_asukiaaa.hpp:8](../src/XboxSeriesXControllerESP32_asukiaaa.hpp#L8) 取消注释：

```cpp
#define XBOX_SERIES_X_CONTROLLER_DEBUG_SERIAL Serial
```

这将启用详细日志输出，包括：
- 扫描到的每个 BLE 设备信息
- 连接状态变化
- 接收到的 HID 数据内容（16 进制）

### 常见问题

| 问题 | 可能原因 | 解决方法 |
|------|----------|----------|
| 扫描不到手柄 | 手柄未进入配对模式 | 长按手柄配对键 3 秒，灯快速闪烁 |
| 扫描不到手柄 | 手柄已连接其他设备 | 断开其他设备的蓝牙连接 |
| 连接后立即断开 | 信号弱或干扰 | 靠近 ESP32，避免 2.4GHz WiFi 干扰 |
| 连接失败次数过多 | MAC 地址错误 | 重新获取手柄 MAC 地址 |
| 手柄按键无反应 | 未收到首次通知 | 等待 `WaitingForFirstNotification` 状态变为 `Connected` |

### 手柄按键映射

| 按键 | 功能 |
|------|------|
| Y | 起立 |
| A | 跳跃 |
| B | 紧急停止 |
| X | 切换交叉步 |
| LB | 减小腿长 |
| RB | 增大腿长 |
| 左摇杆上下 | 前进/后退速度 |
| 左摇杆左右 | 偏航角速度 |

## 不使用 MAC 地址直连（推荐给多手柄场景）

如果不指定 MAC 地址，代码会根据以下三个条件同时匹配来识别 Xbox 手柄：

1. **Appearance** = `964`（Xbox 手柄的外观特征码）
2. **Manufacturer Data** = `060000` 或 `0600030080`（Microsoft 的蓝牙制造商数据）
3. **Service UUID** = `1812`（HID 服务）

这个逻辑定义在 [XboxSeriesXControllerESP32_asukiaaa.hpp:122-128](../src/XboxSeriesXControllerESP32_asukiaaa.hpp#L122-L128)。

## 注意事项

- ESP32 的蓝牙和 2.4GHz WiFi 共用天线，同时使用会互相干扰。本项目仅使用 BLE，未开启 WiFi
- 手柄电池电量低时可能出现延迟或断连
- 通信延迟约 20-50ms（20Hz 轮询频率），适合实时控制
