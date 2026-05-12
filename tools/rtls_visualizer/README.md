# RTLS 网络可视化

这个工具用于读取 RTLS 串口中的 `RTLSN ...` 输出，并实时绘制 Anchor 网络图。

## 功能

- 读取单个串口中的 `RTLSN Lx(...) E ...` 行
- 解析边 `i-j:distance`
- 用圆形布局实时绘制网络拓扑
- 在边中点显示距离值
- 超过设定时间未更新的边自动淡出

## 依赖

```bash
pip install pyserial matplotlib
```

## 用法

在工程根目录执行：

```bash
python tools/rtls_visualizer/rtls_network_visualizer.py --port COM5 --num-anchors 4
```

如果是 8 个 Anchor：

```bash
python tools/rtls_visualizer/rtls_network_visualizer.py --port COM5 --num-anchors 8
```

常用参数：

- `--port COM5`
  - 串口号
- `--baud 115200`
  - 波特率，默认 `115200`
- `--num-anchors 8`
  - Anchor 数量
- `--edge-timeout 10`
  - 边保留秒数，超过后视为过期
- `--show-raw`
  - 终端同步打印原始串口输出

## 推荐使用方式

- 当前 RTLS 工程里，最适合接到 **A0 网关板** 的串口上观察
- 如果某一块 responder 板也能稳定输出完整 `RTLSN`，也可以直接接那块板

## 输入格式

脚本当前解析这种格式：

```text
RTLSN L0(0xE1E0) E 0-1:0.704 0-2:0.657 0-3:0.558 1-2:0.084
```

只要串口里有这一类行，就会更新图上的边。

## 说明

- 这版是最小可用版本，布局默认是圆形，不依赖板子真实坐标
- 如果后面你要做上位机，可以在这个脚本基础上继续加：
  - 保存日志
  - 多串口合并
  - 固定节点坐标
  - 矩阵表格视图
