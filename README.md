# ECM-mics

自用的双胶囊心形 ECM USB-C 桌面麦克风。

- 主控：RP2354A
- 录音：TLV320ADC5120（2 路，目标 96 kHz / 24 bit）
- 监听：PCM5102A + TPA6130A2 耳机放大器
- 结构：PCB1 主板 + PCB2 按键板（旋转编码器、MUTE、MODE、RGB 灯），立方体外壳

## 目录

| 路径 | 内容 |
|---|---|
| `firmware/mic/` | **正式固件**：免驱 USB 声卡（2 路麦克风 48/96 kHz 24 bit + 耳机监听 + 录音处理），见其中的 README |
| `docs/` | 网页设置页（WebUSB），发布在 <https://lcff0614.github.io/ECM-mics/docs/> |
| `firmware/hwtest/` | 硬件测试固件，测所有外设 |
| `firmware/common/` | 两个固件共用的板级定义和 I2S PIO 程序 |
| `firmware/*/prebuilt/` | 编译好的 `.uf2`，直接拖进 RP2350 U 盘 |
