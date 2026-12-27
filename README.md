# ECM-mics

自用的双胶囊心形 ECM USB-C 桌面麦克风。

- 主控：RP2354A
- 录音：TLV320ADC5120（2 路，目标 96 kHz / 24 bit）
- 监听：PCM5102A + TPA6130A2 耳机放大器
- 结构：PCB1 主板 + PCB2 按键板（旋转编码器、MUTE、MODE、RGB 灯），立方体外壳

## 目录

| 路径 | 内容 |
|---|---|
| `firmware/hwtest/` | 硬件测试固件，测所有外设，见其中的 README |
| `firmware/hwtest/prebuilt/` | 编译好的 `.uf2`，直接拖进 RP2350 U 盘 |
