# ActiveVision

单片机控制的自动追踪云台摄像头：PC 端用 C++ / OpenCV 检测目标，通过 USB 串口把角度发给 ESP32-S3，ESP32 用 PWM 驱动两个舵机，让目标保持在画面中央。

```text
USB 摄像头 → PC（C++17 / OpenCV）→ USB 串口 → ESP32-S3（C / ESP-IDF）→ PWM → Pan / Tilt 舵机
```

- 架构与技术决策：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- 硬件清单与接线规则：[hardware/BOM.md](hardware/BOM.md)

## 许可证

[MIT](LICENSE)
