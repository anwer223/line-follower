# Line follower robot

An ESP32-S3 robot that follows a line using eight digital infrared sensors and differential motor control. The firmware calculates a weighted line position and adjusts the two motor speeds with a feedback controller.

![Robot prototype](line_follower.jpg)

[Demonstration video](video_2025-10-23_07-33-11%20%28online-video-cutter.com%29.mp4)

## Firmware

The PlatformIO project is in [line follower/](line%20follower/). Open that directory in PlatformIO or use:

```sh
cd "line follower"
pio run
pio device monitor
```

The board is an ESP32-S3-DevKitC-1 using the Arduino framework. The configured serial speed is 115200 baud. See [main.cpp](line%20follower/src/main.cpp) for the sensor order, motor pin assignments and feedback gains.

Before uploading, verify the motor wiring and sensor polarity against your own hardware. Start testing with the wheels lifted.
