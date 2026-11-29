# 离线测试集

将静态装甲板图片放入 `testdata/images/`，将测试视频放入 `testdata/videos/`。文件不会被程序自动下载。

离线图片检测示例。

```bash
./build/offline_image_detector_test --config configs/infantry.yaml testdata/images
```

离线视频预测示例。也可以把此处的视频路径替换为 `awakening-main` 中后续补充的视频文件。

```bash
./build/offline_video_predictor_test --config configs/infantry.yaml testdata/videos/armor.mp4
```

