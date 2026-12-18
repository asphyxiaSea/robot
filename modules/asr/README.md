# 离线语音识别

向 http://127.0.0.1:19464/asr POST 原始 WAV 字节，返回 {"text":"识别结果"}。输入上限为 4 MiB、30 秒，采样率 8–48 kHz，双声道取第一声道。模型位于 models/sensevoice。

[启停与调用示例](../README.md)
