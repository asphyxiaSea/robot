# 中文语音合成

向 http://127.0.0.1:19465/tts POST JSON {"text":"你好"}，最多 300 字符，返回单声道 PCM 16 位 WAV。模型位于 models/vits-icefall-zh-aishell3，可选 speaker 参数为 0–173，默认音色 10。服务不会自动播放。

[启停与调用示例](../README.md)
