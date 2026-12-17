from pathlib import Path

import time
import soundfile as sf
import sherpa_onnx

MODEL_DIR = Path(__file__).resolve().parents[3] / "data" / "models" / "asr" / "sensevoice"
WAV_FILE = f"{MODEL_DIR}/test_wavs/zh.wav"

# 创建中文语音识别器
recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
    model=f"{MODEL_DIR}/model.int8.onnx",
    tokens=f"{MODEL_DIR}/tokens.txt",
    num_threads=2,
    provider="cpu",
    language="zh",
    use_itn=True,
    debug=False,
)

print("模型加载成功，开始识别...")

# 读取 WAV 音频
audio, sample_rate = sf.read(
    WAV_FILE,
    dtype="float32",
    always_2d=True,
)

# 转换为单声道
audio = audio[:, 0]

# 创建识别流
stream = recognizer.create_stream()
stream.accept_waveform(sample_rate, audio)

# 执行识别
start = time.perf_counter()
recognizer.decode_stream(stream)
elapsed = time.perf_counter() - start

# 输出结果
result = stream.result

print("\n========== 识别结果 ==========")
print("文本：", result.text)
print("音频时长：%.2f 秒" % (len(audio) / sample_rate))
print("识别耗时：%.2f 秒" % elapsed)
print("==============================")
