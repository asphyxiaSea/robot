"""16 kHz mono. Silero segments raw streams, RNNoise processes complete utterances."""
import ctypes as C
from pathlib import Path
import os
import numpy as np
import sherpa_onnx as sh

ROOT = Path(__file__).resolve().parent / 'filters'
def enabled():
    return os.getenv('XDZS_ASR_ENHANCE','1') != '0' and not (ROOT/'disabled').exists()

def detector():
    cfg = sh.VadModelConfig()
    cfg.silero_vad.model = str(ROOT/'silero_vad.onnx')
    cfg.silero_vad.threshold = 0.40
    cfg.silero_vad.min_speech_duration = 0.13
    cfg.silero_vad.min_silence_duration = 0.70
    cfg.silero_vad.max_speech_duration = 8
    return sh.VoiceActivityDetector(cfg, buffer_size_in_seconds=30)

def segments(v, raw):
    v.accept_waveform(np.frombuffer(raw,dtype='<i2').astype('f')/32768)
    while not v.empty():
        x = np.asarray(v.front.samples)
        v.pop()
        yield np.clip(x*32768,-32768,32767).astype('<i2').tobytes()

def speech(x):
    v=detector()
    for i in range(0,len(x),1600):
        v.accept_waveform(x[i:i+1600])
        if not v.empty(): return True
    v.flush()
    return not v.empty()

# Windowed sinc low-pass for 16 <-> 48 kHz conversion.
k=np.arange(-48,49)
fir=np.sinc(k*0.31)*np.hamming(len(k))
fir=(fir/fir.sum()).astype('f')
def clean(x):
    lib=C.CDLL(str(ROOT/'librnnoise.so'))
    ptr=C.c_void_p
    lib.rnnoise_create.argtypes=[ptr]
    lib.rnnoise_create.restype=ptr
    lib.rnnoise_destroy.argtypes=[ptr]
    lib.rnnoise_destroy.restype=None
    lib.rnnoise_process_frame.argtypes=[ptr,ptr,ptr]
    lib.rnnoise_process_frame.restype=C.c_float
    assert lib.rnnoise_get_frame_size()==480
    # Pad the end to flush the 20 ms delay and keep the original duration.
    up=np.zeros(((len(x)+159)//160+2)*480,dtype='f')
    up[:len(x)*3:3]=x*(32768*3)
    up=np.convolve(up,fir,'same')
    out=np.empty_like(up)
    state=lib.rnnoise_create(None)
    if not state: raise RuntimeError('rnnoise_create failed')
    try:
        for i in range(0,len(up),480):
            lib.rnnoise_process_frame(state,out.ctypes.data+i*4,up.ctypes.data+i*4)
    finally:
        lib.rnnoise_destroy(state)
    wet=np.convolve(out,fir,'same')[960:960+len(x)*3:3]/32768
    return np.clip(.85*wet+.15*x,-1,1).astype('f')
