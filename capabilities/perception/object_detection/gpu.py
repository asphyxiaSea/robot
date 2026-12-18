import ctypes as ct
import hashlib
from pathlib import Path
import numpy as np
import tensorrt as trt

logger = trt.Logger(trt.Logger.WARNING)
cuda = ct.CDLL("libcudart.so.13")


def check(code):
    if code:
        raise RuntimeError(f"CUDA error {code}")


class Engine:
    def __init__(self, path):
        engine = path.with_suffix(".engine")
        if hashlib.sha256(path.read_bytes()).hexdigest() != engine.with_suffix(".sha256").read_text().strip():
            raise ValueError("Rebuild engine after changing ONNX")
        self.runtime = trt.Runtime(logger)
        self.net = self.runtime.deserialize_cuda_engine(engine.read_bytes())
        self.ctx = self.net.create_execution_context()
        self.stream = ct.c_void_p()
        check(cuda.cudaStreamCreate(ct.byref(self.stream)))
        self.buffers = {}
        for name in self.net:
            shape = tuple(self.net.get_tensor_shape(name))
            assert self.net.get_tensor_dtype(name) == trt.float32
            ptr = ct.c_void_p()
            check(cuda.cudaMalloc(ct.byref(ptr),ct.c_size_t(int(np.prod(shape))*4)))
            self.buffers[name] = ptr
            assert self.ctx.set_tensor_address(name,ptr.value)
            if self.net.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self.src = ptr
            else:
                self.dst = ptr
                self.out = np.empty(shape,np.float32)

    def __call__(self, image):
        check(cuda.cudaMemcpyAsync(self.src,ct.c_void_p(image.ctypes.data),ct.c_size_t(image.nbytes),1,self.stream))
        if not self.ctx.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT inference failed")
        check(cuda.cudaMemcpyAsync(ct.c_void_p(self.out.ctypes.data),self.dst,ct.c_size_t(self.out.nbytes),2,self.stream))
        check(cuda.cudaStreamSynchronize(self.stream))
        return self.out


if __name__ == "__main__":
    import sys
    path = Path(sys.argv[1])
    builder = trt.Builder(logger)
    net = builder.create_network(0)
    parser = trt.OnnxParser(net,logger)
    blob = path.read_bytes()
    if not parser.parse(blob):
        raise RuntimeError([str(parser.get_error(i)) for i in range(parser.num_errors)])
    cfg = builder.create_builder_config()
    cfg.set_flag(trt.BuilderFlag.FP16)
    cfg.builder_optimization_level = 3
    cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE,1<<30)
    plan = builder.build_serialized_network(net,cfg)
    if plan is None:
        raise RuntimeError("Build failed")
    tmp = path.with_suffix(".tmp")
    tmp.write_bytes(bytes(plan))
    path.with_suffix(".sha256").write_text(hashlib.sha256(blob).hexdigest())
    tmp.replace(path.with_suffix(".engine"))
