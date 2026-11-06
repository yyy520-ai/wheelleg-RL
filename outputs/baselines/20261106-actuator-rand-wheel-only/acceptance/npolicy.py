"""Load an SB3 PPO MlpPolicy actor from a .zip without torch (numpy forward)."""
import io, pickle, zipfile, collections, numpy as np
DT = {"FloatStorage": np.float32, "DoubleStorage": np.float64, "LongStorage": np.int64}
def _load_pth(raw):
    z = zipfile.ZipFile(io.BytesIO(raw)); names = z.namelist(); pre = names[0].split("/")[0]
    def rebuild(storage, offset, size, stride, *a):
        dtype, buf = storage
        arr = np.frombuffer(buf, dtype)
        return np.lib.stride_tricks.as_strided(arr[offset:], shape=size, strides=[s*arr.itemsize for s in stride]).copy() if size else arr[offset:offset+1].copy().reshape(())
    class U(pickle.Unpickler):
        def find_class(self, mod, name):
            if name == "_rebuild_tensor_v2": return rebuild
            if name == "OrderedDict": return collections.OrderedDict
            if name.endswith("Storage"): return name
            if mod.startswith("torch"): return lambda *a, **k: None
            return super().find_class(mod, name)
        def persistent_load(self, pid):
            _, stype, key, loc, n = pid
            return (DT[stype], z.read(f"{pre}/data/{key}"))
    return U(io.BytesIO(z.read(f"{pre}/data.pkl"))).load()
class NumpyPPO:
    def __init__(self, path):
        sd = _load_pth(zipfile.ZipFile(path).read("policy.pth"))
        self.layers = [(sd[f"mlp_extractor.policy_net.{i}.weight"], sd[f"mlp_extractor.policy_net.{i}.bias"]) for i in (0, 2)]
        self.out = (sd["action_net.weight"], sd["action_net.bias"])
    def predict(self, obs, deterministic=True):
        h = np.asarray(obs, np.float64)
        for w, b in self.layers: h = np.tanh(w @ h + b)
        return np.clip(self.out[0] @ h + self.out[1], -1, 1).astype(np.float32), None
