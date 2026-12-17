"""WNET weights file, numpy forward (workers, parity), parity.bin writer. torch is only imported by train.py."""
import struct
import numpy as np
import contract as C


class Net:
    """numpy MLP: in -> h1 -> h2 -> 11, ReLU. p = dict(mean, std, W1, b1, W2, b2, W3, b3) (W is (out, in))."""
    def __init__(self, p):
        self.p = {k: np.asarray(v, np.float32) for k, v in p.items()}

    def forward(self, f):
        p = self.p
        x = (f - p["mean"]) / p["std"]
        x = np.maximum(p["W1"] @ x + p["b1"], 0)
        x = np.maximum(p["W2"] @ x + p["b2"], 0)
        return p["W3"] @ x + p["b3"]


def write_wnet(path, p):
    n_in, n_h1, n_h2, n_out = p["W1"].shape[1], p["W1"].shape[0], p["W2"].shape[0], p["W3"].shape[0]
    with open(path, "wb") as f:
        f.write(b"WNET" + struct.pack("<5I", 1, n_in, n_h1, n_h2, n_out))
        for k in ("mean", "std", "W1", "b1", "W2", "b2", "W3", "b3"):
            f.write(np.ascontiguousarray(p[k], dtype="<f4").tobytes())


def read_wnet(path):
    with open(path, "rb") as f:
        assert f.read(4) == b"WNET"
        ver, n_in, n_h1, n_h2, n_out = struct.unpack("<5I", f.read(20))
        rd = lambda *shape: np.frombuffer(f.read(4 * int(np.prod(shape))), "<f4").reshape(shape).copy()
        return dict(mean=rd(n_in), std=rd(n_in), W1=rd(n_h1, n_in), b1=rd(n_h1), W2=rd(n_h2, n_h1), b2=rd(n_h2), W3=rd(n_out, n_h2), b3=rd(n_out))


def write_parity(path, cases, net):
    """cases: (hist, cam_rad, nxt_after, prev_yaw, prev_jump, feat, out, path, nxt_before) tuples. See SPEC.md."""
    with open(path, "wb") as f:
        f.write(b"WPAR" + struct.pack("<3I", 1, len(cases), C.N_IN))
        for hist, cam, nb, na, py, pj, path_, feat, out in cases:
            f.write(struct.pack("<4I3f", len(hist), len(path_), nb, na, cam, py, 1.0 if pj else 0.0))
            f.write(np.asarray(hist, "<f4").tobytes())
            f.write(np.asarray(path_, "<f4").tobytes())
            f.write(np.asarray(feat, "<f4").tobytes())
            f.write(np.asarray(out, "<f4").tobytes())
            yaw, mv, jp = C.decode(out)
            f.write(struct.pack("<fII", yaw, mv, 1 if jp else 0))
