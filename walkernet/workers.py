"""Process pool helpers: at most 5 workers, niced."""
import os, sys
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_C = None


def _init():
    global _C
    os.nice(19)
    import courses
    _C = courses.load()


def _task(t):
    import episode
    from nn import Net
    ci, seed, mode, weights, beta, noise, collect, label = t
    net = Net(weights) if weights is not None else None
    r = episode.run_episode(_C[ci], seed, mode, net=net, beta=beta, noise=noise, collect=collect, label=label)
    r["ci"] = ci
    return r


def make_pool(n=5):
    return Pool(min(n, 5), initializer=_init)


def run(pool, tasks):
    return pool.map(_task, tasks, chunksize=1)
