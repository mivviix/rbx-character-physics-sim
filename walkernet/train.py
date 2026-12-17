"""DAgger training (torch on cuda, sims/expert on CPU workers).
uv run --extra train python walkernet/train.py --hours 0.25      (resumable: state in SCRATCH/run, weights in walkernet/out)"""
import argparse, glob, json, math, os, random, shutil, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import contract as C, courses, workers, nn, episode
import eval as ev

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
RUN = os.path.join(courses.SCRATCH, "run")
GAME = os.path.expanduser("~/.config/vkBasalt-overlay/walker-net.bin")


def log(msg):
    line = time.strftime("%H:%M:%S ") + msg
    print(line, flush=True)
    with open(os.path.join(RUN, "log.txt"), "a") as f:
        f.write(line + "\n")


def fit(torch, model, opt, D, epochs, dev):
    F, Y, M, J = D
    n = len(F)
    Ft, Yt, Mt, Jt = (torch.as_tensor(v, device=dev) for v in (F, np.clip(Y / C.YAW_MAX, -1, 1), M.astype(np.int64), J.astype(np.float32)))
    tot = [0, 0, 0]
    for ep in range(epochs):
        perm = torch.randperm(n, device=dev)
        tot = [0.0, 0.0, 0.0]; nb = 0
        for i in range(0, n, 512):
            ix = perm[i:i + 512]
            o = model(Ft[ix])
            ly = torch.nn.functional.mse_loss(torch.tanh(o[:, 0]), Yt[ix])
            lm = torch.nn.functional.cross_entropy(o[:, 1:10], Mt[ix])
            lj = torch.nn.functional.binary_cross_entropy_with_logits(o[:, 10], Jt[ix])
            loss = 4 * ly + lm + lj
            opt.zero_grad(); loss.backward(); opt.step()
            tot[0] += ly.item(); tot[1] += lm.item(); tot[2] += lj.item(); nb += 1
    return [t / max(nb, 1) for t in tot]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hours", type=float, default=0.25)
    ap.add_argument("--eps0", type=int, default=60, help="iteration-0 expert episodes")
    ap.add_argument("--eps", type=int, default=30, help="episodes per DAgger iteration")
    ap.add_argument("--epochs", type=int, default=25)
    ap.add_argument("--eval-n", type=int, default=20)
    ap.add_argument("--fresh", action="store_true")
    a = ap.parse_args()
    import torch
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    if a.fresh:
        shutil.rmtree(RUN, ignore_errors=True)
    os.makedirs(RUN, exist_ok=True); os.makedirs(OUT, exist_ok=True)
    cs = courses.load()
    tr = [i for i, c in enumerate(cs) if not c["eval"]]
    evi = [i for i, c in enumerate(cs) if c["eval"]]
    evi = evi[::max(1, len(evi) // a.eval_n)][:a.eval_n]
    pool = workers.make_pool(5)
    t_start = time.time()
    rng = random.Random(0)
    chunks = sorted(glob.glob(RUN + "/data_*.npz"))
    state = json.load(open(RUN + "/state.json")) if os.path.exists(RUN + "/state.json") else dict(iter=0, elapsed=0.0)
    state.setdefault("best", -1.0)
    parts = [np.load(f) for f in chunks]
    D = [np.concatenate([p[k] for p in parts]) for k in "FYMJ"] if parts else None
    model = torch.nn.Sequential(torch.nn.Linear(C.N_IN, C.N_H1), torch.nn.ReLU(), torch.nn.Linear(C.N_H1, C.N_H2), torch.nn.ReLU(), torch.nn.Linear(C.N_H2, C.N_OUT)).to(dev)
    if os.path.exists(RUN + "/ckpt.pt"):
        ck = torch.load(RUN + "/ckpt.pt", weights_only=False); mean, std = ck["mean"], ck["std"]; model.load_state_dict(ck["model"])
    else:
        mean = std = None
    opt = torch.optim.Adam(model.parameters(), lr=2e-3)

    def weights():
        sd = {k: v.detach().cpu().numpy() for k, v in model.state_dict().items()}
        return dict(mean=mean, std=std, W1=sd["0.weight"], b1=sd["0.bias"], W2=sd["2.weight"], b2=sd["2.bias"], W3=sd["4.weight"], b3=sd["4.bias"])

    class Norm(torch.nn.Module):   # normalisation folded in front of the model during fit
        pass
    raw_model = model
    it = state["iter"]
    log("start: courses train %d eval %d, device %s, samples %d, iter %d" % (len(tr), len(evi), dev, 0 if D is None else len(D[0]), it))
    while (state["elapsed"] + time.time() - t_start) < a.hours * 3600:
        t0 = time.time()
        if it == 0:
            tasks = [(rng.choice(tr), rng.randrange(1 << 30), "expert", None, 0.0, 1.0 if k % 2 else 0.0, True, True) for k in range(a.eps0)]
            beta = 1.0
        else:
            beta = max(0.0, 0.5 * 0.6 ** (it - 1)) if it < 6 else 0.0
            w = weights()
            tasks = [(rng.choice(tr), rng.randrange(1 << 30), "net", w, beta, 0.3 if k % 3 == 0 else 0.0, True, True) for k in range(a.eps)]
        rs = workers.run(pool, tasks)
        rs = [r for r in rs if "F" in r]
        new = [np.concatenate([r[k] for r in rs]) for k in "FYMJ"]
        np.savez(RUN + "/data_%03d.npz" % it, F=new[0], Y=new[1], M=new[2], J=new[3])
        D = new if D is None else [np.concatenate([D[i], new[i]]) for i in range(4)]
        t_roll = time.time() - t0
        if mean is None:
            mean = D[0].mean(0).astype(np.float32); std = np.maximum(D[0].std(0), 0.05).astype(np.float32)
        # fold the normalisation into training: train on normalised inputs
        Dn = [((D[0] - mean) / std).astype(np.float32)] + D[1:]
        losses = fit(torch, model, opt, Dn, a.epochs if it else a.epochs * 2, dev)
        for g in opt.param_groups:
            g["lr"] = max(3e-4, g["lr"] * 0.85)
        w = weights()
        e = ev.evaluate(pool, "net", evi, 3, w)
        if e["success"] > state["best"]:
            state["best"] = e["success"]; nn.write_wnet(RUN + "/best.bin", w)
        it += 1
        state["iter"] = it; state["elapsed"] += time.time() - t0
        json.dump(state, open(RUN + "/state.json", "w"))
        torch.save(dict(model=model.state_dict(), mean=mean, std=std), RUN + "/ckpt.pt")
        log("iter %d beta %.2f data %d (+%d, rollouts %.0fs, %d/%d ep succeeded) loss yaw %.4f move %.3f jump %.3f | eval net success %.0f%% time %.1fs" % (
            it - 1, beta, len(D[0]), len(new[0]), t_roll, sum(r["success"] for r in rs), len(rs), *losses, 100 * e["success"], e["mean_time"]))
    # export the best-eval checkpoint (not the last) + parity
    w = nn.read_wnet(RUN + "/best.bin") if os.path.exists(RUN + "/best.bin") else weights()
    log("exporting best checkpoint (eval success %.0f%%)" % (100 * state["best"]))
    nn.write_wnet(OUT + "/walker-net.bin", w)
    os.makedirs(os.path.dirname(GAME), exist_ok=True)
    shutil.copy(OUT + "/walker-net.bin", GAME)
    net = nn.Net(w)
    par = dict(p=0.02, cases=[])
    r2 = random.Random(5)
    for k in range(40):
        if len(par["cases"]) >= 200: break
        episode.run_episode(cs[r2.choice(evi)], r2.randrange(1 << 30), "net", net=net, collect=False, label=False, parity=par)
    par["cases"] = par["cases"][:200]
    nn.write_parity(OUT + "/parity.bin", par["cases"], net)
    log("exported %s (+copy to %s), parity.bin: %d cases" % (OUT + "/walker-net.bin", GAME, len(par["cases"])))
    pool.close()


if __name__ == "__main__":
    main()
