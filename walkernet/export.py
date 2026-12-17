"""Export a WNET file: copy to ~/.config/vkBasalt-overlay/walker-net.bin and write out/parity.bin from net rollouts on the eval courses.
python walkernet/export.py [net.bin]   (default out/walker-net.bin)"""
import os, random, shutil, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import courses, episode, nn

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
GAME = os.path.expanduser("~/.config/vkBasalt-overlay/walker-net.bin")

if __name__ == "__main__":
    src = sys.argv[1] if len(sys.argv) > 1 else OUT + "/walker-net.bin"
    if os.path.abspath(src) != os.path.abspath(OUT + "/walker-net.bin"):
        shutil.copy(src, OUT + "/walker-net.bin")
    shutil.copy(OUT + "/walker-net.bin", GAME)
    net = nn.Net(nn.read_wnet(src))
    cs = courses.load()
    evi = [i for i, c in enumerate(cs) if c["eval"]]
    par = dict(p=0.15, cases=[])
    r = random.Random(5)
    for _ in range(60):
        if len(par["cases"]) >= 200: break
        episode.run_episode(cs[r.choice(evi)], r.randrange(1 << 30), "net", net=net, collect=False, label=False, parity=par)
    par["cases"] = par["cases"][:200]
    nn.write_parity(OUT + "/parity.bin", par["cases"], net)
    print("exported", OUT + "/walker-net.bin", "->", GAME, "; parity.bin cases:", len(par["cases"]))
