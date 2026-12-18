"""Proby startu SLAM na jednym nagraniu Livox (18.12.2026): kilka wariantow rownolegle, bez zmiany mapy nagrania.

    python slam_proby.py <katalog_sesji> <wyjscie> "nazwa|POMIN=2|fastlio=0|par:=x ..." ...     (w srodowisku ros1_l2, ROS wczytany)

POMIN: ile sekund poczatku pominac; POMIN=auto - najspokojniejsze 0,6 s (zyroskop) w pierwszej minucie.
Wynik: tabela miar (wyniki.txt) i widoki z gory (PNG) - drzenie trasy, zgodnosc z pionem, grubosc plaszczyzn."""
import os, sys, re, time, math, socket, subprocess as sp, json
import numpy as np
TU = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, TU)


def spokojna_chwila(kat, do_s=60.0, okno=0.6):
    """Sekunda nagrania (liczona od pierwszego pakietu chmury), od ktorej przez `okno` s czujnik najmniej sie obraca."""
    import livox_bag as B
    _, td, IM, _ = B.wczytaj(kat)
    t = np.array([v[0] for _, v in IM], float) / 1e9 - td.min() / 1e9
    w = np.linalg.norm(np.array([v[1] for _, v in IM]), axis=1); a = np.array([v[2] for _, v in IM])
    n = int(okno * 200); m = np.where((t > 1.5) & (t < do_s))[0]; naj = (1e9, 2.0)
    for i in m[::5]:
        if i + n < len(t):
            s = math.degrees(w[i:i + n].mean()) + 5 * float(np.linalg.norm(a[i:i + n].std(0)))
            naj = min(naj, (s, t[i]))
    return naj[1], naj[0]


def slam(bag, d, port, fast, par, tempo):
    env = dict(os.environ, ROS_MASTER_URI=f'http://localhost:{port}', ROS_HOSTNAME='localhost', ROS_LOG_DIR=d + '/ros')
    src = open(f'{TU}/{"fast_lio" if fast else "point_lio"}_livox.launch').read()
    src = src.replace('pcd_save_en: true', 'pcd_save_en: false')
    if not fast:                                            # nie dotykac wspolnego PCD/scans.pcd (moze sie liczyc inna mapa)
        src = src.replace('<param name="runtime_pos_log_enable"', '<param name="pcd_save/pcd_save_en" type="bool" value="0" />\n\t\t<param name="runtime_pos_log_enable"')
    open(d + '/p.launch', 'w').write(src)
    L = open(d + '/log.txt', 'w'); P = []
    r = lambda *c: P.append(sp.Popen(c, env=env, stdout=L, stderr=L)) or P[-1]
    r('roscore', '-p', str(port)); time.sleep(5)
    r('roslaunch', d + '/p.launch', *par); time.sleep(6)
    tem = ['/Odometry', '/cloud_registered'] if fast else ['/pointlio/odom', '/pointlio/cloud_registered']
    rb = r('rosbag', 'record', '-O', d + '/wynik.bag', *tem); time.sleep(3)
    sp.run(['rosbag', 'play', '--quiet', '-r', str(tempo), bag], env=env, stdout=L, stderr=L); time.sleep(12)
    for p in (rb, P[1], P[0]):
        p.send_signal(2)
        try: p.wait(40)
        except sp.TimeoutExpired: p.kill()


def miary(d, bag, opis):
    import l2_petle as LP, l2_wyrownanie as W
    from scipy.spatial import cKDTree
    poz, sk, cz, _ = LP.czytaj_bag(d + '/wynik.bag')
    X = np.array([T[:3, 3] for T in poz]); dl = lambda Y: float(np.linalg.norm(np.diff(Y, axis=0), axis=1).sum())
    # skok rotacji SLAM wobec zyroskopu
    tz, wz = LP.czytaj_zyro(bag); E = []
    for j in range(5, len(poz) - 1, 3):
        i0, i1 = np.searchsorted(tz, (cz[j], cz[j + 1]))
        if i1 - i0 < 10: continue
        R = np.eye(3)
        for k in range(i0, i1): R = R @ LP.exp_so3(wz[k] * .005)
        E.append(math.degrees(np.linalg.norm(LP.log_so3(R.T @ poz[j][:3, :3].T @ poz[j + 1][:3, :3]))))
    g = W.czytaj_akcel(bag); g = g if g is not None else None
    Q, N = [], []
    for j in range(0, len(poz), 2):
        P = sk[j]; r = np.linalg.norm(P, axis=1); P = P[(r > 1.2) & (r < 18)]
        Q.append(LP.przeksztalc(poz[j], P)); N.append(np.full(len(P), cz[j] - cz[0]))
    Q = np.concatenate(Q); N = np.concatenate(N)
    # pion mapy: srednie przyspieszenie w ukladzie mapy
    try:
        ta, aa = g[0], g[1]; G = []
        for j in range(len(poz)):
            i = np.searchsorted(ta, cz[j]); G.append(poz[j][:3, :3] @ aa[max(0, i - 10):i + 10].mean(0))
        G = np.array(G); up = G.mean(0) / np.linalg.norm(G.mean(0)); prz = math.degrees(math.acos(min(1, up[2])))
        ok = np.array([G[i:i + 100].mean(0) for i in range(0, len(G) - 100, 50)]); ok /= np.linalg.norm(ok, axis=1)[:, None]
        roz = float(np.percentile(np.degrees(np.arccos(np.clip(ok @ up, -1, 1))), 90))
    except Exception as e:
        print('pion:', e); up, prz, roz = np.array([0, 0, 1.]), -1, -1
    rng = np.random.default_rng(1); kd = cKDTree(Q); gr, gr2 = [], []
    for i in rng.choice(len(Q), 12000, replace=False):
        I = kd.query_ball_point(Q[i], 0.25)
        if len(I) < 40: continue
        w = np.linalg.eigvalsh(np.cov(Q[I].T)); s = np.sqrt(np.maximum(w, 0))
        if s[1] < 0.07: continue                             # krawedz / drut
        gr.append(s[0]); 
        if np.ptp(N[I]) > 30: gr2.append(s[0])
    z = np.cross(up, [1, 0, 0]); z /= np.linalg.norm(z); x = np.cross(z, up); U = Q @ np.stack([x, z, up], 1); UX = X @ np.stack([x, z, up], 1)
    wyn = dict(opis=opis, poz=len(poz), trasa10Hz=round(dl(X), 1), trasa2Hz=round(dl(X[::5]), 1), zyro_vs_slam_st=[round(float(np.percentile(E, p)), 2) for p in (50, 90)],
               przechyl_mapy=round(prz, 2), pion_rozrzut_p90=round(roz, 2), koniec_start_xyz=(UX[-1] - UX[0]).round(2).tolist(),
               grubosc_cm=[round(float(np.percentile(gr, p) * 100), 2) for p in (25, 50, 75)], grubosc_powroty_cm=[round(float(np.percentile(gr2, p) * 100), 2) for p in (25, 50, 75)] if len(gr2) > 50 else None)
    print(json.dumps(wyn), flush=True)
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    h = np.median(UX[:, 2]); f, ax = plt.subplots(1, 2, figsize=(20, 11))
    m = np.abs(U[:, 2] - h) < 0.3; c = np.median(UX[:, :2], 0)
    ax[0].scatter(U[m, 0], U[m, 1], c=N[m], s=.15, cmap='turbo', lw=0); ax[0].plot(UX[:, 0], UX[:, 1], 'k', lw=.5); ax[0].set_aspect('equal'); ax[0].set_xlim(UX[:, 0].min() - 8, UX[:, 0].max() + 8); ax[0].set_ylim(UX[:, 1].min() - 8, UX[:, 1].max() + 8)
    m = np.abs(U[:, 1] - c[1]) < 0.4; ax[1].scatter(U[m, 0], U[m, 2], c=N[m], s=.3, cmap='turbo', lw=0); ax[1].set_aspect('equal'); ax[1].set_xlim(c[0] - 16, c[0] + 16); ax[1].set_ylim(h - 5, h + 9)
    f.suptitle(f'{opis}  (kolor = czas)  grubosc {wyn["grubosc_cm"]}'); f.tight_layout(); f.savefig(d + '.png', dpi=75)


def jeden(kat, out, w):
    nazwa, *op = w.split('|'); d = f'{out}/{nazwa}'; os.makedirs(d, exist_ok=True); o = dict(x.split('=', 1) for x in op if '=' in x and ':=' not in x)
    par = [p for x in op if ':=' in x for p in x.split()]
    pom = o.get('POMIN', '2')
    if pom == 'auto': pom, s = spokojna_chwila(kat); print(f'{nazwa}: spokojna chwila {pom:.2f} s (miara {s:.1f})', flush=True)
    bag = d + '/l2.bag'
    sp.run([sys.executable, TU + '/livox_bag.py', kat, bag], env=dict(os.environ, L2_POMIN_START=str(pom)), stdout=open(d + '/bag.txt', 'w'), stderr=sp.STDOUT, check=True)
    s = socket.socket(); s.bind(('127.0.0.1', 0)); port = s.getsockname()[1]; s.close()
    slam(bag, d, port, o.get('fastlio') == '1', par, float(o.get('TEMPO', '2')))
    miary(d, bag, f'{os.path.basename(kat)[:15]} {w}')


if __name__ == '__main__':
    from concurrent.futures import ThreadPoolExecutor
    kat, out = sys.argv[1:3]; os.makedirs(out, exist_ok=True)
    if os.environ.get('JEDEN'): jeden(kat, out, sys.argv[3]); sys.exit()
    with ThreadPoolExecutor(int(os.environ.get('ILE', '3'))) as ex:
        for w, r in zip(sys.argv[3:], ex.map(lambda w: sp.run([sys.executable, __file__, kat, out, w], env=dict(os.environ, JEDEN='1'), capture_output=True, text=True), sys.argv[3:])):
            print(r.stdout, r.stderr[-800:] if r.returncode else '', flush=True)
