"""Trasa z GLIM (zrzut _dump_path: traj_imu.txt albo traj_lidar.txt, format TUM: t x y z qx qy qz qw) -> pozy.npz i trasa.csv
w formacie l2_petle.py, zeby gesta chmure, rzut i ocene liczyc ta sama droga co dla Point-LIO / FAST-LIO2.

    python glim_pozy.py <katalog_zrzutu_glim> <katalog_wyniku> [--ext x,y,z]

Potem: python l2_petle.py <wynik>/pozy.npz <wynik> --surowe l2.bag --tylko-gesta
ext = polozenie lidaru w ukladzie IMU (L2: 0.007698,0.014655,-0.00667) - potrzebne tylko, gdy jest sama trasa lidaru."""
import argparse, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from l2_petle import kwat_R


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('zrzut'); ap.add_argument('wyjscie'); ap.add_argument('--ext', default='0.007698,0.014655,-0.00667')
    a = ap.parse_args()
    os.makedirs(a.wyjscie, exist_ok=True)
    ext = np.array([float(x) for x in a.ext.split(',')])
    p_imu, p_lid = os.path.join(a.zrzut, 'traj_imu.txt'), os.path.join(a.zrzut, 'traj_lidar.txt')
    plik = p_imu if os.path.exists(p_imu) else p_lid
    A = np.loadtxt(plik, ndmin=2)
    A = A[np.argsort(A[:, 0])]
    A = A[np.r_[True, np.diff(A[:, 0]) > 1e-4]]
    poz = []
    for t, x, y, z, qx, qy, qz, qw in A:
        T = np.eye(4); T[:3, :3] = kwat_R((qx, qy, qz, qw)); T[:3, 3] = (x, y, z)
        if plik == p_lid:                                    # pozycja lidaru -> pozycja IMU (lidar lezy w ukladzie IMU w `ext`)
            T[:3, 3] -= T[:3, :3] @ ext
        poz.append(T)
    poz = np.array(poz)
    np.savez_compressed(os.path.join(a.wyjscie, 'pozy.npz'), czasy=A[:, 0], petle=poz, bez=poz)
    with open(os.path.join(a.wyjscie, 'trasa.csv'), 'w') as f:
        f.write('t;x;y;z\n')
        for t, T in zip(A[:, 0], poz):
            f.write(f'{t:.3f};{T[0, 3]:.3f};{T[1, 3]:.3f};{T[2, 3]:.3f}\n')
    d = np.linalg.norm(np.diff(poz[:, :3, 3], axis=0), axis=1).sum()
    print(f'GLIM ({os.path.basename(plik)}): {len(poz)} pozycji, {A[-1, 0] - A[0, 0]:.0f} s, trasa {d:.0f} m -> {a.wyjscie}/pozy.npz, trasa.csv')


if __name__ == '__main__':
    main()
