# Model 3D zlozenia nosidla do przegladania (GLB, metry, kolory czesci): python3 eksport_glb.py (uruchamia tez nosidlo.py)
import os, sys, numpy as np, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import nosidlo as N
zlap=[]
N.render=lambda obiekty, plik, **kw: zlap.append(list(obiekty))
N.main()
ob=zlap[-1]   # widok z boku: z czlowiekiem
nazwy=['Płyta Al 3 mm','Pas Livoxa (gięty 55°)','Livox Mid-360S','Maszt Al 50×5','Kabel Livoxa','Kabel baterii','Puszka (malina, przetwornica, GPS)','Pokrywa puszki z kamerą','Bateria Parkside X20V','Głowa','Szyja','Plecy']
if len(ob)==12 and len(nazwy)==12: pass
else: print('liczba', len(ob))
sc=trimesh.Scene()
for i,(V,T,c) in enumerate(ob):
    m=trimesh.Trimesh(V/1000.0, T, process=False)
    a=180 if i>=len(ob)-3 else 255
    m.visual=trimesh.visual.ColorVisuals(m, face_colors=np.tile([int(c[0]*255),int(c[1]*255),int(c[2]*255),a],(len(T),1)))
    sc.add_geometry(m, node_name=nazwy[i] if i<len(nazwy) else f'czesc{i}', geom_name=nazwy[i] if i<len(nazwy) else f'czesc{i}')
sc.export(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'nosidlo.glb')); print('glb zapisano', len(ob))
