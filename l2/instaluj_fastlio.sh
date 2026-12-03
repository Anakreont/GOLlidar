#!/usr/bin/env bash
# FAST-LIO2 (hku-mars/FAST_LIO) obok Point-LIO w ~/catkin_l2 - do porownania liczenia trasy na tych samych nagraniach.
#   bash ~/GOLlidar/l2/instaluj_fastlio.sh        potem:  L2_SLAM=fastlio ~/bin/l2_mapa <sesja> <wynik>
# Poprawki zrodel: bez Pythona/matplotlib (nieuzywane), C++17 i naglowki pod nowe kompilatory, a przy starcie os Z mapy
# ustawiana wzdluz grawitacji (FAST-LIO zostawia mape w ukladzie pierwszej pozycji IMU - nasz skaner jest pochylony).
set -euo pipefail
CEL="${CEL:-$HOME/ros1_l2}"; WS="${WS:-$HOME/catkin_l2}"; MM="$HOME/.local/bin/micromamba"
export MAMBA_ROOT_PREFIX="$HOME/.micromamba"
FL="$WS/src/FAST_LIO"
[ -d "$FL" ] || git clone --depth 1 --recursive https://github.com/hku-mars/FAST_LIO "$FL"
[ -f "$FL/include/ikd-Tree/ikd_Tree.cpp" ] || git -C "$FL" submodule update --init --recursive
# atrapa pakietu livox_ros_driver: FAST-LIO potrzebuje tylko jego dwoch typow wiadomosci (sterownika Livox nie instalujemy)
LV="$WS/src/livox_ros_driver"
if [ ! -f "$LV/package.xml" ]; then
  mkdir -p "$LV/msg"
  printf 'uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n' > "$LV/msg/CustomPoint.msg"
  printf 'Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\nCustomPoint[] points\n' > "$LV/msg/CustomMsg.msg"
  cat > "$LV/package.xml" <<'X'
<?xml version="1.0"?>
<package format="2"><name>livox_ros_driver</name><version>0.0.1</version><description>same typy wiadomosci Livox (atrapa dla FAST-LIO)</description>
<maintainer email="x@x.pl">gollidar</maintainer><license>MIT</license><buildtool_depend>catkin</buildtool_depend>
<depend>std_msgs</depend><build_depend>message_generation</build_depend><exec_depend>message_runtime</exec_depend></package>
X
  cat > "$LV/CMakeLists.txt" <<'X'
cmake_minimum_required(VERSION 3.5)
project(livox_ros_driver)
find_package(catkin REQUIRED COMPONENTS std_msgs message_generation)
add_message_files(FILES CustomPoint.msg CustomMsg.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS std_msgs message_runtime)
X
fi
python3 - "$FL" <<'PY'
import re, sys
fl = sys.argv[1]
def zmien(plik, f):
    p = fl + '/' + plik; s = open(p).read(); n = f(s)
    if n != s: open(p, 'w').write(n); print('poprawiono', plik)
zmien('CMakeLists.txt', lambda s: s.replace('find_package(PythonLibs REQUIRED)', '').replace('-std=c++14', '-std=c++17').replace('-std=c++0x', '-std=c++17'))
zmien('src/laserMapping.cpp', lambda s: s.replace('#include <Python.h>\n', ''))
zmien('include/common_lib.h', lambda s: s if '#include <deque>' in s else
      '#include <deque>\n#include <vector>\n#include <string>\n#include <cstdint>\n#include <iostream>\n#include <mutex>\n' + s)
def grawitacja(s):
    if 'GOLLIDAR_GRAWITACJA' in s: return s
    stare = 'init_state.grav = S2(- mean_acc / mean_acc.norm() * G_m_s2);'
    assert stare in s, 'nie znaleziono miejsca ustawiania grawitacji w IMU_Processing.hpp'
    nowe = ('/* GOLLIDAR_GRAWITACJA: os Z mapy wzdluz grawitacji */\n'
            '  init_state.rot = SO3(Eigen::Quaterniond::FromTwoVectors(V3D(mean_acc / mean_acc.norm()), V3D(0, 0, 1)));\n'
            '  init_state.grav = S2(V3D(0, 0, -G_m_s2));')
    return s.replace(stare, nowe)
zmien('src/IMU_Processing.hpp', grawitacja)
PY
mkdir -p "$FL/PCD"
# generator naglowkow wiadomosci ROS (gencpp) wymaga empy 3.x - z empy 4 konczy sie bledem "module 'em' has no attribute 'RAW_OPT'"
"$MM" run -p "$CEL" python -c "import em,sys; sys.exit(0 if hasattr(em,'RAW_OPT') else 1)" 2>/dev/null || "$MM" run -p "$CEL" pip install -q "empy==3.3.4"
echo "== kompiluje FAST_LIO (kilka minut)"
# -j4 czasem kompiluje FAST-LIO przed wygenerowaniem jego wiadomosci (fast_lio/Pose6D.h) - wtedy drugi raz po kolei
"$MM" run -p "$CEL" bash -c "cd '$WS' && catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -j4" || \
  "$MM" run -p "$CEL" bash -c "cd '$WS' && catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -j1"
[ -x "$WS/devel/lib/fast_lio/fastlio_mapping" ] && echo "Gotowe: FAST-LIO skompilowany. Uzycie: L2_SLAM=fastlio ~/bin/l2_mapa <sesja> <wynik>"
