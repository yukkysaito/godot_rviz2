"""Bundle only the Android ELF dependency closure. Godot supplies libc++."""
import json
from pathlib import Path
import re
import shutil
import subprocess

root = Path('.android')
addon = Path('godot-project/addons/godot_rviz2')
view = addon / 'android'
system = {'libc.so', 'libm.so', 'libdl.so', 'liblog.so', 'libandroid.so', 'libc++_shared.so'}

def needs(path):
    dynamic = subprocess.check_output(['readelf','-d',path], text=True)
    return set(re.findall(r'NEEDED.*?\[(.*?)\]',dynamic)) - system

with (view / 'extension.inc').open('w') as file:
    for arch in ('x86_64', 'arm64'):
        if (view / f'libviewer.{arch}.so').exists():
            print(f'android.{arch} = "res://addons/godot_rviz2/android/libviewer.{arch}.so"',file=file)
    print('\n[dependencies]', file=file)
    for arch,ws in [('x86_64','ros'),('arm64','ros-arm')]:
        viewer = view / f'libviewer.{arch}.so'
        if not viewer.exists():
            continue
        directory = view / 'ros' / arch
        directory.mkdir(parents=True,exist_ok=True)
        todo, done = needs(viewer), set()
        while todo:
            name = todo.pop()
            path = root / ws / 'install/lib' / name
            shutil.copyfile(path, directory/name)
            done.add(name)
            todo |= needs(path) - done
        print(f'android.{arch} = ' + json.dumps({f'res://addons/godot_rviz2/android/ros/{arch}/{lib}':'' for lib in sorted(done)}),file=file)

subprocess.run(["cmake", f"-DGODOT_ADDON_DIR={addon.resolve()}",
                "-P", "godot_rviz2/configure_extension.cmake"], check=True)
