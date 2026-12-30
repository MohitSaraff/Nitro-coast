#!/usr/bin/env python3
"""Rebuilds assets.js, which lets index.html run when it is opened straight from disk (double click).
Web players never download it. Run this after changing models, textures or skies: python3 models/make-offline.py"""
import base64, json, os
HERE = os.path.dirname(os.path.abspath(__file__)); TYPES = {'glb': 'model/gltf-binary', 'webp': 'image/webp', 'png': 'image/png', 'jpg': 'image/jpeg', 'json': 'application/json'}; out = {}
for folder, dirs, files in os.walk(HERE):
    dirs[:] = [d for d in sorted(dirs) if d not in ('draco', 'thumb')]
    for f in sorted(files):
        ext = f.rsplit('.', 1)[-1].lower()
        if ext in TYPES:
            path = os.path.join(folder, f); key = 'models/' + os.path.relpath(path, HERE).replace(os.sep, '/')
            out[key] = f'data:{TYPES[ext]};base64,' + base64.b64encode(open(path, 'rb').read()).decode()
with open(os.path.join(HERE, 'assets.js'), 'w') as f:
    f.write('/* Embedded copies of the models so index.html also works when opened directly. Made by make-offline.py */\nwindow.RALLY_ASSETS=' + json.dumps(out) + ';\n')
print(f'assets.js: {len(out)} files, {os.path.getsize(os.path.join(HERE, "assets.js")) / 1048576:.1f} MB')
