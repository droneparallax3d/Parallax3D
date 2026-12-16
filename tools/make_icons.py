# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Make the coloured interface icons in frontend/images from Lucide shapes (ISC licence).

    npm pack lucide-static && tar xzf lucide-static-*.tgz   (gives package/icons/*.svg)
    pip install cairosvg pillow
    python tools/make_icons.py <folder with package/> <frontend/images>
"""
import os, sys
os.chdir(sys.argv[1]) if len(sys.argv) > 1 else None
_OUT = sys.argv[2] if len(sys.argv) > 2 else "out"
os.makedirs(_OUT, exist_ok=True)
import cairosvg, io, re
from PIL import Image, ImageDraw
M = {  # file -> (lucide icon, top colour, bottom colour)
 'dashboard.png':('layout-dashboard','#3b82f6','#1d4ed8'), 'Trajactory.png':('route','#14b8a6','#0f766e'),
 'Process.png':('workflow','#8b5cf6','#6d28d9'), 'Result.png':('chart-column','#22c55e','#15803d'),
 'GPS-PPK.png':('satellite','#0ea5e9','#0369a1'), 'Admin.png':('shield-user','#6366f1','#4338ca'),
 'help.png':('circle-help','#f59e0b','#b45309'), 'New Project.png':('folder-plus','#3b82f6','#1e40af'),
 'folder.png':('folder-open','#f59e0b','#c2410c'), 'image.png':('image','#06b6d4','#0e7490'),
 'Add Images.png':('image-plus','#10b981','#047857'), 'Position.png':('map-pin','#ef4444','#b91c1c'),
 'sharpen.png':('focus','#a855f7','#7e22ce'), 'camera.png':('camera','#334155','#0f172a'),
 'height.png':('mountain','#84cc16','#4d7c0f'), 'Drone data.png':('plane','#0ea5e9','#1d4ed8'),
 'Drone model.png':('plane-takeoff','#f97316','#c2410c'), 'Convert to RINEX.png':('file-cog','#64748b','#334155'),
 'Report.png':('file-text','#ec4899','#be185d'), 'download.png':('download','#22c55e','#166534'),
}
def hexc(h): return tuple(int(h[i:i+2],16) for i in (1,3,5))
def glyph(name, px):
    svg=open(f'package/icons/{name}.svg').read()
    svg=re.sub(r'stroke="currentColor"','stroke="#ffffff"',svg)
    png=cairosvg.svg2png(bytestring=svg.encode(), output_width=px, output_height=px)
    return Image.open(io.BytesIO(png)).convert('RGBA')
def tile(name, c1, c2, S=512, scale=1.0, angle=0):
    S4=S*2
    grad=Image.new('RGBA',(S4,S4))
    a,b=hexc(c1),hexc(c2); d=ImageDraw.Draw(grad)
    for y in range(S4):
        t=y/(S4-1); d.line([(0,y),(S4,y)],fill=tuple(int(a[i]+(b[i]-a[i])*t) for i in range(3))+(255,))
    mask=Image.new('L',(S4,S4),0); ImageDraw.Draw(mask).rounded_rectangle([24,24,S4-24,S4-24],radius=230,fill=255)
    out=Image.new('RGBA',(S4,S4),(0,0,0,0)); out.paste(grad,(0,0),mask)
    g=glyph(name,int(S4*0.56*scale))
    if angle: g=g.rotate(angle,resample=Image.BICUBIC)
    out.alpha_composite(g,((S4-g.width)//2,(S4-g.height)//2))
    return out.resize((S,S),Image.LANCZOS)
for f,(n,c1,c2) in M.items(): tile(n,c1,c2).save(os.path.join(_OUT, f))
# Help.gif: life-buoy that turns and gently pulses (original, made from the Lucide life-buoy shape)
frames=[]
import math
for i in range(24):
    t=i/24
    im=tile('life-buoy','#f59e0b','#b45309',S=320,scale=0.92+0.08*math.sin(2*math.pi*t),angle=-360*t/2)
    bg=Image.new('RGBA',im.size,(255,255,255,0)); bg.alpha_composite(im)
    frames.append(bg.convert('P',palette=Image.ADAPTIVE,colors=255))
frames[0].save(os.path.join(_OUT, 'Help.gif'),save_all=True,append_images=frames[1:],duration=70,loop=0,disposal=2,transparency=0)
print('done')
