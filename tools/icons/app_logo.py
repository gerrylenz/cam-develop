#!/usr/bin/env python3
"""App logo of cam-develop: an end mill clearing a pocket in an isometric
block, its toolpath glowing in the app's accent colour.

Writes assets/icons/app_logo.svg:

    python3 -B tools/icons/app_logo.py

Flat colours only (no gradients or filters), so every SVG renderer shows it
alike. The AppImage icon assets/icons/app_logo.png is rendered from it with
the program's own renderer (resvg):

    cargo test --release make_app_logo_png -- --ignored
"""
import math
import os

S = 256
cx,cy=128,146
k=0.866
def iso(x,y,z): return (cx + (x-y)*k, cy + (x+y)*0.5 - z)
def poly(pts): return "M"+" L".join(f"{p[0]:.1f} {p[1]:.1f}" for p in pts)+"Z"
A=54; H=30
top=[iso(-A,-A,0),iso(A,-A,0),iso(A,A,0),iso(-A,A,0)]
left=[iso(-A,A,0),iso(A,A,0),iso(A,A,-H),iso(-A,A,-H)]
right=[iso(A,-A,0),iso(A,A,0),iso(A,A,-H),iso(A,-A,-H)]
def rrect(a,z,r=10,n=8):
    pts=[]
    for (ux,uy,a0) in [(a-r,a-r,0),(-(a-r),a-r,90),(-(a-r),-(a-r),180),(a-r,-(a-r),270)]:
        for i in range(n+1):
            t=math.radians(a0+90*i/n); pts.append(iso(ux+r*math.cos(t),uy+r*math.sin(t),z))
    return pts
P=34; D=12
rim=rrect(P,0,r=9); floor=rrect(P,-D,r=9)
# visible inner walls: back-left and back-right walls are seen (front walls hidden by rim)
loops=[]
for a in (27,19,11):
    loops+=rrect(a,-D,r=max(3,a*0.32),n=6)
end=iso(4,-4,-D)
tp="M"+" L".join(f"{p[0]:.1f} {p[1]:.1f}" for p in loops)+f" L{end[0]:.1f} {end[1]:.1f}"
tx,ty=end
R=14
out=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {S} {S}"><title>cam-develop</title>']
out.append('<rect x="8" y="8" width="240" height="240" rx="54" fill="#232832"/>')
out.append('<rect x="10" y="10" width="236" height="236" rx="52" fill="none" stroke="#e8a33d" stroke-width="4"/>')
st='stroke="#0f1114" stroke-width="3" stroke-linejoin="round"'
out.append(f'<path d="{poly(left)}" fill="#6d81a2" {st}/>')
out.append(f'<path d="{poly(right)}" fill="#4d5f7d" {st}/>')
out.append(f'<path d="{poly(top)}" fill="#a4b7d4" {st}/>')
out.append(f'<path d="{poly(rim)}" fill="#355d8c" {st}/>')
out.append(f'<path d="{poly(floor)}" fill="#2a78c0"/>')
# toolpath: glow (wide, translucent) + core
out.append(f'<path d="{tp}" fill="none" stroke="#e8a33d" opacity="0.4" stroke-width="10" stroke-linejoin="round" stroke-linecap="round"/>')
out.append(f'<path d="{tp}" fill="none" stroke="#ffc46b" stroke-width="3.5" stroke-linejoin="round" stroke-linecap="round"/>')
# end mill: flat steel bands
top_y=26
body=ty-5
out.append(f'<rect x="{tx-R:.1f}" y="{top_y}" width="{2*R}" height="{body-top_y:.1f}" fill="#c9d1db" {st}/>')
out.append(f'<rect x="{tx-R+3:.1f}" y="{top_y+2}" width="7" height="{body-top_y-4:.1f}" fill="#f2f5f8"/>')
out.append(f'<rect x="{tx+R-8:.1f}" y="{top_y+2}" width="6" height="{body-top_y-4:.1f}" fill="#8e98a5"/>')
# flutes on the lower 55 px
for i in range(5):
    y0=body-6-i*11
    out.append(f'<path d="M{tx-R+1.5:.1f},{y0:.1f} L{tx+R-1.5:.1f},{y0-10:.1f}" stroke="#4a525d" stroke-width="3.5" stroke-linecap="round"/>')
out.append(f'<path d="M{tx-R:.1f},{body-62:.1f} L{tx+R:.1f},{body-62:.1f}" stroke="#0f1114" stroke-width="2.5"/>')
out.append(f'<path d="M{tx-R:.1f},{body:.1f} L{tx-R:.1f},{body-1:.1f} Q{tx:.1f},{ty+6:.1f} {tx+R:.1f},{body-1:.1f} L{tx+R:.1f},{body:.1f}" fill="#c9d1db" {st}/>')
# chips
for (dx,dy,r) in [(-24,-2,3),(-33,-13,2.2),(22,0,2.6),(31,-11,2),(-14,9,1.8),(12,10,1.6)]:
    out.append(f'<circle cx="{tx+dx:.1f}" cy="{ty+dy:.1f}" r="{r}" fill="#ffc46b"/>')
out.append('</svg>')
out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "assets", "icons", "app_logo.svg")
with open(out_path, "w") as f:
    f.write("\n".join(out) + "\n")
