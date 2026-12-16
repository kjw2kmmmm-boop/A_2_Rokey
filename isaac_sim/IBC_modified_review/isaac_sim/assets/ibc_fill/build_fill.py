#!/usr/bin/env python3
"""Generate ASCII USD fill animation without external dependencies; never overwrite review scene."""
from pathlib import Path
import ast, re, math
from bisect import bisect_right
FPS=30; DURATION=90; HOLD=2; RATE=500; TARGET=900; NOMINAL=1000
BOTTOM_OFFSET=.15; SOURCE=1.252; INLET=1.267; BORE_RADIUS=.020
HERE=Path(__file__).resolve().parent

def v(p): return '('+', '.join(f'{x:.7g}' for x in p)+')'
def points(p): return '['+', '.join(v(x) for x in p)+']'
def seq(p): return '['+', '.join(map(str,p))+']'
def bottle_rings():
    txt=(HERE/'../solvent_facility/assets/ibc/assets/ibc_tank.usda').read_text()
    m=re.search(r'def Mesh "InnerBottle".*?point3f\[\] points = (\[.*?\])',txt,re.S)
    p=ast.literal_eval(m.group(1)); rings={}
    for x,y,z in p[:324]: rings.setdefault(z,[]).append((x*.98,y*.98))
    assert len(rings)==9 and all(len(r)==36 for r in rings.values())
    zs=sorted(rings); return zs,[rings[z] for z in zs]
ZS,RINGS=bottle_rings()

def ring(z):
    j=min(len(ZS)-2,max(0,bisect_right(ZS,z)-1)); f=(z-ZS[j])/(ZS[j+1]-ZS[j]); f=max(0,min(1,f))
    return [(a+(c-a)*f,b+(d-b)*f) for (a,b),(c,d) in zip(RINGS[j],RINGS[j+1])]
def area(r):return abs(sum(a*d-b*c for (a,b),(c,d) in zip(r,r[1:]+r[:1])))/2
# integrate cross sections using Simpson rule, then invert normalized volume.
MIN_Z=.008; MAX_Z=.897; N=1200
ZGRID=[MIN_Z+(MAX_Z-MIN_Z)*i/N for i in range(N+1)]; VOLS=[0.]
for a,b in zip(ZGRID,ZGRID[1:]): VOLS.append(VOLS[-1]+(b-a)*(area(ring(a))+4*area(ring((a+b)/2))+area(ring(b)))/6)
def height(t):
    vol=VOLS[-1]*min(max(t,0)*10,TARGET)/NOMINAL
    j=min(N-1,max(0,bisect_right(VOLS,vol)-1)); q=(vol-VOLS[j])/(VOLS[j+1]-VOLS[j]); return ZGRID[j]+q*(ZGRID[j+1]-ZGRID[j])
def liquid_points(z):
    # sample fixed topology up the actual bottle section; keep bottom above shell
    return [(x,y,BOTTOM_OFFSET+h) for k in range(17) for h in [MIN_Z+(max(z,MIN_Z+.0001)-MIN_Z)*k/16] for x,y in ring(h)]
def make_fill():
    path=HERE/'IBC_Fill_900L_90s.usda'; n=36; layers=17
    faces=[list(reversed(range(n))),list(range((layers-1)*n,layers*n))]
    for j in range(layers-1):
        for k in range(n):
            a=j*n+k;b=j*n+(k+1)%n;faces.append([a,b,b+n,a+n])
    with path.open('w') as f:
        def w(s):f.write(s+'\n')
        w('''#usda 1.0
(
    defaultPrim = "Fill"
    startTimeCode = 0
    endTimeCode = 2760
    framesPerSecond = 30
    timeCodesPerSecond = 30
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "Fill"
{
    custom double fill:nominalCapacityLiters = 1000
    custom double fill:targetLiters = 900
    custom double fill:flowLitersPerSecond = 10
    custom double fill:emptyMassKg = 60
    custom double fill:fluidDensityKgPerLiter = 1.08
    custom double fill:durationSeconds = 90
    custom int fill:visualParticlesPerSecond = 500
    custom double fill:volumeLiters = 0
    double fill:volumeLiters.timeSamples = { 0: 0, 2700: 900, 2760: 900 }
    custom bool fill:complete = false
    bool fill:complete.timeSamples = { 0: false, 2700: true, 2760: true }
    custom double fill:visualInternalVolumeLiters = '''+f'{VOLS[-1]*1000:.3f}'+'''
    def Xform "Emitter"
    {
        double3 xformOp:translate = (0, 0, 1.252)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Material "LiquidMaterial"
    {
        token outputs:surface.connect = </Fill/LiquidMaterial/Surface.outputs:surface>
        def Shader "Surface"
        {
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor = (0.016, 0.095, 0.047)
            float inputs:roughness = 0.22
            token outputs:surface
        }
    }
    def Mesh "Liquid" (prepend apiSchemas = ["MaterialBindingAPI"])
    {
        rel material:binding = </Fill/LiquidMaterial>
        uniform token subdivisionScheme = "none"
        token visibility.timeSamples = { 0: "invisible", 1: "inherited" }
        int[] faceVertexCounts = '''+seq([len(x) for x in faces])+'''
        int[] faceVertexIndices = '''+seq([a for x in faces for a in x])+'''
        point3f[] points.timeSamples = {''')
        frames=list(range(0,2701,15))+[2760]
        for frame in frames:w(f'            {frame}: {points(liquid_points(height(frame/FPS)))},')
        w('        }\n        float3[] extent.timeSamples = {')
        for frame in frames:
            p=liquid_points(height(frame/FPS)); w(f'            {frame}: {points([(min(a[k] for a in p) for k in range(3)),(max(a[k] for a in p) for k in range(3))])},')
        w('        }\n    }')
        # Operation mode displays stream within upper neck; Inspection shows both sets.
        for name,above in [('JetAboveInlet',True),('JetInsideTank',False)]:
            w(f'    def Points "{name}" (prepend apiSchemas = ["MaterialBindingAPI"])\n    {{\n        rel material:binding = </Fill/LiquidMaterial>\n        float[] widths = [0.006]\n        uniform token widthsInterpolation = "constant"\n        color3f[] primvars:displayColor = [(0.055, 0.23, 0.11)]\n        point3f[] points.timeSamples = {{')
            for frame in range(2761):
                t=frame/FPS; surface=height(t)+BOTTOM_OFFSET; pp=[]
                if frame<2700:
                    first=max(0,math.ceil((t-.65)*RATE));last=min(int(t*RATE+1e-8),DURATION*RATE-1)
                    for birth in range(first,last+1):
                        age=t-birth/RATE; z=SOURCE-.55*age-4.905*age**2
                        if age< -1e-9 or z-.003<=surface:continue
                        # top pipe interior; split at lower end of OutletNeck
                        if (z>=1.237)!=above:continue
                        angle=birth*2.39996323; r=.013*math.sqrt(((birth*17)%97)/96)
                        pp.append((r*math.cos(angle),r*math.sin(angle),z))
                w(f'            {frame}: {points(pp)},')
            w('        }\n    }')
        w('}')
    print(path, f'visual capacity {VOLS[-1]*1000:.2f} L; 900 nominal L surface {height(90)+BOTTOM_OFFSET:.4f} m')
if __name__=='__main__':make_fill()
