"""Regenerate the static factory fittings with Python 3, Pillow and Noto Sans CJK SC."""
from pathlib import Path
from math import cos, sin, pi
from collections import defaultdict
from PIL import Image, ImageDraw, ImageFont

root = Path(__file__).resolve().parents[1] / 'models/factory_fittings'
colors = dict(red='c32c25', darkred='751d20', gold='ffc328', black='182632',
              steel='475967', metal='9daeb4', white='e8efea', blue='126391',
              green='078060', glass='87c6db', wood='b68b58', cardboard='c89961',
              stripe='35738b', concrete='63737a', signs='ffffff')
atlas = Image.new('RGB', (2048, 2048))
draw = ImageDraw.Draw(atlas)
labels = {}
vertices, uvs, collisions = [], [], []
faces = defaultdict(list)

# Wall-local coordinates: u points right when facing the wall, d points indoors.
walls = dict(north=(0,42.9,0), south=(0,-42.9,pi),
             west=(-24.95,0,pi/2), east=(19.05,0,-pi/2))


def world(u,d,z):
    x,y,a = walls[wall]
    return x+u*cos(a)+d*sin(a), y+u*sin(a)-d*cos(a), z


def vertex(u,d,z):
    vertices.append('v %.5f %.5f %.5f' % world(u,d,z))
    return len(vertices)


def solid(name,u,d,z,w,b,h):
    x,y,_ = world(u,d,z)
    collisions.append(f"""      <collision name="{wall}_{name}">
        <pose>{x:g} {y:g} {z:g} 0 0 {walls[wall][2]:.9f}</pose>
        <geometry><box><size>{w:g} {b:g} {h:g}</size></box></geometry>
      </collision>""")


def box(mat,u,d,z,w,b,h,hit=None):
    idx = [vertex(u+i*w/2,d+j*b/2,z+k*h/2) for k in (-1,1)
           for i,j in ((-1,1),(1,1),(1,-1),(-1,-1))]
    for f in ((3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)):
        faces[mat].append('f '+' '.join(str(idx[i]) for i in f))
    if hit:
        solid(hit,u,d,z,w,b,h)


def pipe(mat,u,d,z,r,h):
    rings = [[vertex(u+r*cos(i*pi/6),d-r*sin(i*pi/6),z+k*h/2)
              for i in range(12)] for k in (-1,1)]
    low,high = rings
    for i in range(12):
        faces[mat].append(f'f {low[i-1]} {low[i]} {high[i]} {high[i-1]}')
    for ring in (low[::-1],high):
        faces[mat].append('f '+' '.join(map(str,ring)))


def sign(text,bg,u,d,z,w,h):
    key = (text,bg)
    if key not in labels:
        n = len(labels)
        assert n < 64
        x,y = n%4*512,n//4*128
        draw.rectangle((x,y,x+511,y+127),fill='#'+colors[bg])
        font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
                                  min(90,int(455/len(text))),index=2)
        ink = '#172433' if bg=='gold' else 'white'
        draw.text((x+256,y+60),text,font=font,anchor='mm',fill=ink)
        labels[key] = len(uvs)+1
        for i,j in ((3,125),(509,125),(509,3),(3,3)):
            uvs.append(f'vt {(x+i)/2048:.7f} {1-(y+j)/2048:.7f}')
    ids = [vertex(u+i*w/2,d,z+j*h/2) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
    faces['signs'].append('f '+' '.join(f'{v}/{labels[key]+i}' for i,v in enumerate(ids)))


def keep_clear(u,w,b):
    for x in (u-w/2,u+w/2):
        box('gold',x,b/2,.004,.075,b,.006)
    box('gold',u,b,.004,w+.075,.075,.006)


def fire(u,n):
    # Recessed hose reel, call point and twin extinguishers.
    box('darkred',u,.19,1.06,1.1,.38,2.12,f'hydrant_{n}')
    box('red',u,.395,1.06,1.04,.04,2.06)
    box('black',u,.42,1.39,.88,.02,.84)
    for radius in (.105,.17,.235,.30,.365):
        for i in range(24):
            ring = []
            for j,r in ((i,radius-.029),(i,radius+.029),(i+1,radius+.029),(i+1,radius-.029)):
                ring.append(vertex(u-.03+r*cos(j*pi/12),.435,1.39+r*sin(j*pi/12)))
            faces['white'].append('f '+' '.join(map(str,ring)))
    pipe('red',u+.34,.46,1.385,.038,.62)
    box('metal',u+.43,.45,.89,.055,.08,.14)
    sign('消火栓','red',u,.421,1.946,.93,.25)
    sign('灭火器','red',u,.421,.49,.91,.26)
    box('darkred',u,.42,.79,1,.015,.026)
    pipe('red',u-.74,.17,3.25,.078,6.5)
    solid(f'riser_{n}',u-.74,.17,3.25,.156,.156,6.5)
    box('red',u-.74,.46,6.5,.156,.58,.156)
    box('red',u-.59,.17,1.55,.3,.1,.1)
    for z in (.25,1.8,3.6,5.8):
        pipe('steel',u-.74,.17,z,.094,.095)
    box('red',u+.81,.08,1.42,.28,.16,.32,f'alarm_{n}')
    box('white',u+.81,.17,1.42,.17,.025,.15)
    box('red',u+.81,.1,2.7,.22,.2,.22)
    sign(f'消防设施  {n:02d}','red',u,.275,3.35,2.15,.59)
    keep_clear(u,2.35,1.55)


def power(u):
    for i in range(3):
        x = u+(i-1)*.94
        box('steel',x,.33,1.12,.935,.66,2.24,f'power_{i}')
        box('metal',x,.67,1.15,.88,.04,2.06)
        box('black',x,.704,1.72,.46,.03,.26)
        for j,col in enumerate(('green','red','gold')):
            box(col,x+(j-1)*.12,.728,1.72,.065,.035,.065)
        box('steel',x+.34,.725,1.05,.045,.07,.24)
        for j in range(5):
            box('steel',x,.7,.28+.056*j,.52,.015,.022)
        sign('当心触电','gold',x,.706,1.18,.54,.19)
        box('steel',x,.12,3.98,.13,.16,3.48)
    box('steel',u,.13,5.8,3.4,.22,.19)
    sign('低压配电区','gold',u,.23,2.94,2.65,.76)
    keep_clear(u,3.5,1.85)


def ventilation(u,n):
    box('steel',u,.14,8.7,3.55,.28,1.94,f'vent_{n}')
    box('black',u,.29,8.7,3.32,.04,1.75)
    for i in range(9):
        box('metal',u,.345,7.97+i*.18,3.28,.13,.078)
    box('steel',u,.42,8.7,.085,.05,1.78)


def desk(u):
    box('steel',u,.63,.47,4.25,1.05,.94,'receiving')
    box('wood',u,.63,.98,4.35,1.13,.08)
    for i in range(5):
        x = u+(i-2)*.83
        box('blue',x,1.17,.51,.795,.04,.77)
        box('metal',x,1.205,.78,.29,.045,.045)
    box('black',u,.38,1.33,.1,.16,.62)
    box('black',u,.45,1.63,1.04,.12,.63)
    box('blue',u,.518,1.63,.97,.02,.56)
    sign('物资入库登记','blue',u,.534,1.65,.88,.22)
    box('black',u,.97,1.05,.74,.32,.055)
    for x in (u-1.48,u+1.45):
        box('cardboard',x,.61,1.31,.85,.76,.58)
        box('white',x,1,1.32,.29,.01,.15)
        box('wood',x,.61,1.608,.083,.76,.016)
    sign('收发登记处','blue',u,.035,3.45,4.2,1.12)
    solid('monitor',u,.45,1.49,1.04,.16,.94)
    for i,x in enumerate((u-1.48,u+1.45)):
        solid(f'parcel_{i}',x,.61,1.31,.85,.76,.58)


for wall in walls:
    side = wall in ('west','east')
    # Wall skirting and a continuous painted band, interrupted at the loading door.
    spans = [(-11.5,15.1),(13.2,23.5)] if wall=='south' else [(0,85.8)] if side else [(-2.95,44)]
    for x,w in spans:
        box('concrete',x,.012,.26,w,.024,.52)
        box('stripe',x,.012,5.9,w,.024,.55)
        box('gold',x,.013,5.54,w,.026,.06)
    # Carry the red header past the inner faces of the steel columns.
    hub = 0 if side else (-2.95 if wall=='north' else 2.95)
    length = 84.3 if side else 42.5
    box('red',hub,.75,6.5,length,.135,.135,'fire_main')
    for i in range(-6 if side else -3,7 if side else 4):
        box('steel',hub+6.7*i,.39,6.39,.08,.88,.09)
    if side:
        for i,u in enumerate((-31.5,-13.5,4.5,22.5,40)):
            ventilation(u,i)
        for i,u in enumerate((-22.5,13.5,31.5)):
            fire(u,1+i+(3 if wall=='east' else 0))
        for i,u in enumerate((-40,-4.5)):
            sign(('西' if wall=='west' else '东')+f'区  0{i+1}','blue',u,.04,3.55,3.6,1.05)
        for i in range(-4,5):
            u=i*9
            box('gold',u,.57,.84,.44,.045,1.68)
            for j in range(3):
                box('black',u,.6,.38+.49*j,.44,.023,.17)
    elif wall=='north':
        fire(-19,7)
        power(13.8)
        for i,(x,letter) in enumerate(zip((-13.1,-3.37,6.36),'ABC')):
            ventilation(x,i)
            sign(f'{letter}   物资存储区','blue',x,.05,11.85,6.5,1.75)
        sign('保持通道畅通','gold',1.5,.05,3.45,4,1)
    else:
        fire(6.4,8)
        desk(-9.3)
        power(16)
        for i,u in enumerate((-15,10,20)):
            ventilation(u,i)
        sign('出入口  EXIT','green',-1.25,.31,5.91,3.4,.73)
        for i,u in enumerate((-4.47,1.97)):
            pipe('gold',u,.86,.6,.16,1.2)
            solid(f'bollard_{i}',u,.86,.6,.32,.32,1.2)
            for z in (.49,.85):
                pipe('black',u,.86,z,.162,.145)
            box('gold',u,3.7,.005,.11,7.4,.008)

atlas.save(root/'meshes/signs.png')
obj = ['mtllib services.mtl',*vertices,*uvs]
for mat,group in faces.items():
    obj.extend(['usemtl '+mat,*group])
(root/'meshes/services.obj').write_text('\n'.join(obj)+'\n')
with (root/'meshes/services.mtl').open('w') as out:
    for name,rgb in colors.items():
        color = ' '.join(f'{v/255:.4f}' for v in bytes.fromhex(rgb))
        out.write(f'newmtl {name}\nKa {color}\nKd {color}\nKs 0 0 0\n')
        if name=='signs':
            out.write('map_Kd signs.png\n')
(root/'model.sdf').write_text("""<sdf version="1.7">
  <model name="factory_fittings">
    <static>true</static>
    <link name="services">
      <visual name="equipment">
        <geometry><mesh><uri>model://factory_fittings/meshes/services.obj</uri></mesh></geometry>
        <cast_shadows>false</cast_shadows>
      </visual>
""" + '\n'.join(collisions) + """
    </link>
  </model>
</sdf>
""")
