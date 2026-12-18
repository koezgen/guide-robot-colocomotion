"""Photo-derived Spot telescopic handle, v0.2 (metres, kg, radians).
Not measured CAD; parameters below are estimates except rail reference dimensions.
Python 3.11+. Generate: python spot_handle.py
Attach: python spot_handle.py --spot PATH/spot.xml
View: python -m mujoco.viewer --mjcf=handle_generated/handle_extended.xml
No downloads, no real robot connection, no locomotion policy.
"""
from pathlib import Path
import argparse, copy, json, math
import xml.etree.ElementTree as ET

# Nominal estimates, NOT manufacturing dimensions or statistical confidence intervals.
P = dict(crossbar_length=.300, extrusion_side=.020, rail_slot_spacing=.160,
         rail_bolt_spacing=.176, rail_bolt_pitch=.083,
         mount_x=-.100, mount_z=.100, pivot_height=.070, cone_half_angle_deg=30.0,
         tube_outer_diameter=.028, tube_middle_diameter=.024, tube_inner_diameter=.020,
         tube_wall=.0012, stroke_1=.220, stroke_2=.220,
         box_length=.130, box_width=.120, box_height=.090, box_wall=.002,
         grip_length=.140, grip_diameter=.032, antenna_length=.105,
         electronics_mass=.120, box_shell_mass=.110)
SILVER='.65 .68 .70 1'; DARK='.09 .10 .11 1'; YELLOW='1 .78 .015 1'; GRAY='.38 .40 .42 1'
def fmt(v): return ' '.join(f'{x:.8g}' for x in v)
def sub(p,t,**a): return ET.SubElement(p,t,{k:str(v) for k,v in a.items()})
def box(b,name,pos,size,color,mass=0,collision=False):
    return sub(b,'geom',name=name,type='box',pos=fmt(pos),size=fmt(size),rgba=color,
               mass=mass,contype=2 if collision else 0,conaffinity=1 if collision else 0,group=3 if color == '0 0 0 0' else 2)
def cyl(b,name,a,z,r,color,mass=0,collision=False):
    return sub(b,'geom',name=name,type='cylinder',fromto=fmt([*a,*z]),size=r,rgba=color,
               mass=mass,contype=2 if collision else 0,conaffinity=1 if collision else 0,group=3 if color == '0 0 0 0' else 2)
def tube(root,b,name,a,length,od,wall):
    # Hollow visual shell; convex cylinder used only for external contact.
    asset=root.find('asset'); verts=[]; faces=[]; N=40
    for x,r in [(a,od/2),(a+length,od/2),(a,(od-2*wall)/2),(a+length,(od-2*wall)/2)]:
        for i in range(N): verts.append([x,r*math.cos(2*math.pi*i/N),r*math.sin(2*math.pi*i/N)])
    for u,v,reverse in [(0,N,False),(2*N,3*N,True),(0,2*N,True),(N,3*N,False)]:
        for i in range(N):
            j=(i+1)%N; fs=[[u+i,v+i,v+j],[u+i,v+j,u+j]]
            faces.extend([f[::-1] if reverse else f for f in fs])
    sub(asset,'mesh',name=name+'_mesh',vertex=fmt([x for v in verts for x in v]),face=' '.join(str(i) for f in faces for i in f))
    sub(b,'geom',name=name,mesh=name+'_mesh',type='mesh',rgba=SILVER,mass=0,contype=0,conaffinity=0,group=2)
    mass=2700*math.pi*((od/2)**2-(od/2-wall)**2)*length
    cyl(b,name+'_contact',[a,0,0],[a+length,0,0],od/2,'0 0 0 0',mass,True)
    # Contact-cylinder inertia uses the corrected shell mass but a solid-cylinder
    # radial distribution: approximate, not a measured inertia tensor.
def screw(b,name,x,y,z):
    cyl(b,name,[x,y,z],[x,y,z+.003],.0035,SILVER)
    box(b,name+'_slot',[x,y,z+.0031],[.0023,.00045,.0002],DARK)
def clamp(b,name,x,r):
    cyl(b,name,[x-.014,0,0],[x+.014,0,0],r,DARK,.025,True)
    box(b,name+'_lever',[x,0,-r-.012],[.010,.008,.014],YELLOW,.005,True)
    cyl(b,name+'_hinge',[x,-.011,-r],[x,.011,-r],.003,SILVER)

def module(root, parent, state, free_pivot=False):
    q=0 if state=='closed' else 1
    mount=sub(parent,'body',name='handle_mount',pos=fmt([P['mount_x'],0,P['mount_z']]),childclass='handle')
    # 20 mm profile: core and corner ribs; slots are represented geometrically.
    L=P['crossbar_length']/2
    box(mount,'profile_core',[0,0,0],[.004,L,.004],SILVER,.060,True)
    for i,x in enumerate([-.007,.007]):
        for j,z in enumerate([-.007,.007]):
            box(mount,f'profile_corner_{i}_{j}',[x,0,z],[.003,L,.003],SILVER,.020,True)
    for j,y in enumerate([-.080,.080]):
        box(mount,f'rail_mount_foot{j}',[.018,y,-.008],[.028,.012,.004],DARK,.025,True)
        box(mount,f'angle_upright{j}',[.012,y,.012],[.003,.012,.020],SILVER,.015,True)
        screw(mount,f'rail_bolt{j}',.026,y,-.003)
    box(mount,'hinge_base_plate',[0,0,.018],[.027,.027,.004],DARK,.080,True)
    for x in [-.019,.019]:
        for y in [-.019,.019]: screw(mount,f'base_bolt_{x}_{y}',x,y,.023)
    # Fixed socket axis is vertical; the moving ball stud carries a right-angle adapter.
    cyl(mount,'socket_pedestal',[0,0,.022],[0,0,.050],.020,DARK,.060,True)
    # Open annular cup (ring segments leave the chrome ball visible).
    for i in range(24):
        ang=2*math.pi*i/24
        g=box(mount,f'socket_ring_{i}',[.019*math.cos(ang),.019*math.sin(ang),.057],
              [.003,.003,.010],DARK,.0025,True)
        g.set('euler',fmt([0,0,ang]))
    socket=sub(mount,'body',name='handle_socket',pos=fmt([0,0,P['pivot_height']]),quat='0 0 0 1')
    pitch=sub(socket,'body',name='handle_pivot')
    sub(pitch,'joint',name='handle_ball_joint',type='ball',limited='false',damping='.04')
    sub(pitch,'geom',name='chrome_ball',type='sphere',size='.017',rgba='.88 .90 .93 1',
        mass='.060',contype='0',conaffinity='0',group='2')
    cyl(pitch,'ball_stud',[0,0,.010],[0,0,.037],.007,SILVER,.025,True)
    # L connector: horizontal leg on the stud, vertical leg joined to shaft ferrule.
    box(pitch,'L_horizontal_leg',[.020,0,.037],[.026,.013,.004],SILVER,.025,True)
    box(pitch,'L_vertical_leg',[.042,0,.018],[.004,.013,.023],SILVER,.025,True)
    screw(pitch,'stud_locknut',0,0,.041)
    cyl(pitch,'shaft_bolt',[.032,0,0],[.054,0,0],.006,SILVER,.012)
    cyl(pitch,'metal_ferrule_socket',[.042,0,0],[.055,0,0],.019,SILVER,.035,True)
    # A virtual chord limits stud tilt in any azimuth, independently of axial spin.
    arm=.050
    sub(socket,'site',name='cone_fixed',pos=fmt([0,0,arm]),size='.001',rgba='0 0 0 0')
    sub(pitch,'site',name='cone_moving',pos=fmt([0,0,arm]),size='.001',rgba='0 0 0 0')
    tendons=root.find('tendon')
    if tendons is None: tendons=sub(root,'tendon')
    limit=2*arm*math.sin(math.radians(P['cone_half_angle_deg'])/2)
    t=sub(tendons,'spatial',name='ball_tilt_cone',limited='true',range=fmt([0,limit]),
          width='.0001',rgba='0 0 0 0',solreflimit='.005 1')
    sub(t,'site',site='cone_fixed'); sub(t,'site',site='cone_moving')
    cyl(pitch,'taped_coupling',[.045,0,0],[.073,0,0],.017,DARK,.015,True)
    cyl(pitch,'metal_ferrule',[.073,0,0],[.110,0,0],.018,SILVER,.045,True)
    tube(root,pitch,'outer_tube',.100,.170,P['tube_outer_diameter'],P['tube_wall'])
    clamp(pitch,'outer_lock',.270,.019)
    mid=sub(pitch,'body',name='middle_stage',pos=fmt([q*P['stroke_1'],0,0]))
    sub(mid,'joint',name='extension_1',type='slide',axis='1 0 0',ref=q*P['stroke_1'],range=fmt([0,P['stroke_1']]),damping='2')
    tube(root,mid,'middle_tube',.050,.250,P['tube_middle_diameter'],P['tube_wall'])
    clamp(mid,'middle_lock',.300,.017)
    inner=sub(mid,'body',name='inner_stage',pos=fmt([q*P['stroke_2'],0,0]))
    sub(inner,'joint',name='extension_2',type='slide',axis='1 0 0',ref=q*P['stroke_2'],range=fmt([0,P['stroke_2']]),damping='2')
    tube(root,inner,'inner_tube',.050,.280,P['tube_inner_diameter'],P['tube_wall'])
    cyl(inner,'printed_adapter',[.320,0,0],[.355,0,0],.018,GRAY,.025,True)
    # Actual six-wall enclosure rather than a solid high-density block.
    bx=.355+P['box_length']/2; hx=P['box_length']/2; hy=P['box_width']/2; hz=P['box_height']/2; w=P['box_wall']
    for axis,half in enumerate([hx,hy,hz]):
        for side in [-1,1]:
            pos=[bx,0,0]; pos[axis]+=side*(half-w/2)
            size=[hx,hy,hz]; size[axis]=w/2
            box(inner,f'box_wall_{axis}_{side}',pos,size,GRAY,P['box_shell_mass']/6,True)
    box(inner,'electronics_lumped_mass',[bx,0,0],[.025,.025,.010],'0 0 0 0',P['electronics_mass'],True)
    for x in [bx-hx+.008,bx+hx-.008]:
        for y in [-hy+.008,hy-.008]: screw(inner,f'lid_screw_{x}_{y}',x,y,hz)
    grip_start=bx+hx
    cyl(inner,'grip_core',[grip_start,0,0],[grip_start+P['grip_length'],0,0],.011,DARK,.025,True)
    cyl(inner,'yellow_grip',[grip_start,0,0],[grip_start+P['grip_length'],0,0],P['grip_diameter']/2,YELLOW,.020,True)
    sub(inner,'geom',name='grip_end',type='ellipsoid',pos=fmt([grip_start+P['grip_length'],0,0]),size='.008 .016 .016',rgba=YELLOW,mass='.003',contype='2',conaffinity='1')
    ax=bx-.020; ay=-hy+.012
    cyl(inner,'antenna_base',[ax,ay,hz],[ax,ay,hz+.010],.006,DARK,.004,True)
    cyl(inner,'antenna',[ax,ay,hz+.010],[ax,ay,hz+.010+P['antenna_length']],.0035,DARK,.008,True)
    sub(inner,'site',name='handle_imu',pos=fmt([bx,0,0]),size='.005',rgba='0 1 1 1')
    sub(inner,'site',name='hand_grasp',pos=fmt([grip_start+P['grip_length']/2,0,0]),size='.005',rgba='0 1 0 1')
    eq=root.find('equality')
    if eq is None: eq=sub(root,'equality')
    # Equality is expressed relative to joint reference position.
    locks=[('extension_1',0),('extension_2',0)]
    if not free_pivot:
        sub(eq,'weld',name='preview_pivot_lock',body1='handle_socket',body2='handle_pivot',solref='.002 1')
    for joint,value in locks:
        sub(eq,'joint',name=joint+'_lock',joint1=joint,polycoef=fmt([value,0,0,0,0]),solref='.002 1')
    sensors=root.find('sensor')
    if sensors is None: sensors=sub(root,'sensor')
    sub(sensors,'accelerometer',name='handle_accel',site='handle_imu')
    sub(sensors,'gyro',name='handle_gyro',site='handle_imu')
    return [1,0,0,0,q*P['stroke_1'],q*P['stroke_2']]

def build(state,spot=None,free_pivot=False):
    if spot:
        root=ET.parse(spot).getroot()
        comp=root.find('compiler'); meshdir=comp.get('meshdir','.')
        comp.set('meshdir',str((spot.parent/meshdir).resolve()))
        comp.set('texturedir',str((spot.parent/comp.get('texturedir','.')).resolve()))
        parent=root.find(".//body[@name='body']")
        if parent is None: raise ValueError('Expected MuJoCo Menagerie Spot body named body')
        wrap=root.find(".//material[@name='wrap']")
        if wrap is not None: wrap.set('rgba','.015 .28 .75 1')
    else:
        root=ET.Element('mujoco',model='Spot custom handle - inferred geometry')
        sub(root,'compiler',angle='radian')
        sub(root,'option',timestep='.002',integrator='implicitfast')
        sub(root,'asset'); sub(root,'default')
        wb=sub(root,'worldbody')
        parent=sub(wb,'body',name='fixture',pos='0 0 .50')
        box(parent,'fixture_reference',[0,0,.09],[.07,.105,.025],'.13 .19 .25 1')
    default=root.find('default')
    if default is None: default=sub(root,'default')
    hd=sub(default,'default',**{'class':'handle'})
    sub(hd,'joint',armature='.0001')
    extra=module(root,parent,state,free_pivot)
    keys=root.find('keyframe')
    if keys is None: keys=sub(root,'keyframe'); sub(keys,'key',name=state,qpos=fmt(extra))
    else:
        for k in keys:
            k.set('qpos',k.get('qpos','')+' '+fmt(extra))
            # Optional old qvel arrays would need five appended velocities.
            if k.get('qvel'): k.set('qvel',k.get('qvel')+' 0 0 0 0 0')
    wb=root.find('worldbody')
    sub(wb,'light',pos='0 -2 3',dir='0 1 -1',diffuse='.8 .8 .8')
    sub(wb,'light',pos='-2 2 3',dir='1 -1 -1',diffuse='.5 .5 .5')
    sub(wb,'geom',name='handle_floor',type='plane',size='3 3 .01',rgba='.88 .90 .92 1')
    visual=root.find('visual')
    if visual is None: visual=sub(root,'visual')
    sub(visual,'headlight',ambient='.35 .35 .35',diffuse='.6 .6 .6')
    ET.indent(root)
    return root

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--spot',type=Path,help='Existing Menagerie spot.xml; do not use spot_arm.xml')
    p.add_argument('--out',type=Path,default=Path('handle_generated'))
    p.add_argument('--unlock-pivot',action='store_true',help='Unlock ball joint; stud tilt limited by adjustable cone, axial spin free')
    args=p.parse_args(); args.out.mkdir(parents=True,exist_ok=True)
    for state in ['closed','extended']:
        root=build(state,args.spot,args.unlock_pivot)
        dest=args.out/(( 'spot_handle_' if args.spot else 'handle_')+state+'.xml')
        ET.ElementTree(root).write(dest,encoding='utf-8',xml_declaration=True)
        # Compile and initialize keyframe when MuJoCo is available.
        try: import mujoco
        except ImportError: print('Generated (not compiled):',dest); continue
        model=mujoco.MjModel.from_xml_path(str(dest)); data=mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model,data,0); mujoco.mj_forward(model,data)
        print('Compiled:',dest,'DOFs:',model.nv)
    (args.out/'parameters_estimated.json').write_text(json.dumps(P,indent=2))
    print('Standalone presets open in their correct configuration; robot scenes: load home keyframe 0.')
    print('All custom dimensions and masses are estimates; no factory locomotion controller included.')

if __name__=='__main__': main()
