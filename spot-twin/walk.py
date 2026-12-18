"""Height-adjustable guide-dog walking animation in MuJoCo."""
import argparse
import math
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
SKIN = ".74 .48 .32 1"
SHIRT = ".09 .45 .54 1"
JEANS = ".12 .18 .27 1"


def vec(values):
    return " ".join(f"{v:.9g}" for v in values)


def body(parent, name, pos):
    return ET.SubElement(parent, "body", name=name, pos=vec(pos), gravcomp="1")


def limb(parent, end, radius, color, start=(0, 0, 0)):
    ET.SubElement(parent, "geom", type="capsule", fromto=vec([*start, *end]),
                  size=str(radius), rgba=color, contype="0", conaffinity="0")


def oval(parent, pos, size, color):
    ET.SubElement(parent, "geom", type="ellipsoid", pos=vec(pos), size=vec(size),
                  rgba=color, contype="0", conaffinity="0")


def hinge(parent, name, axis="0 1 0", damping="1"):
    ET.SubElement(parent, "joint", name=name, axis=axis, damping=damping, armature=".02")


def make_scene(height):
    tree = ET.parse(ROOT / "spot_handle.xml")
    root = tree.getroot()
    eq = root.find("equality")
    eq.remove(eq.find("weld[@name='preview_pivot_lock']"))
    # Extend both stages in the reference geometry, keeping the original travel limits.
    for k, stage in enumerate(("middle_stage", "inner_stage"), 1):
        root.find(f".//body[@name='{stage}']").set("pos", ".22 0 0")
        root.find(f".//joint[@name='extension_{k}']").set("ref", ".22")
    # The preview uses assisted forward propulsion for Spot. Low tangential
    # friction allows its feet to follow the visual gait under that controller.
    floor = root.find(".//geom[@name='handle_floor']")
    floor.attrib.update(priority="2", friction=".09 .003 .0001")
    compiler = root.find("compiler")
    compiler.set("meshdir", str(ROOT / "assets"))
    key = root.find("keyframe/key")
    home = np.fromstring(key.get("qpos"), sep=" ")
    pitch = math.radians(-23)
    home[-6:] = [math.cos(pitch/2), 0, math.sin(pitch/2), 0, .22, .22]
    root.remove(root.find("keyframe"))
    base = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    initial = mj.MjData(base)
    initial.qpos[:] = home
    mj.mj_forward(base, initial)
    grip = initial.site("hand_grasp").xpos.copy()
    h = height
    # Place the shoulder within anatomical reach. Solve the elbow triangle in the sagittal plane.
    upper, lower = .186*h, .19*h
    dz = grip[2] - .82*h
    reach = .94*(upper+lower)
    if abs(dz) >= reach:
        raise ValueError("The grip is outside arm reach at this height.")
    dx = min(.22*h, math.sqrt(reach**2 - dz**2))
    rootpos = [grip[0]-dx, grip[1]-.115*h, .53*h]
    person = body(root.find("worldbody"), "walker", rootpos)
    for name, axis in (("walker_x","1 0 0"), ("walker_y","0 1 0")):
        ET.SubElement(person,"joint",name=name,type="slide",axis=axis,damping="3")
    hinge(person,"walker_yaw","0 0 1","4")
    oval(person,[0,0,.135*h],[.075*h,.114*h,.183*h],SHIRT)
    oval(person,[0,0,.405*h],[.055*h,.05*h,.065*h],SKIN)
    limb(person,[0,0,.36*h],.038*h,SKIN,[0,0,.29*h])
    for side, sign in (("left",1), ("right",-1)):
        thigh = body(person,side+"_thigh",[0,sign*.055*h,0])
        hinge(thigh,side+"_hip")
        limb(thigh,[0,0,-.255*h],.046*h,JEANS)
        shin = body(thigh,side+"_shin",[0,0,-.255*h])
        hinge(shin,side+"_knee")
        limb(shin,[0,0,-.255*h],.032*h,JEANS)
        foot = body(shin,side+"_foot",[0,0,-.255*h])
        hinge(foot,side+"_ankle")
        oval(foot,[.035*h,0,0],[.077*h,.032*h,.03*h],".13 .14 .15 1")
    shoulder = body(person,"left_upper_arm",[0,.115*h,.29*h])
    ET.SubElement(shoulder,"joint",name="left_shoulder",type="ball",damping="1.6")
    target = np.array([dx,0,dz])
    distance = np.linalg.norm(target)
    unit = target/distance
    along = (upper**2-lower**2+distance**2)/(2*distance)
    elbow = along*unit + math.sqrt(max(0,upper**2-along**2))*np.array([unit[2],0,-unit[0]])
    limb(shoulder,elbow,.028*h,SHIRT)
    forearm = body(shoulder,"left_forearm",elbow)
    hinge(forearm,"left_elbow")
    wrist = target-elbow
    limb(forearm,wrist,.022*h,SKIN)
    hand = body(forearm,"left_hand",wrist)
    ET.SubElement(hand,"joint",name="left_wrist",type="ball",damping=".12")
    oval(hand,[0,-.019,.012],[.043,.017,.019],SKIN)
    for x in (-.025,-.008,.009,.026):
        limb(hand,[x,.013,.014],.008,SKIN,[x,-.017,.024])
        limb(hand,[x,.018,-.009],.008,SKIN,[x,.013,.014])
    ET.SubElement(hand,"site",name="left_grasp",size=".003")
    ET.SubElement(eq,"connect",name="left_hand_grip",site1="left_grasp",site2="hand_grasp",
                  solref=".006 1")
    arm = body(person,"right_arm",[0,-.115*h,.29*h])
    hinge(arm,"right_shoulder")
    limb(arm,[0,0,-upper],.028*h,SHIRT)
    limb(arm,[.052*h,0,-upper-lower*.89],.022*h,SKIN,[0,0,-upper])
    model = mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
    data = mj.MjData(model)
    data.qpos[:len(home)] = home
    data.ctrl[:] = home[7:19]
    mj.mj_forward(model,data)
    return model,data


class Walk:
    def __init__(self,height):
        self.m,self.d = make_scene(height)
        self.stand = self.d.ctrl.copy()
        self.human_phase = self.spot_phase = 0.
        self.height = height
        self.path = 0.
        self.pace = 0.
        self.grip_velocity = np.zeros(6)
        self.feedback = 0.
        self.previous_angles = {}

    def leg_targets(self, phase, amplitude):
        # During stance the ankle moves back by the distance the pelvis travels.
        stance = .60
        stride = .40*self.height
        if phase < stance:
            x = stride*(stance/2-phase)
            lift = 0.
        else:
            u = (phase-stance)/(1-stance)
            blend = u*u*(3-2*u)
            x = stride*(-stance/2 + blend - (1-stance)*u)
            lift = .036*self.height*math.sin(math.pi*u)**2
        x *= amplitude
        down = .50*self.height-amplitude*lift
        length = .255*self.height
        knee = 2*math.acos(min(1., math.hypot(x,down)/(2*length)))
        hip = -math.atan2(x,down)-knee/2
        return {"hip":hip, "knee":knee, "ankle":-hip-knee}

    def step(self, speed):
        m,d = self.m,self.d
        dt = m.opt.timestep
        self.pace += np.clip(speed-self.pace,-.18*dt,.18*dt)
        self.path += self.pace*dt
        # Separate drives follow the same nominal path from their own start points.
        walker = d.joint("walker_x")
        walker.qfrc_applied[:] = np.clip(220*(self.path-walker.qpos)
                                         +180*(self.pace-walker.qvel),-90,90)
        d.qfrc_applied[0] = np.clip(450*(self.path-d.qpos[0])
                                   +350*(self.pace-d.qvel[0]),-160,160)
        # Keep the supported pelvis facing the walking direction.
        for name,kp,kd in (("walker_yaw",120,22),("walker_y",160,45)):
            j = d.joint(name)
            j.qfrc_applied[:] = -kp*j.qpos-kd*j.qvel
        self.human_phase = float(walker.qpos[0])/(.40*self.height)
        self.spot_phase += dt*d.qvel[0]*2*math.pi/.40
        amp = min(1., self.pace/.18)
        for side,offset in (("left",0.),("right",.5)):
            angles = self.leg_targets((self.human_phase+.30+offset)%1.,amp)
            for joint,angle in angles.items():
                name = side+"_"+joint
                j = d.joint(name)
                rate = (angle-self.previous_angles.get(name,angle))/dt
                self.previous_angles[name] = angle
                j.qfrc_applied[:] = 380*(angle-j.qpos)+17*(rate-j.qvel)
        j = d.joint("right_shoulder")
        swing = -.18*amp*math.cos(2*math.pi*(self.human_phase+.30))
        j.qfrc_applied[:] = 38*(swing-j.qpos)-4*j.qvel
        for i,sign in enumerate((1,-1,-1,1)):
            phase = self.spot_phase + (0 if sign==1 else math.pi)
            scale = min(1,abs(d.qvel[0])/.25)
            d.ctrl[3*i+1] = self.stand[3*i+1]+scale*.16*math.sin(phase)
            d.ctrl[3*i+2] = self.stand[3*i+2]-scale*.18*max(0,math.cos(phase))
        mj.mj_step(m,d)
        mj.mj_forward(m,d)
        mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,m.site("hand_grasp").id,
                             self.grip_velocity,0)
        self.feedback = float(self.grip_velocity[5])  # world-frame linear vz (m/s)



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--height",type=float,default=1.75,help="standing height in metres")
    parser.add_argument("--speed",type=float,default=.40,help="shared forward pace in m/s (0 to 0.8)")
    parser.add_argument("--headless",action="store_true")
    parser.add_argument("--seconds",type=float,default=10,help="headless simulation duration")
    args = parser.parse_args()
    if not 1.45 <= args.height <= 2.05:
        parser.error("Choose a standing height from 1.45 to 2.05 m.")
    if not 0 <= args.speed <= .8 or args.seconds <= 0:
        parser.error("Use a speed from 0 to 0.8 m/s and a positive duration.")
    sim = Walk(args.height)
    if args.headless:
        error = 0
        d = sim.d
        for _ in range(round(args.seconds/sim.m.opt.timestep)):
            sim.step(args.speed)
            d = sim.d
            error = max(error,np.linalg.norm(d.site("left_grasp").xpos-d.site("hand_grasp").xpos))
        print(f"Spot x={d.qpos[0]:.3f} m, walker travel={d.joint('walker_x').qpos[0]:.3f} m, peak grip error={1000*error:.2f} mm, grip vz={sim.feedback:.4f} m/s")
        return
    from mujoco import viewer
    with viewer.launch_passive(sim.m,sim.d) as view:
        view.cam.distance,view.cam.azimuth,view.cam.elevation = 3.7,118,-13
        while view.is_running():
            start=time.monotonic()
            for _ in range(8):
                sim.step(args.speed)
            view.cam.lookat[:] = (sim.d.qpos[0]-.55,0,.8)
            view.sync()
            time.sleep(max(0,8*sim.m.opt.timestep-(time.monotonic()-start)))


if __name__ == "__main__":
    main()
