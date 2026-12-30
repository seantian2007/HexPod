"""Independent MuJoCo replay of the firmware's low-height probe trajectory and timing.

Run install() inside a checkout that supplies sim.mj_link, before starting sim.run_lap.
The force-rise proxy is in N. No conversion from servo current to force is assumed.
"""
import math
import os
import threading
import time

import numpy as np


def install():
    from sim import mj_link as mj

    class FirmwareStroke:
        def __init__(self, side, limit, lift, fast, slow_from, reach, threshold):
            self.side = side
            self.leg = {'L':4,'A':4,'P':4,'S':4,'G':3,'F':3,'H':0,'R':5,'B':2}[side]
            self.origin = np.array(mj.ProbeMotion.DEFAULT[self.leg])
            self.limit = np.clip(limit, 10, {'G':135, 'S':130}.get(side,95))
            self.lift = np.clip(lift, 30 if side in ('S','G') else 10, 50)
            self.fast = np.clip(fast, 20, 40)
            self.slow_from = slow_from
            self.reach = np.clip(reach or 0, 0, 70)
            self.bend = np.clip(reach or 75,40,75)
            self.threshold = threshold
            self.ext = self.out = self.z = 0.0
            self.phase = 'lift'
            self.samples = []
            self.first_hit = None
            self.contact = False
            self.reason = 'max_reach'
            self.hit_xyz = [math.nan]*3
            self.hit_ext = 0.0

        def toe(self):
            side = self.side
            x = {'S':20,'A':60,'P':-60}.get(side,0) * self.z/self.lift
            y = self.out
            if side in ('A','P','L'):
                y += self.ext
            elif side == 'G':
                x += min(self.ext,self.bend)
                y += max(0,self.ext-self.bend)
            else:
                x += self.ext if side in ('F','H') else -self.ext
            return self.origin + (x,y,self.z)

        def sense(self, sim):
            force = mj.ProbeMotion._wall_force(self,sim)
            if len(self.samples)<10:
                self.samples.append(force)
                return False
            if force - sum(self.samples)/len(self.samples) <= self.threshold:
                self.first_hit = None
                return False
            if self.first_hit is None:
                self.first_hit = (self.ext,self.toe())
                return False
            self.hit_ext,self.hit_xyz = self.first_hit
            self.contact = True
            self.reason = 'reach' if self.phase=='reach' else 'current'
            return True

        def next(self, sim):
            dt = mj.DT
            if self.phase=='lift':
                self.z = min(self.lift,self.z+50*dt)
                if self.z==self.lift:
                    self.phase = 'reach' if self.side=='S' else 'out'
            elif self.phase in ('reach','out'):
                if self.sense(sim):
                    self.phase = 'back'
                elif self.phase=='reach':
                    self.out = min(self.reach,self.out+40*dt)
                    if self.out==self.reach:
                        self.phase = 'out'
                        self.samples.clear()
                        self.first_hit = None
                else:
                    v = self.fast if self.ext<self.slow_from else 10 if self.side in ('R','B') else 20
                    if self.ext+v*dt>self.limit:
                        self.phase = 'back'
                    else:
                        self.ext += v*dt
            elif self.phase=='back':
                if self.ext>0:
                    self.ext = max(0,self.ext-70*dt)
                elif self.out>0:
                    self.out = max(0,self.out-70*dt)
                else:
                    self.phase='down'
            elif self.phase=='down':
                self.z = max(0,self.z-50*dt)
                if self.z==0:
                    self.phase='idle'
            else:
                return None
            return self.toe()

    def issue(link,side='L',thresh_ma=150,max_mm=95,lift_mm=50,v_fast=20,slow_from=0,reach=None):
        if side=='L' and lift_mm>50:
            raise ValueError('This benchmark covers the formal low-height probes only')
        if getattr(link,'pm',None) is not None:
            link._log('probe refused: probe busy')
            return
        stroke = FirmwareStroke(side,max_mm,lift_mm,v_fast,slow_from,reach,mj.PROBE_FN)
        link.probe_phase = 2
        link._log(f'probe {side}: start, thresh {thresh_ma} mA, max {max_mm:.0f} mm, lift {lift_mm:.0f} mm')
        link.pm = stroke
        def reply():
            while getattr(link,'pm',None) is stroke:
                time.sleep(.002)
            link.probe_phase = 0
            x,y,z = stroke.hit_xyz
            ext = stroke.hit_ext if stroke.contact else stroke.limit
            link._log(f'probe side={side} contact={int(stroke.contact)} ext={ext:.1f} '
                      f'x={x:.1f} y={y:.1f} z={z:.1f} base=600 peak=800 by={stroke.reason}')
        threading.Thread(target=reply,daemon=True).start()

    if not mj.PHYS_PROBE or os.environ.get('SIM_FORCE_READOUT')!='1':
        raise ValueError('Enable physical force-contact probes for this benchmark')
    mj.MjLink.probe = issue
    return FirmwareStroke

