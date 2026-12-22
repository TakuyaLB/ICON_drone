"""Experimental INDI offboard hover controller for local Isaac/PX4 SITL.

This is a test controller, not a hardware flight controller. It uses PX4 NED
odometry, attitude and HIGHRES_IMU body FRD specific force. PX4 retains its
attitude/rate controllers and motor allocation. Usage: /usr/bin/python3
simulation/isaac/indi_mavlink.py --height 3 --duration 15
"""
import argparse
import math
import struct
import time
import numpy as np
from pymavlink import mavutil

G=9.80665
class Indi:
    def __init__(self):
        self.measured=None; self.filtered=None; self.previous=None
    def update(self, desired, measured, dt):
        if self.measured is None or not 0 < dt <= .1:
            self.measured=measured.copy(); self.filtered=desired.copy(); self.previous=desired.copy()
            return desired.copy()
        alpha=dt/(.02+dt)
        self.measured += alpha*(measured-self.measured)
        self.filtered += alpha*(self.previous-self.filtered)
        delta=desired-self.measured
        n=np.linalg.norm(delta)
        if n>5: delta*=5/n
        self.previous=self.filtered+delta
        # Prevent inverted/near-zero collective and excessive tilt.
        self.previous[2]=min(self.previous[2],-.5*G)
        horizontal=np.linalg.norm(self.previous[:2]); limit=-self.previous[2]*math.tan(math.radians(25))
        if horizontal>limit: self.previous[:2]*=limit/horizontal
        return self.previous.copy()

def matrix_from_rpy(roll,pitch,yaw):
    cr,sr=math.cos(roll),math.sin(roll); cp,sp=math.cos(pitch),math.sin(pitch); cy,sy=math.cos(yaw),math.sin(yaw)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])

def quaternion_from_matrix(m):
    # Stable conversion, returns wxyz as required by MAVLink.
    t=np.trace(m)
    if t > 0:
        s=math.sqrt(t+1)*2; return [s/4,(m[2,1]-m[1,2])/s,(m[0,2]-m[2,0])/s,(m[1,0]-m[0,1])/s]
    raise ValueError('Attitude outside supported hover envelope')

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--height',type=float,default=3.0);ap.add_argument('--duration',type=float,default=15.0);ap.add_argument('--position-kp',type=float,default=4.5);ap.add_argument('--velocity-kd',type=float,default=3.8);a=ap.parse_args()
    c=mavutil.mavlink_connection('udpin:127.0.0.1:14540',source_system=251)
    hb=c.wait_heartbeat(timeout=90)
    if not hb or hb.autopilot!=mavutil.mavlink.MAV_AUTOPILOT_PX4: raise RuntimeError('No PX4 SITL heartbeat')
    def command(cmd,*params): c.mav.command_long_send(c.target_system,c.target_component,cmd,0,*params)
    # The onboard MAVLink endpoint is only used for the disposable SITL airframe.
    time.sleep(2)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        c.mav.param_request_read_send(c.target_system,c.target_component,b'SYS_AUTOSTART',-1)
        param=c.recv_match(type='PARAM_VALUE',blocking=True,timeout=1)
        if param and param.param_id=='SYS_AUTOSTART':
            if struct.unpack('<i',struct.pack('<f',param.param_value))[0] != 10016:
                raise RuntimeError('Unexpected airframe; refusing to send commands')
            break
    else: raise RuntimeError('Could not verify SITL airframe')
    for mid in (30,32,105,245): command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,mid,20000,0,0,0,0,0)
    state={}; last_hb=0; prev=time.monotonic(); f=Indi(); start=None; phase='wait'; phase_t=prev; samples=[]
    while time.monotonic()-phase_t<120:
        now=time.monotonic()
        while True:
            m=c.recv_match(blocking=False)
            if m is None: break
            state[m.get_type()]=(m,now)
            if m.get_type()=='STATUSTEXT': print('PX4',m.text,flush=True)
        if now-last_hb>1:
            c.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,mavutil.mavlink.MAV_STATE_ACTIVE); last_hb=now
        if not all(x in state and now-state[x][1]<.5 for x in ('ATTITUDE','LOCAL_POSITION_NED','HIGHRES_IMU')):
            if phase != 'wait': raise RuntimeError('Stale telemetry; stopping setpoints')
            time.sleep(.01);continue
        if phase == 'fly':
            heartbeat = state.get('HEARTBEAT')
            if not heartbeat or now-heartbeat[1] > 3 or not heartbeat[0].base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                raise RuntimeError('PX4 disarmed or heartbeat lost during flight')
        att=state['ATTITUDE'][0];pos=state['LOCAL_POSITION_NED'][0];imu=state['HIGHRES_IMU'][0]
        if start is None: start=np.array([pos.x,pos.y,pos.z]); yaw=att.yaw;phase='warmup';phase_t=now
        elapsed=now-phase_t
        target=start.copy(); target[2]-=a.height if phase=='fly' else 0
        p=np.array([pos.x,pos.y,pos.z]);v=np.array([pos.vx,pos.vy,pos.vz])
        desired=a.position_kp*(target-p)-a.velocity_kd*v+np.array([0,0,-G])
        measured=matrix_from_rpy(att.roll,att.pitch,att.yaw)@np.array([imu.xacc,imu.yacc,imu.zacc])
        dt=now-prev;prev=now
        force=f.update(desired,measured,dt)
        bz=-force/np.linalg.norm(force); heading=np.array([math.cos(yaw),math.sin(yaw),0]); by=np.cross(bz,heading);by/=np.linalg.norm(by);bx=np.cross(by,bz)
        q=quaternion_from_matrix(np.column_stack([bx,by,bz]))
        thrust=float(np.clip(np.linalg.norm(force)*1.27805/38.45384,.05,.85))
        c.mav.set_attitude_target_send(0,c.target_system,c.target_component,7,q,0,0,0,thrust)
        if phase=='warmup' and elapsed>5:
            command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,1,6,0,0,0,0,0)
            command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,1,0,0,0,0,0,0);phase='arm';phase_t=now
        elif phase=='arm' and elapsed>3:
            h=state.get('HEARTBEAT');
            if not h or not h[0].base_mode & 128: raise RuntimeError('PX4 did not arm')
            phase='fly';phase_t=now;f=Indi()
        elif phase=='fly':
            samples.append((float(start[2]-pos.z),float(np.linalg.norm(p[:2]-start[:2])),math.degrees(max(abs(att.roll),abs(att.pitch)))))
            if elapsed>a.duration:
                tail=samples[len(samples)//2:]; print('RESULT altitude_min_max',min(x[0] for x in tail),max(x[0] for x in tail),'max_xy',max(x[1] for x in tail),'max_tilt',max(x[2] for x in tail),flush=True)
                command(mavutil.mavlink.MAV_CMD_NAV_LAND,0,0,0,math.nan,math.nan,math.nan,0)
                deadline=time.monotonic()+25; landed=False; disarmed=False
                while time.monotonic()<deadline:
                    msg=c.recv_match(blocking=True,timeout=.2)
                    if msg and msg.get_type()=='EXTENDED_SYS_STATE': landed=msg.landed_state==mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                    if msg and msg.get_type()=='HEARTBEAT': disarmed=not bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    if landed and disarmed: print('LANDED_AND_DISARMED',flush=True); return
                raise RuntimeError('Landing/disarm not confirmed')
        time.sleep(.02)
    raise RuntimeError('Timed out waiting for simulator telemetry')
if __name__=='__main__': main()
