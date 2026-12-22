"""Position-commanded LX-16A surrogate; servo dynamics are provisional."""
import math

class InternalServoPID:
    """Estimated internal position loop, not a public torque command."""
    def __init__(self): self.integral=0.
    def update(self, target, position, velocity, dt):
        error=target-position
        candidate=max(-.5,min(.5,self.integral+error*dt))
        raw=10.*error+1.5*candidate-.16*velocity
        if abs(raw)<=1. or raw*error<0: self.integral=candidate
        return max(-1.,min(1.,10.*error+1.5*self.integral-.16*velocity))

class PositionServo:
    """Approximate LX-16A position interface; internal servo dynamics are estimated."""
    def __init__(self, max_speed=math.radians(60)/.19, update_period=.02):
        self.max_speed=max_speed; self.update_period=update_period
        self.target=0.; self.elapsed=0.
    def update(self, requested, dt):
        if not math.isfinite(requested) or not math.isfinite(dt) or dt <= 0:
            raise ValueError('Invalid servo command')
        self.elapsed+=dt
        if self.elapsed>=self.update_period:
            # Mechanical limits and zero are provisional; resolution comes from
            # 0..1000 positions over 240 degrees, with assumed midrange zero.
            requested=max(-math.pi/3,min(math.pi/3,requested))
            quantum=math.radians(240)/1000
            requested=max(-math.pi/3,min(math.pi/3,round(requested/quantum)*quantum))
            delta=max(-self.max_speed*self.elapsed,min(self.max_speed*self.elapsed,requested-self.target))
            self.target+=delta;self.elapsed=0.
        return self.target

class CadArmDriver:
    def __init__(self, vehicle, demo=False):
        from omni.isaac.dynamic_control import _dynamic_control
        self.dc=vehicle.get_dc_interface(); self.articulation=self.dc.get_articulation(vehicle.prim_path)
        self.handle=self.dc.find_articulation_dof(self.articulation,'arm_joint')
        if self.handle==_dynamic_control.INVALID_HANDLE: raise RuntimeError('CAD arm joint unavailable')
        self.servo=PositionServo();self.inner_pid=InternalServoPID();self.demo=demo;self.t=0.;self.samples=0;self.max_error=0.;self.q=0.;self.target=0.;self.minimum=float("inf");self.maximum=-float("inf");self.demo_samples=0;self.demo_max_error=0.;self.demo_error_sq=0.;self.demo_peak_speed=0.;self.demo_saturated_samples=0;self.demo_target_min=float("inf");self.demo_target_max=-float("inf")
    def update(self,dt,altitude):
        if self.demo and altitude>1.0: self.t+=dt; requested=.12*(1-math.cos(2*math.pi*self.t/6))/2
        else: requested=0.; self.t=0.
        self.target=self.servo.update(requested,dt)
        self.q=float(self.dc.get_dof_position(self.handle));v=float(self.dc.get_dof_velocity(self.handle))
        torque=self.inner_pid.update(self.target,self.q,v,dt)
        self.dc.wake_up_articulation(self.articulation);self.dc.set_dof_effort(self.handle,torque)
        self.samples+=1;self.minimum=min(self.minimum,self.q);self.maximum=max(self.maximum,self.q)
        if self.demo and altitude>1.:
            self.demo_samples+=1;self.demo_saturated_samples+=int(abs(torque)>=1.-1e-9);self.demo_max_error=max(self.demo_max_error,abs(self.q-self.target));self.demo_error_sq+=(self.q-self.target)**2;self.demo_peak_speed=max(self.demo_peak_speed,abs(v));self.demo_target_min=min(self.demo_target_min,self.target);self.demo_target_max=max(self.demo_target_max,self.target)
        self.max_error=max(self.max_error,abs(self.q-self.target))
    def summary(self):
        return {'interface':'position','samples':self.samples,'demo':self.demo,'position_rad':self.q,'target_rad':self.target,'max_error_rad':self.max_error,'position_range_rad':[self.minimum,self.maximum] if self.samples else None,'demo_samples':self.demo_samples,'demo_max_error_rad':self.demo_max_error,'demo_saturated_samples':self.demo_saturated_samples,'demo_peak_speed_rad_s':self.demo_peak_speed,'demo_rms_error_rad':math.sqrt(self.demo_error_sq/self.demo_samples) if self.demo_samples else None,'demo_target_range_rad':[self.demo_target_min,self.demo_target_max] if self.demo_samples else None}
