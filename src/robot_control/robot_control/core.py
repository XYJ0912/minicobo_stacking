"""Team C decision logic. Pure Python. All lengths in m and angles in rad.
No ROS imports, driver handles, commands or I/O. Only MOCK geometry here.
"""
import math
import threading
from dataclasses import dataclass

ORDER = ('QR', 'ARM', 'CHIP', 'LOGO')
PHASES = ('CHECK', 'APPROACH', 'SUCTION', 'TRANSFER', 'PLACE', 'RETREAT')
TEST_CASES = ('OK', 'NO_PICK', 'DROPPED', 'FAULT', 'UNKNOWN')
PICKS = ((.075, .125), (.025, .075), (.075, .075), (.075, .025))

@dataclass(frozen=True)
class Goal:
    frame: str
    stamp_ns: int
    calibration_id: str
    attempt_id: str
    label: str
    layer: int
    pick_x_m: float
    pick_y_m: float
    place_x_m: float
    place_y_m: float
    delta_yaw_rad: float

@dataclass(frozen=True)
class Station:
    # For simulation only. Do not copy these heights or coordinates to a robot.
    calibration_id: str = 'C_MOCK_01'
    max_age_s: float = 3.0
    place_x: float = .220
    place_y: float = .055
    z_pick: float = .018
    z_first: float = .018
    pitch: float = .018
    z_travel: float = .130
    verify_radius: float = .002

@dataclass(frozen=True)
class Result:
    attempt_id: str
    code: str
    detail: str
    released: bool
    clear_of_scene: bool

def example(k, attempt, stamp_ns, yaw=0.0):
    return Goal('table', stamp_ns, 'C_MOCK_01', attempt, ORDER[k-1], k,
                *PICKS[k-1], .220, .055, yaw)

def invalid(g, s, now_ns):
    if g.frame != 'table' or g.calibration_id != s.calibration_id:
        return 'FRAME_OR_CALIBRATION'
    if not g.attempt_id.strip() or g.attempt_id != g.attempt_id.strip():
        return 'MISSING_OR_SPACED_ID'
    if g.stamp_ns <= 0 or not 0 <= now_ns - g.stamp_ns <= s.max_age_s*1e9:
        return 'STALE_OR_FUTURE'
    if not 1 <= g.layer <= 4 or g.label != ORDER[g.layer-1]:
        return 'LABEL_LAYER'
    if not all(math.isfinite(v) for v in (g.pick_x_m, g.pick_y_m,
                                          g.place_x_m, g.place_y_m, g.delta_yaw_rad)):
        return 'NONFINITE'
    if not (0 <= g.pick_x_m <= .15 and 0 <= g.pick_y_m <= .15):
        return 'PICK_BOUNDS'
    if math.hypot(g.place_x_m-s.place_x, g.place_y_m-s.place_y) > s.verify_radius:
        return 'PLACE_MISMATCH'
    if abs(g.delta_yaw_rad) > math.pi/4 + 1e-8:
        return 'YAW_LIMIT'
    if s.z_travel <= max(s.z_pick,s.z_first+3*s.pitch)+s.pitch:
        return 'MOCK_CLEARANCE'
    return ''

def waypoints(g, s):
    """Nominal suction-tip poses in TABLE, not flange coordinates. No IK."""
    x,y=g.pick_x_m,g.pick_y_m
    a,b=g.place_x_m,g.place_y_m
    z=s.z_first+(g.layer-1)*s.pitch
    h=s.z_travel
    r=g.delta_yaw_rad
    return [('ABOVE',x,y,h,0.),('CONTACT',x,y,s.z_pick,0.),
            ('LIFT',x,y,h,0.),('ALIGN',x,y,h,r),
            ('CARRY',a,b,h,r),('SUPPORT',a,b,z,r),
            ('RETREAT',a,b,h,r)]
 
class Controller:
    """One action at a time. C validates a layer against its label.
    Only D commits stack height after fresh visual verification.
    """
    def __init__(self, station=None):
        self.s=station or Station()
        self.lock=threading.Lock()
        self.seen=set()
        self.active=None
        self.vacuum='EMPTY'
        self.fault=''

    def state(self):
        with self.lock:
            busy=self.active is not None
            return (not busy and not self.fault and self.vacuum=='EMPTY',
                    busy, self.vacuum, self.fault)

    def accept(self,g,now_ns):
        with self.lock:
            if self.fault:return 'LOCKED'
            if self.active is not None:return 'BUSY'
            if g.attempt_id in self.seen:return 'DUPLICATE'
            reason=invalid(g,self.s,now_ns)
            if reason:return reason
            self.seen.add(g.attempt_id)
            self.active=g.attempt_id
            return ''

    def run(self,g,case,feedback,canceled,wait):
        """Synchronous simulated action. Caller must finish() after its ROS terminal transition."""
        if self.active!=g.attempt_id:raise RuntimeError('not reserved')
        released=False
        def update(vac):
            with self.lock:self.vacuum=vac
        def stop(code,msg,lock=True,clear=False):
            with self.lock:
                if lock:self.fault=code
            return Result(g.attempt_id,code,'MOCK: '+msg,released,clear)
        if case not in TEST_CASES:return stop('FAULT','invalid test case')
        for phase in PHASES:
            if canceled():return stop('CANCELED','cancel before '+phase)
            if phase=='SUCTION':
                update('EMPTY' if case=='NO_PICK' else 'HELD')
            elif phase=='PLACE':
                released=True
                update('EMPTY')
            feedback(phase,self.state()[2])
            if wait() or canceled():return stop('CANCELED','cancel at '+phase)
            if phase=='APPROACH' and case=='FAULT':
                return stop('FAULT','simulated plan failure')
            if phase=='SUCTION' and case=='NO_PICK':
                feedback('RETREAT','EMPTY')
                if wait() or canceled():return stop('CANCELED','cancel during retreat')
                return stop('NO_PICK','empty; simulated retreat completed',False,True)
            if phase=='TRANSFER' and case in ('DROPPED','UNKNOWN'):
                update('EMPTY' if case=='DROPPED' else 'UNKNOWN')
                feedback(phase,self.state()[2])
                return stop(case,'state uncertain; no automatic retry')
        return stop('OK','released and clear; D must verify new observation',False,True)

    def fault_stop(self,reason):
        with self.lock:
            self.vacuum='UNKNOWN'
            self.fault=reason

    def finish(self,attempt):
        with self.lock:
            if attempt==self.active:self.active=None
