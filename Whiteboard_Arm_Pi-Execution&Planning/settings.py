"""Only configuration for the rebuilt WHITEBOARD ARM (units in inches unless stated).

Physical wiring is fixed:
    MAIN LINK -> WAVESHARE M1, labels A1/A2/B1/B2, BCM DIR13 STEP19 EN12
    FOREARM   -> WAVESHARE M2, labels A3/A4/B3/B4, BCM DIR24 STEP18 EN4

Positive motor steps mean CLOCKWISE viewed directly at that motor's shaft.
The HAT's electrical DIR-high polarity depends on actual coil wiring, so
verify using the direction-test mode with motor belts disengaged ONCE.
"""
from dataclasses import dataclass, asdict
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
USER_FILE = HERE / 'user_settings.json'

# Mechanical constants: user-provided CAD, NOT modified by the GUI.
BOARD_W = 36.0
BOARD_H = 24.0
LINK1 = 8.0                   # primary 8in rod, pivot to elbow
PARALLEL_ROD = 8.0            # second connecting rod
BRACKET_WIDTH = 2.0           # equal input/output crank radii
PIVOT_TO_MARKER_MM = 232.28  # elbow J to actual marker tip T
PEN_ALONG_MM = 50.84          # E -> T, ALONG forearm
PEN_PERP_MM = 13.29           # E -> T, perpendicular, signed positive as CAD view
GEAR_RATIO = 4.0              # motor revolutions per pulley/output revolution
MOTOR_FULL_STEPS = 200        # 1.8 degrees / full step

HOME_MAIN_DEG = 0.0           # vertically down
HOME_FOREARM_DEG = 34.57512606
COLLISION_DEG = 34.57512606  # minimum forearm minus main angle (safe side ABOVE)
DRAWING_CLEARANCE_DEG = 2.0
MAX_SEPARATION_DEG = 175.0
BOARD_MARGIN = .55
INNER_WORKSPACE_FRACTION = .50  # <= half width AND <= half height

# HAT B BCM pin assignments, fixed and UNSWAPPABLE in software.
M1_DIR, M1_STEP, M1_EN = 13, 19, 12
M2_DIR, M2_STEP, M2_EN = 24, 18, 4
SERVO_PIN = 23

@dataclass
class Settings:
    microsteps: int = 8         # ONLY 1 or 8; must match 6 HAT DIP positions
    # On each HAT channel: DIR logic for shaft CLOCKWISE. Electrically unverified
    # until the supplied isolated direction test is completed.
    dir_high_for_cw_m1: bool = True
    dir_high_for_cw_m2: bool = True
    cw_verified_m1: bool = False
    cw_verified_m2: bool = False
    max_rate: float = 280.0     # motor pulses/s at 1/8 mode
    acceleration: float = 220.0 # motor pulses/s^2 at 1/8 mode
    jerk: float = 900.0         # soft jerk target, not a hard S-curve bound
    pen_up_deg: float = 110.0
    pen_down_deg: float = 90.0
    ssh_host: str = '4gb.local'
    ssh_user: str = 'padowc'
    image_mode: str = 'centerline'

    def validate(self):
        if self.microsteps not in (1,8): raise ValueError('Step mode must be 1 or 8')
        if not 4<=self.max_rate<=1500: raise ValueError('Invalid motor rate')
        if not 4<=self.acceleration<=5000: raise ValueError('Invalid acceleration')
        if not 10<=self.jerk<=20000: raise ValueError('Invalid jerk')
        if not all(0<=a<=180 for a in (self.pen_up_deg,self.pen_down_deg)):
            raise ValueError('Servo angle must be between 0 and 180')
        if self.pen_up_deg == self.pen_down_deg:
            raise ValueError('Pen up and down cannot be the same')

    def save(self):
        self.validate()
        USER_FILE.write_text(json.dumps(asdict(self), indent=2)+'\n', encoding='utf-8')

    @classmethod
    def load(cls):
        v=cls()
        if USER_FILE.exists():
            src=json.loads(USER_FILE.read_text(encoding='utf-8'))
            for k in asdict(v):
                if k in src:setattr(v,k,src[k])
        v.validate()
        return v

    def set_mode(self, microsteps):
        new=int(microsteps)
        if new not in (1,8): raise ValueError('Only full-step and 1/8 step supported')
        if new!=self.microsteps:
            ratio=new/self.microsteps
            self.max_rate=round(self.max_rate*ratio,2)
            self.acceleration=round(self.acceleration*ratio,2)
            self.jerk=round(self.jerk*ratio,2)
            self.microsteps=new
            # Motor direction polarity persists; step position MUST be re-homed.

    @property
    def dip_text(self):
        return 'M1 000 | M2 000' if self.microsteps==1 else 'M1 110 | M2 110'

    def servo_us(self,angle):
        return round(1000+1000*(float(angle)/180.0))
