#!/usr/bin/env python3
"""ONE-TIME electrical rotation test. BELTS MUST BE DISENGAGED.
This test intentionally moves a shaft without arm collision checks, hence
MUST NOT be used while the arm is mechanically coupled.
"""
import argparse
import time

PORTS={1:(13,19,12), 2:(24,18,4)}

def run(port, high_for_cw,microsteps):
    import lgpio
    direction,step,enable=PORTS[port]
    h=lgpio.gpiochip_open(0)
    try:
        lgpio.gpio_claim_output(h,direction,int(high_for_cw))
        lgpio.gpio_claim_output(h,step,0)
        lgpio.gpio_claim_output(h,enable,0)
        lgpio.gpio_write(h,enable,1) # HAT(B) input ENABLE active high
        time.sleep(.15)
        # Ten full motor steps CW (18 shaft degrees), unloaded only.
        for i in range(10*microsteps):
            lag=max(.006,.025-.0003*i)
            lgpio.gpio_write(h,step,1)
            time.sleep(.001)
            lgpio.gpio_write(h,step,0)
            time.sleep(lag)
    finally:
        try:lgpio.gpio_write(h,enable,0)
        except Exception:pass
        lgpio.gpiochip_close(h)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--port',type=int,choices=(1,2),required=True)
    p.add_argument('--cw-high',type=int,choices=(0,1),required=True)
    p.add_argument('--microsteps',type=int,choices=(1,8),required=True)
    a=p.parse_args();run(a.port,bool(a.cw_high),a.microsteps)
    print('COMPLETE')
