"""Reject delayed state snapshots from an older simulation instant."""
import math


class RecoveryOrdering:
    def __init__(self):self.last_time=-math.inf;self.left_startup=False

    def accept(self,payload):
        stamp=payload.get('time_sec')
        if not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or stamp<self.last_time:return False
        if payload.get('state')=='STARTUP' and self.left_startup:return False
        if payload.get('state') not in (None,'STARTUP'):self.left_startup=True
        self.last_time=stamp
        return True
