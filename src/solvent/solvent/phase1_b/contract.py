"""Phase B shared endpoint names; existing single-master names retained."""
NAV_ACTION='/master/spill_navigation'
CLEAN_ACTION='/master/clean_spill'
OWNER_REQUEST='/phase1_b/control_request'
OWNER_STATE='/phase1_b/control_state'
NAV_RAW='/cmd_vel'
NAV_AUTH='/phase1_b/authorized_cmd_vel'
ARM_RAW='/phase1_b/arm_raw'
ARM_AUTH='/m0609/joint_command'
CLEAN_COMMAND='/phase1_b/clean_command'
CLEAN_STATUS='/phase1_b/clean_status'
OWNERS=('IDLE','NAV','ARM','CLEAN')
LEASE_SEC=1.0

class Lease:
    """Single session, explicit idle between owners; expire to latched HOLD."""
    def __init__(self):
        self.session=None; self.owner='IDLE'; self.last=None; self.fault=False
    def expire(self,now):
        if self.last is not None and now-self.last>LEASE_SEC:
            if self.owner!='IDLE': self.fault=True
            self.owner='IDLE'
        return self.owner
    def accept(self,session,owner,now):
        self.expire(now)
        if self.fault or not isinstance(session,str) or not session or owner not in OWNERS: return False
        if self.session is None: self.session=session
        if self.session!=session: return False
        if self.owner!='IDLE' and owner not in (self.owner,'IDLE'):
            self.fault=True; self.owner='IDLE'; return False
        self.owner=owner; self.last=now; return True
    def allowed(self,owner,now):
        return not self.fault and self.expire(now)==owner and owner!='IDLE'
