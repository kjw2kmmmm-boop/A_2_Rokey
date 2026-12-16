"""Unchanged estimator extracted from V0602b tested source; stationary mode only."""

import math

FUSION_TRACKS = {'left': 1.5814757807700015, 'right': 1.5352731969677917}

FUSION_GAINS = {'left': 0.9743150219954146, 'right': 0.9696468340831698}

STRAIGHT_DISTANCE_GAIN = 1.0417168270301167

FUSION_WHEELS = ('front_left','front_right','rear_left','rear_right')

FUSION_MODES = ('encoder','adaptive','pivot_scaled','pivot_gyro')

FUSION_FIELDS = ['fusion_valid','fusion_error','fusion_dt_s','fusion_imu_dt_s','fusion_unwrap_count','fusion_imu_weight','fusion_vx_m_s','fusion_encoder_wz_rad_s','fusion_imu_corrected_wz_rad_s','fusion_wz_rad_s','pivot_translation_scale','pivot_gyro_weight','pivot_vx_m_s','pivot_gyro_wz_rad_s'] + [f'{m}_{k}' for m in FUSION_MODES for k in ('x_m','y_m','yaw_rad','position_error_m','yaw_error_deg')]

def sensor_sample(row):
    keys = ('t_sim_s','imu_time_s','imu_gz_rad_s') + tuple(w+k for w in FUSION_WHEELS for k in ('_q_rad','_qd_rad_s'))
    if row['imu_valid'] != 1 or not all(row.get(k) is not None and math.isfinite(row[k]) for k in keys):
        raise ValueError('Invalid wheel/IMU sample')
    return {k:float(row[k]) for k in keys}

class LiveFusion:
    def __init__(self, initial, bias, straight_only=False):
        self.straight_only = bool(straight_only)
        self.previous = sensor_sample(initial)
        self.bias = float(bias)
        if not math.isfinite(self.bias): raise ValueError('Invalid bias')
        self.pose = {m:(0.,0.,0.) for m in FUSION_MODES}
        self.unwrap_count=0
    def step(self, row):
        b=sensor_sample(row); a=self.previous
        dt=b['t_sim_s']-a['t_sim_s']; it=b['imu_time_s']-a['imu_time_s']
        if not (0<dt<.05 and 0<it<.05 and abs(dt-it)<.002):
            raise ValueError('Invalid/duplicate timestamp or sensor interval mismatch')
        q=[]; wraps=0
        for w in FUSION_WHEELS:
            raw=b[w+'_q_rad']-a[w+'_q_rad']; d=math.atan2(math.sin(raw),math.cos(raw))
            expected=(a[w+'_qd_rad_s']+b[w+'_qd_rad_s'])*dt/2
            if abs(expected)>=math.pi or abs(d-expected)>.1: raise ValueError('Ambiguous encoder increment')
            wraps+=int(abs(raw-d)>math.pi); q.append(d)
        l=.0759*(q[0]+q[2])/2; r=.0759*(q[1]+q[3])/2
        ds=(l+r)/2; diff=r-l; side='left' if diff>=0 else 'right'
        enc=diff/FUSION_TRACKS[side]
        turn=max(0.,min(1.,(abs(enc/dt)-.005)/.02))
        gyro=((a['imu_gz_rad_s']+b['imu_gz_rad_s'])/2-self.bias)*it*(1.+turn*(FUSION_GAINS[side]-1.))
        w=.25+.5*turn; fused=(1-w)*enc+w*gyro
        # Shadow-only candidates for this straight/pivot route. The turn metric is measured,
        # not derived from truth or segment IDs. Attenuation is a motion-model assumption,
        # not a measurement of true body translation, and must not be used for general curves.
        scale=1.-turn
        wg=.25+.75*turn
        gyro_fused=(1.-wg)*enc+wg*gyro
        # Explicit test mode, never inferred from instantaneous wheel asymmetry.
        pivot_scale = STRAIGHT_DISTANCE_GAIN if self.straight_only else scale
        for m,da,step_ds in zip(FUSION_MODES,(enc,fused,fused,gyro_fused),(ds,ds,ds*scale,ds*pivot_scale)):
            x,y,h=self.pose[m]; k=1. if abs(da)<1e-10 else math.sin(da/2)/(da/2)
            self.pose[m]=(x+step_ds*k*math.cos(h+da/2),y+step_ds*k*math.sin(h+da/2),h+da)
        self.previous=b; self.unwrap_count+=wraps
        return dict(fusion_valid=1,fusion_dt_s=dt,fusion_imu_dt_s=it,fusion_unwrap_count=self.unwrap_count,fusion_imu_weight=w,fusion_vx_m_s=ds/dt,fusion_encoder_wz_rad_s=enc/dt,fusion_imu_corrected_wz_rad_s=gyro/dt,fusion_wz_rad_s=fused/dt,pivot_translation_scale=pivot_scale,pivot_gyro_weight=wg,pivot_vx_m_s=ds*pivot_scale/dt,pivot_gyro_wz_rad_s=gyro_fused/dt)
