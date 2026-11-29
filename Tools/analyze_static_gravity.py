"""Analyze static1 records; never writes calibration/configuration or controls motors."""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import statistics as st
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'Tools/Mujoco'))
from telemetry import device_restarted, elapsed_ms, read_packets


def median(rows):
    return [st.median(column) for column in zip(*rows)]


def analyze(packets, rejected=0):
    sessions=[[]]
    previous=None
    for p in packets:
        if previous is not None and device_restarted(p,previous):
            sessions.append([])
        sessions[-1].append(p)
        previous=p
    sessions=[s for s in sessions if any(p.cal for p in s)]
    if not sessions:
        raise ValueError('没有 static1 静态采样记录；不能用旧 gravity1 日志替代。')
    packets=sessions[-1]
    cal=[p for p in packets if p.cal]
    done={int(p.cal['done']) for p in cal if int(p.cal['done'])>0}
    groups={}
    discarded=0
    for p in cal:
        if int(p.cal['s'])!=4:
            continue
        if not p.usable or p.cal_model_native() is None:
            discarded+=1
            continue
        key=(int(p.cal['p']),int(p.cal['d']),int(p.cal['w']))
        groups.setdefault(key,[]).append(p)
    windows=[]
    accepted={}
    for (pose,direction,window),rows in sorted(groups.items()):
        rows=list({(p.ms,p.seq):p for p in rows}.values())
        span=elapsed_ms(rows[-1].ms,rows[0].ms)
        confirmed=window in done
        usable=confirmed and len(rows)>=8 and span>=1500
        result={'pose':pose,'direction':direction,'window':window,'confirmed_complete':confirmed,
                'usable':usable,'samples':len(rows),'span_ms':span,
                'nominal_j2_j3_j5_deg':[int(x)/1000 for x in rows[0].cal['target'].split(',')],
                'native_angle_median_deg':median([p.values('angle_deg') for p in rows]),
                'feedback_median_nm':median([p.values('torque_nm') for p in rows]),
                'model_native_median_nm':median([p.cal_model_native() for p in rows]),
                'max_abs_speed_rpm':[max(abs(p.joints[i].speed_rpm) for p in rows) for i in range(1,7)]}
        result['feedback_iqr_nm']=[(st.quantiles([p.joints[i].torque_nm for p in rows],n=4,method='inclusive')[2]-
                                   st.quantiles([p.joints[i].torque_nm for p in rows],n=4,method='inclusive')[0]) if len(rows)>1 else 0
                                  for i in range(1,7)]
        windows.append(result)
        if usable:
            accepted[pose,direction]=result
    pairs=[]
    for pose in range(7):
        low,high=accepted.get((pose,1)),accepted.get((pose,-1))
        if low is None or high is None:
            continue
        same_target=low['nominal_j2_j3_j5_deg']==high['nominal_j2_j3_j5_deg']
        if not same_target:
            continue
        measured=[(a+b)/2 for a,b in zip(low['feedback_median_nm'],high['feedback_median_nm'])]
        model=[(a+b)/2 for a,b in zip(low['model_native_median_nm'],high['model_native_median_nm'])]
        pairs.append({'pose':pose,'nominal_j2_j3_j5_deg':low['nominal_j2_j3_j5_deg'],
                      'reported_hold_center_nm':measured,'model_native_nm':model,
                      'residual_nm':[a-b for a,b in zip(measured,model)],
                      'half_direction_gap_nm':[abs(a-b)/2 for a,b in zip(low['feedback_median_nm'],high['feedback_median_nm'])],
                      'half_residual_direction_gap_nm':[abs((a-ga)-(b-gb))/2 for a,b,ga,gb in
                          zip(low['feedback_median_nm'],high['feedback_median_nm'],low['model_native_median_nm'],high['model_native_median_nm'])],
                      'actual_pose_direction_gap_deg':[abs(a-b) for a,b in zip(low['native_angle_median_deg'],high['native_angle_median_deg'])]})
    fits={}
    for joint in (2,3,5):
        x=[p['model_native_nm'][joint-1] for p in pairs]
        y=[p['reported_hold_center_nm'][joint-1] for p in pairs]
        if len(x)<3:
            fits[str(joint)]={'available':False,'reason':'fewer_than_3_bidirectional_poses'}
            continue
        mean_x,mean_y=st.mean(x),st.mean(y)
        variance=sum((v-mean_x)**2 for v in x)
        span=max(x)-min(x)
        friction=st.median(p['half_residual_direction_gap_nm'][joint-1] for p in pairs)
        fit={'available':variance>1e-12,'model_span_nm':span,
             'weak_excitation':span<max(.05,4*friction),
             'baseline_rmse_nm':math.sqrt(st.mean((a-b)**2 for a,b in zip(x,y)))}
        if fit['available']:
            scale=sum((a-mean_x)*(b-mean_y) for a,b in zip(x,y))/variance
            bias=mean_y-scale*mean_x
            fit.update(candidate_scale=scale,candidate_bias_nm=bias,
                       fit_rmse_nm=math.sqrt(st.mean((scale*a+bias-b)**2 for a,b in zip(x,y))),
                       applied=False)
        fits[str(joint)]=fit
    motor_info={}
    for p in packets:
        for node,info in p.info.items():
            motor_info[str(node)]={'state':info['state'],'error':info['error'],'valid_mask':info['valid_mask'],
                'raw_values':[('unbounded' if math.isinf(v) else v) if info['valid_mask']&(1<<i) else None
                              for i,v in enumerate(info['values'])]}
    latest=cal[-1].cal
    aborted=any(p.mode=='STBY_ABORT' for p in packets)
    return {'schema':'static_gravity_analysis_v1','session_count':len(sessions),'decoder_rejected':rejected,
            'full_round_complete':int(latest['s'])==6 and int(latest['n'])==14 and len(pairs)==7 and not aborted,
            'controller_aborted':aborted,'accepted_direction_windows':len(accepted),'paired_poses':len(pairs),
            'invalid_sample_packets':discarded,'windows':windows,'pairs':pairs,'candidate_fits':fits,
            'motor_info':motor_info,'interpretation':'Reported motor torque is not independent torque-sensor ground truth. Direction averaging only reduces friction bias. No configuration applied.'}


def main():
    parser=argparse.ArgumentParser(description='分析静态重力双向采样，不控制实物、不自动应用拟合参数')
    parser.add_argument('--log',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    try:
        path=args.log or Path(json.loads((ROOT/'Logs/Serial/viewer_latest.json').read_text(encoding='utf-8-sig'))['raw_log'])
        packets,rejected=read_packets(path)
        result=analyze(packets,rejected)
        result['source_log']=str(path.resolve())
        if args.output:
            args.output.parent.mkdir(parents=True,exist_ok=True)
            args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
        print(f"完整轮次：{result['full_round_complete']}；有效双向姿态：{result['paired_poses']}/7；有效采样窗口：{result['accepted_direction_windows']}/14")
        for joint,fit in result['candidate_fits'].items():
            print(f'J{joint}: {fit}')
        return 0 if result['full_round_complete'] else 2
    except (OSError,ValueError,KeyError) as error:
        print(str(error),file=sys.stderr)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
