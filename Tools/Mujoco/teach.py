"""Teaching files and shape-preserving interpolation in native output-axis degrees."""
from __future__ import annotations
import binascii
import json
import math
from pathlib import Path
import secrets
import struct
import time
import numpy as np
from telemetry import Packet, elapsed_ms, device_restarted


def frame(op, session=0, index=0, ms=0, q=(0.,)*6, last=False, gate=False):
    if len(q)!=6 or not all(math.isfinite(x) and abs(x)<8000 for x in q):
        raise ValueError('六轴角度必须有限，单位为电机原生输出轴度。')
    body=struct.pack('<2sBBHHI6i',b'TR',op,int(last)|(2 if gate else 0),session,index,ms,
                     *(round(x*1000) for x in q))
    return body+struct.pack('<H',binascii.crc_hqx(body,0xffff))


class Recorder:
    def __init__(self,path,metadata):
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True)
        self.file=self.path.open('x',encoding='utf-8')
        self.file.write(json.dumps({'type':'arm_teach','version':1,'unit':'native_deg',
                                   'mapping':metadata},ensure_ascii=False)+'\n')
        self.previous=None;self.ms=0;self.count=0;self.error='';self.max_gap=0

    def feed(self,packets):
        for p in packets:
            if not p.usable:continue
            if p.mode!='GC_ACTIVE':self.error='录制期间已退出重力补偿';return
            if self.previous is not None:
                if device_restarted(p,self.previous):self.error='录制期间控制器重启';return
                gap=elapsed_ms(p.ms,self.previous.ms)
                if gap==0:continue
                self.ms+=gap;self.max_gap=max(self.max_gap,gap)
            q=p.values('angle_deg')
            if not all(math.isfinite(x) and abs(x)<8000 for x in q):
                self.error='录制角度无效';return
            self.file.write(json.dumps({'t_ms':self.ms,'q':q},separators=(',',':'))+'\n')
            self.previous=p;self.count+=1
        self.file.flush()

    def close(self,reason=''):
        if self.file.closed:return
        self.error=self.error or reason
        self.file.write(json.dumps({'end':True,'samples':self.count,'duration_ms':self.ms,
                                   'max_gap_ms':self.max_gap,'error':self.error},ensure_ascii=False)+'\n')
        self.file.close()


class Trajectory:
    def __init__(self,path):
        self.path=Path(path)
        with self.path.open(encoding='utf-8') as stream:
            header=json.loads(next(stream));rows=[json.loads(x) for x in stream if x.strip()]
        if (header.get('type')!='arm_teach' or header.get('version')!=1 or
                header.get('unit')!='native_deg' or not rows or rows[-1].get('end') is not True):
            raise ValueError('不是完整结束的示教轨迹文件。')
        self.metadata=header['mapping'];self.footer=rows.pop()
        self.t=np.asarray([r['t_ms'] for r in rows],dtype=float)
        self.q=np.asarray([r['q'] for r in rows],dtype=float)
        if (len(self.t)<2 or self.q.shape!=(len(self.t),6) or
            not np.all(np.isfinite(self.t)) or not np.all(np.isfinite(self.q)) or
            self.t[0]!=0 or np.any(np.diff(self.t)<=0) or np.max(np.abs(self.q))>=8000 or
            self.t[-1]>86400000 or self.footer['samples']!=len(rows)):
            raise ValueError('轨迹需至少两个有限六轴采样，时间递增且从零开始。')
        h=np.diff(self.t);delta=np.diff(self.q,axis=0)/h[:,None]
        self.slopes=np.zeros_like(self.q)
        for i in range(1,len(self.t)-1):
            a,b=delta[i-1],delta[i];same=a*b>0
            w1=2*h[i]+h[i-1];w2=h[i]+2*h[i-1]
            self.slopes[i,same]=(w1+w2)/(w1/a[same]+w2/b[same])

    def at(self,ms):
        x=float(np.clip(ms,0,self.t[-1]));i=min(len(self.t)-2,max(0,int(np.searchsorted(self.t,x)-1)))
        h=self.t[i+1]-self.t[i];u=(x-self.t[i])/h
        return ((2*u**3-3*u*u+1)*self.q[i]+(u**3-2*u*u+u)*h*self.slopes[i]
                +(-2*u**3+3*u*u)*self.q[i+1]+(u**3-u*u)*h*self.slopes[i+1])

    def approach_ms(self,start):
        return max(1000,int(math.ceil(1.875*np.max(np.abs(self.q[0]-np.asarray(start)))/25*1000/20)*20))

    def points(self,speed=1.,start=None):
        if not math.isfinite(speed) or not .25<=speed<=2:raise ValueError('回放倍率范围 0.25～2。')
        if self.footer.get('error') or np.max(np.diff(self.t))>250:
            raise ValueError('轨迹中断或采样缺口超过250 ms；保留原记录，请重新录制。')
        duration=int(math.ceil(self.t[-1]/speed/20)*20)
        lead=0
        if start is not None:
            start=np.asarray(start,dtype=float)
            if start.shape!=(6,) or not np.all(np.isfinite(start)):raise ValueError('实机起点无效')
            # Quintic, zero end velocity/acceleration; peak <= existing 25 deg/s.
            lead=self.approach_ms(start)
        if (lead+duration)//20>=60000:raise ValueError('单次回放超过20分钟，请分段保存。')
        for ms in range(0,lead+duration+1,20):
            if lead and ms<lead:
                u=ms/lead;s=10*u**3-15*u**4+6*u**5
                q=start+s*(self.q[0]-start)
            else:q=self.at(min(self.t[-1],(ms-lead)*speed))
            yield ms,tuple(q),ms==lead+duration

    def replay_packets(self,speed=1.):
        return [Packet('teach-file',i,t,'TEACH_PREVIEW',{'on':'3F','valid':'3F','set':'3F'},
                       kind='fast',angles=q) for i,(t,q,_) in enumerate(self.points(speed))]


class Sender:
    """Acknowledged streaming with queue credits; no UI timer owns transport."""
    def __init__(self,trajectory,speed,write,clock=None):
        self.trajectory,self.speed,self.write=trajectory,speed,write
        self.clock=clock or time.monotonic
        self.session=secrets.randbelow(65535)+1;self.phase='等待固件确认新回放会话'
        self.sent=self.ack=-1;self.started=False;self.points=None;self.last_status=self.clock()
        self.done=False;self.target=None;self.arming_started=self.clock()
        self.confirmed=False;self.pending={};self.free=12;self.state=0;self.lead_ms=0
        self.last_send=self.last_progress=self.clock();self.retries=0;self.exhausted=False
        self.write(frame(1,self.session))

    def pump(self):
        # First point must be acknowledged before sending any later sequence.
        window=1 if self.ack<0 else 4
        slots=min(window-len(self.pending),self.free-len(self.pending))
        for _ in range(max(0,slots)):
            try:t,q,last=next(self.points)
            except StopIteration:self.exhausted=True;break
            self.sent+=1;self.target=q
            packet=frame(2,self.session,self.sent,t,q,last,gate=t==self.lead_ms)
            self.pending[self.sent]=packet;self.write(packet);self.last_send=self.clock()

    def status(self,status,current):
        if status['sid']!=self.session:return
        self.confirmed=True;self.last_status=self.clock()
        state=status['state']
        self.state=state
        if state==5:raise ValueError(f"固件回放异常，原因码 {status['err']}；已停止轨迹")
        if state==2 and self.points is None:
            if current is None:raise ValueError('没有新鲜实测角度，不能建立回放过渡')
            self.points=iter(self.trajectory.points(self.speed,current))
            self.lead_ms=self.trajectory.approach_ms(current)
            self.phase='返回示教起点 A · 准备轨迹'
        if state in (2,3,6) and self.points is not None:
            ack=status['ack'] if status['ack']!=65535 else -1
            if ack>self.sent or ack<self.ack:raise ValueError('固件轨迹确认序号无效')
            if ack>self.ack:
                self.ack=ack;self.last_progress=self.clock()
                self.pending={i:p for i,p in self.pending.items() if i>ack}
            self.free=status['free'];self.pump()
            if state==2 and self.ack>=5 and (not self.started or self.clock()-self.last_send>=.2):
                self.write(frame(3,self.session));self.started=True;self.last_send=self.clock()
            if state==3:self.phase='返回示教起点 A' if status['ms']<=self.lead_ms else '正式回放 A → B'
            if state==6:self.phase='保持起点 A · 等待实测到位'
        if state==4:
            # Firmware HOLD acknowledges a completed CAN batch, not motor arrival.
            self.phase='末点保持 · 等待实测到位'
            if current is not None and self.target is not None and max(abs(a-b) for a,b in zip(current,self.target))<=3:
                self.phase='回放完成 · 末点保持';self.done=True

    def tick(self):
        if self.done:return
        now=self.clock()
        if not self.confirmed:
            if now-self.arming_started>5:
                raise ValueError('新回放会话未获确认：反馈仍在但下发未确认，请保留本次收发日志')
            if now-self.last_send>=.25:
                self.write(frame(1,self.session));self.last_send=now;self.retries+=1
            return
        if now-self.last_status>2:
            self.write(frame(4,self.session));raise ValueError('本次回放会话回报中断，已请求停止')
        if self.pending and now-max(self.last_progress,self.last_send)>=.15:
            for packet in self.pending.values():self.write(packet)
            self.last_send=now;self.retries+=1
        if self.state==2 and self.ack>=5 and now-self.last_send>=.2:
            self.write(frame(3,self.session));self.last_send=now
        if not self.started and now-self.arming_started>10:
            self.write(frame(4,self.session));raise ValueError('固件未能进入回放准备状态')
