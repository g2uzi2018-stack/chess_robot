#!/usr/bin/env python3
"""Finite table scan through existing arm Action and qualified scene output."""
import argparse,json,math,signal,sys,time,uuid
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from chess_robot_interface.msg import ArmState
from chess_robot_interface.action import MoveArm
from rosidl_runtime_py.convert import message_to_ordereddict as convert

STATIONARY_SETTLE_NS = 600_000_000

class StationaryTimeout(RuntimeError):
    """原截止时间内未确认连续停稳。"""


def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def write(path,value):path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False))
def position(s):return np.array([s.tcp.pose.position.x,s.tcp.pose.position.y,s.tcp.pose.position.z])

class ViewTargetConfirmation:
    """Completion gate for targets seen whole in this stopped view, not a tracker.

    Image boxes only guard that no observed target disappears from the wait.
    Identity and geometry qualification always come from the current scene.
    """
    def __init__(self,minimum_frames=3,hold_s=0.):
        self.minimum_frames=minimum_frames;self.targets=[];self.edge_observations=0;self.association_ambiguity=None
        self.hold_s=hold_s;self.hold_started_monotonic=None;self.hold_elapsed_s=0.;self.last_observation_monotonic=None
    @staticmethod
    def overlap(a,b):
        area=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
        return area/((a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-area)
    def reject(self,reason):
        self.reset_hold()
        for target in self.targets:
            target.update(confirmed_frames=0,track_id=None,class_name=None,reason=reason)
    def reset_hold(self):
        self.hold_started_monotonic=None;self.hold_elapsed_s=0.
    def advance(self,target,detection,stamp_ns):
        d=detection
        target.update(box_xyxy=d['box_xyxy'],last_stamp_ns=stamp_ns)
        reason=None
        if d.get('touches_image_edge') or d.get('touches_processing_edge'):reason='target now touches image/processing edge'
        elif not d.get('classification_valid'):reason=d.get('classification_reason') or 'classification unresolved'
        elif not d.get('camera_geometry_valid'):reason=d.get('reason') or 'camera geometry unresolved'
        elif not d.get('base_geometry_valid'):reason=d.get('reason') or 'base geometry unresolved'
        elif not d.get('complete_center_target'):reason='complete center unresolved'
        elif d.get('identity_ambiguous'):reason='track association ambiguous'
        elif not d.get('track_confirmed'):reason='track confirmation '+str(d.get('track_hits',0))+'/3'
        if reason:
            self.reset_hold()
            target.update(confirmed_frames=0,track_id=None,class_name=None,reason=reason)
        else:
            same=(target['track_id']==d['track_id'] and target['class_name']==d['class_name'])
            if not same:self.reset_hold()
            count=target['confirmed_frames']+1 if same else 1
            target.update(confirmed_frames=count,track_id=d['track_id'],class_name=d['class_name'],
                          reason='confirmed target frames '+str(count)+'/'+str(self.minimum_frames))
    def observe(self,record,received_monotonic=None):
        # The existing observation continuity bound is 0.3 s. A long gap is
        # not evidence that a previously confirmed target stayed visible.
        if received_monotonic is not None and self.last_observation_monotonic is not None and received_monotonic-self.last_observation_monotonic>.3:
            self.reject('confirmation observation gap exceeds 0.3s')
        detections=record['detections'];used=set()
        links=[[j for j,d in enumerate(detections) if self.overlap(t['box_xyxy'],d['box_xyxy'])>.3] for t in self.targets]
        ambiguous=[i for i,row in enumerate(links) if row and (len(row)>1 or sum(row[0] in other for other in links)>1)]
        if ambiguous and self.association_ambiguity is None:
            # A split/merge can contain a newly seen object. Later observing
            # only one branch cannot prove that every branch was accounted for.
            # Retain the first unresolved evidence without growing duplicate
            # target entries on every overlapping frame; this view must retry.
            observed=sorted({j for i in ambiguous for j in links[i]})
            self.association_ambiguity=dict(stamp_ns=record['stamp_ns'],
                required_boxes=[self.targets[i]['box_xyxy'] for i in ambiguous],
                observed_boxes=[detections[j]['box_xyxy'] for j in observed])
        for target,choices in zip(self.targets,links):
            if len(choices)==1 and sum(choices[0] in row for row in links)==1:
                used.add(choices[0]);self.advance(target,detections[choices[0]],record['stamp_ns'])
            else:
                self.reset_hold()
                target.update(confirmed_frames=0,track_id=None,class_name=None,
                              reason='target missing from current frame' if not choices else 'image association ambiguous')
        for j,d in enumerate(detections):
            if d.get('touches_image_edge') or d.get('touches_processing_edge'):
                self.edge_observations+=1;continue
            if j in used or any(j in row for row in links):continue
            target=dict(box_xyxy=d['box_xyxy'],first_stamp_ns=record['stamp_ns'],confirmed_frames=0,
                        track_id=None,class_name=None,reason='new target')
            self.reset_hold();self.targets.append(target);self.advance(target,d,record['stamp_ns'])
        if received_monotonic is not None:
            ready=bool(self.targets and self.association_ambiguity is None and
                       all(t['confirmed_frames']>=self.minimum_frames for t in self.targets))
            if ready:
                if self.hold_started_monotonic is None:self.hold_started_monotonic=received_monotonic
                self.hold_elapsed_s=received_monotonic-self.hold_started_monotonic
            else:self.reset_hold()
            self.last_observation_monotonic=received_monotonic
    def status(self):
        confirmed=sum(t['confirmed_frames']>=self.minimum_frames for t in self.targets)
        frames_met=confirmed==len(self.targets) and self.association_ambiguity is None
        hold_met=not self.targets or self.hold_elapsed_s>=self.hold_s
        return dict(requirement_met=frames_met and hold_met,required_targets=len(self.targets),
                    confirmed_targets=confirmed,minimum_confirmed_frames=self.minimum_frames,
                    target_frames_requirement_met=frames_met,confirmed_target_hold_s=self.hold_s,
                    confirmed_target_hold_elapsed_s=self.hold_elapsed_s,confirmed_target_hold_requirement_met=hold_met,
                    hold_started_monotonic=self.hold_started_monotonic,last_observation_monotonic=self.last_observation_monotonic,
                    edge_observations_deferred=self.edge_observations,association_ambiguity=self.association_ambiguity,targets=self.targets)

class ScanLedger:
    """Local scan records only; never grant snapshot consumption or motion readiness."""
    def __init__(self):self.targets=[]
    def summarize_view(self,view,frames):
        groups=[];unlocated=[]
        for index,r in enumerate(frames):
            ds=[d for d in r['detections'] if d.get('base_geometry_valid') and d.get('complete_center_target')]
            used=set()
            # Reject ties on either side; same-frame objects never share a group.
            costs=np.array([[np.linalg.norm(np.array(d['base_surface_center_m'])-np.median([x['d']['base_surface_center_m'] for x in g],axis=0)) for g in groups] for d in ds])
            for j,d in enumerate(ds):
                close=[] if not groups else list(np.flatnonzero(costs[j]<.006))
                chosen=None
                if len(close)==1:
                    k=close[0]
                    if np.count_nonzero(costs[:,k]<.006)==1 and k not in used:chosen=k
                row=dict(index=index,stamp_ns=r['stamp_ns'],d=d,source_sequence=r['sequence'])
                if chosen is None:
                    row['association_ambiguous']=bool(close);groups.append([row])
                else:groups[chosen].append(row);used.add(chosen)
            for d in r['detections']:
                if not d.get('base_geometry_valid') or not d.get('complete_center_target'):
                    unlocated.append(dict(stamp_ns=r['stamp_ns'],box_xyxy=d.get('box_xyxy'),class_name=d.get('class_name'),reason=d.get('reason','incomplete center')))
        summaries=[]
        for group in groups:
            pts=np.array([x['d']['base_surface_center_m'] for x in group]);center=np.median(pts,axis=0)
            stamps=[x['stamp_ns'] for x in group];gaps=np.diff(stamps)*1e-9
            span=(stamps[-1]-stamps[0])*1e-9
            fraction=len(group)/len(frames) if frames else 0
            p95=float(np.percentile(np.linalg.norm(pts-center,axis=1),95))
            ambiguous=any(x.get('association_ambiguous') or x['d'].get('identity_ambiguous') for x in group)
            stable=span>=2 and len(group)>=20 and fraction>=.8 and (len(gaps)==0 or max(gaps)<=.3) and p95<=.003 and not ambiguous
            labels={x['d']['class_name'] for x in group if x['d'].get('classification_valid')}
            all_classified=all(x['d'].get('classification_valid') for x in group)
            label=next(iter(labels)) if len(labels)==1 and all_classified else 'unknown'
            summaries.append(dict(view_id=view['id'],base_surface_center_m=center.tolist(),position_state='stable_repeatability_only' if stable else 'unresolved',class_name=label,classification_state='observed_consistent' if label!='unknown' else 'unresolved',association_state='ambiguous' if ambiguous else 'within_view_unique',first_stamp_ns=stamps[0],last_stamp_ns=stamps[-1],samples=len(group),valid_fraction=fraction,span_s=span,position_p95_m=p95,source_sequences=[x['source_sequence'] for x in group],motion_ready=False,grasp_ready=False))
        # Cross-view proximity is only a possible-duplicate relation until absolute
        # error and close-object separation have been validated; never force merge.
        for s in summaries:
            s['scan_target_id']='candidate-'+str(len(self.targets)+1)
            near=[t['scan_target_id'] for t in self.targets if t['view_id']!=s['view_id'] and np.linalg.norm(np.array(t['base_surface_center_m'])-s['base_surface_center_m'])<.012]
            s['possible_duplicate_of']=near
            if near:s['cross_view_identity']='unresolved_proximity_hypothesis'
            else:s['cross_view_identity']='new_hypothesis'
            self.targets.append(s)
        return dict(view_id=view['id'],independent_frames=len(frames),targets=summaries,unlocated_observations=unlocated,coverage_state='SEEN_UNRESOLVED' if unlocated or any(t['class_name']=='unknown' or t['position_state']!='stable_repeatability_only' for t in summaries) else 'OBSERVED_VALID_CANDIDATES_ONLY',all_physical_objects_confirmed=False)


def view_frames(directory, view):
    """原始文件保留整次采样，复核只读最后一次停稳窗口计入摘要的帧。"""
    stem = view['view_id'] + ('-retry' + str(view['attempt']) if view.get('attempt') else '')
    with (directory / (stem + '-scene.jsonl')).open() as stream:
        return [json.loads(line) for line in deque(stream, maxlen=view['independent_frames'])]


def ordered_scan_views(config):
    views = config['views']
    order = config.get('view_order')
    if order is None:
        return views
    by_id = {view['id']: view for view in views}
    if len(by_id)!=len(views) or len(order)!=len(views) or set(order)!=set(by_id):
        raise ValueError('scan view order must visit every configured view exactly once')
    return [by_id[view_id] for view_id in order]


class Controller:
    def __init__(self,config,out,execute,node_name='xiangqi_scan_controller'):
        self.c=config;self.out=out;self.execute=execute;self.n=rclpy.create_node(node_name)
        self.stationary_checked_ns=None
        self.arm={};self.joint={};self.scene=deque(maxlen=300);self.goal=None;self.pending=None;self.terminal=None;self.abort=False
        self.subs=[self.n.create_subscription(ArmState,'/arm/state',lambda m:self.receive('arm',m),100),self.n.create_subscription(JointState,'/arm/joint_states',lambda m:self.receive('joint',m),100),self.n.create_subscription(String,'/pose/xiangqi/detections',self.receive_scene,10)]
        self.client=ActionClient(self.n,MoveArm,'/arm/move')
        self.params=self.n.create_client(GetParameters,'/chess_robot_arm/get_parameters')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub=self.n.create_publisher(String,'/scan/xiangqi/status',qos)
        self.result_pub=self.n.create_publisher(String,'/scan/xiangqi/result',qos)
        self.report=dict(schema='xiangqi_scan_result/v1',scan_id=uuid.uuid4().hex,execute=execute,started_ns=self.now(),actions=[],views=[],config=config,physical_stop_confirmed=False,motion_ready=False,grasp_ready=False)
        self.ledger=ScanLedger()
        try:
            self.events=(out/'events.jsonl').open('w')
        except OSError as error:
            self.events=None
            print(f'事件日志 {out}: {error}', file=sys.stderr)
        if not self.params.wait_for_service(timeout_sec=5):
            raise RuntimeError('arm parameters unavailable')
        names=['tolerances.stationary_rad_s','tolerances.dwell_s','feedback.freshness_s',
               'reference.max_feedback_gap_s','checkpoint.stopped_dwell_s']
        future=self.params.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(self.n,future,timeout_sec=5)
        if not future.done() or future.result() is None:
            raise RuntimeError('arm stationary parameters unavailable')
        values=future.result().values
        if len(values)!=len(names) or any(value.type!=3 for value in values):
            raise RuntimeError('arm stationary parameters unavailable: '+', '.join(names))
        (self.stationary_rad_s,self.dwell_s,self.feedback_freshness_s,
         self.max_feedback_gap_s,self.checkpoint_dwell_s) = [value.double_value for value in values]

    def now(self):return self.n.get_clock().now().nanoseconds
    def receive(self,kind,m):
        cache=getattr(self,kind);cache[stamp(m)]=m
        while len(cache)>150:del cache[min(cache)]
    def receive_scene(self,m):
        r=json.loads(m.data)
        self.scene.append(r)
    def log_event(self, event, *, level='info', **details):
        # Full task records stay in runs; diagnostics carry only scalar context.
        context = {key: value for key, value in details.items()
                   if value is None or isinstance(value, (str, int, float, bool))}
        context.update(task_id=self.report['scan_id'], run_dir=str(self.out))
        message = event+' '+json.dumps(context, ensure_ascii=False, separators=(',', ':'))
        logger = self.n.get_logger()
        if level == 'error':
            logger.error(message)
        else:
            logger.info(message)

    def phase(self,phase,**kw):
        data=dict(scan_id=self.report['scan_id'],stamp_ns=self.now(),phase=phase,**kw)
        wire=json.dumps(data)
        self.write_event(wire)
        self.pub.publish(String(data=wire))
        self.log_event(phase, level='error' if phase=='FAULT' else 'info', **kw)
    def write_event(self, wire):
        if self.events is not None:
            try:
                self.events.write(wire+'\n')
                self.events.flush()
            except OSError as error:
                print(f'事件日志 {self.out}: {error}', file=sys.stderr)

    def close_events(self):
        if self.events is not None:
            try:
                self.events.close()
            except OSError as error:
                print(f'事件日志 {self.out}: {error}', file=sys.stderr)

    def spin(self,check_abort=True):
        rclpy.spin_once(self.n,timeout_sec=.005)
        if check_abort and self.abort:raise RuntimeError('operator interrupted')
    def wait(self,f,seconds,monitor=False,check_abort=True):
        deadline=time.monotonic()+seconds
        while not f.done() and time.monotonic()<deadline:
            self.spin(check_abort)
            if monitor:
                s,j=self.pair()
                if not (0<=(self.now()-stamp(s))*1e-9<=1. and s.feedback_fresh and s.reference_valid and not s.simulated and s.controller_mode in (5,7)):
                    raise RuntimeError('motion feedback/reference invalid')
        if not f.done():raise TimeoutError('ROS operation timeout')
        return f.result()
    def pair(self):
        common=self.arm.keys()&self.joint.keys()
        if not common:raise RuntimeError('paired arm feedback unavailable')
        t=max(common);return self.arm[t],self.joint[t]
    def stationary_at(self, state, joint, modes=(5,), require_reference=True):
        return (state.feedback_fresh and (state.reference_valid or not require_reference)
                and not state.simulated and not state.busy and state.controller_mode in modes
                and len(joint.velocity)==6 and all(math.isfinite(v) for v in joint.velocity)
                and max(map(abs,joint.velocity))<=self.stationary_rad_s)

    def stationary_sample(self, modes=(5,), require_reference=True):
        # 驱动反馈失效时清零停稳；超过驱动历史间隔或参考无效才终止。
        if not self.arm:
            return None
        latest=self.arm[max(self.arm)]
        if require_reference and not latest.reference_valid:
            raise RuntimeError('arm reference invalid; recovery required')
        if latest.simulated:
            raise RuntimeError('simulated arm feedback')
        if stamp(latest)<=0:
            return None
        age=(self.now()-stamp(latest))*1e-9
        if age>self.max_feedback_gap_s:
            raise RuntimeError('arm feedback lost beyond reference.max_feedback_gap_s')
        if (not latest.feedback_fresh or age>self.feedback_freshness_s
                or latest.busy or latest.controller_mode not in modes):
            return None
        common=self.arm.keys()&self.joint.keys()
        if not common:
            return None
        t=max(common)
        if (self.now()-t)*1e-9>self.max_feedback_gap_s:
            raise RuntimeError('paired arm feedback lost beyond reference.max_feedback_gap_s')
        if (self.now()-t)*1e-9>self.feedback_freshness_s:
            return None
        state,joint=self.arm[t],self.joint[t]
        previous=self.stationary_checked_ns
        self.stationary_checked_ns=t
        if previous is not None:
            for tick in sorted(x for x in common if previous<x<=t):
                if (tick-previous)*1e-9>self.feedback_freshness_s:
                    return None
                if not self.stationary_at(self.arm[tick],self.joint[tick],modes,require_reference):
                    return None
                previous=tick
        if self.stationary_at(state,joint,modes,require_reference):
            return state,joint

    def stopped(self,timeout=12,check_abort=True,history_start_ns=None, *,
                modes=(5,),require_reference=True,dwell_s=None):
        deadline=time.monotonic()+timeout
        entered_ns=self.now()
        previous=history_start_ns-1 if history_start_ns is not None else entered_ns-1
        start=None
        dwell_ns=(max(STATIONARY_SETTLE_NS,self.dwell_s*1e9)
                  if dwell_s is None else dwell_s*1e9)
        while time.monotonic()<deadline:
            self.spin(check_abort)
            sample=self.stationary_sample(modes,require_reference)
            common=self.arm.keys()&self.joint.keys()
            for t in sorted(t for t in common if t>previous):
                state,joint=self.arm[t],self.joint[t]
                if (t-previous)*1e-9>self.feedback_freshness_s:
                    start=None
                if not self.stationary_at(state,joint,modes,require_reference):
                    start=None
                elif start is None:
                    start=t
                previous=t
            if sample is None:
                start=None
                continue
            state,joint=sample
            t=stamp(state)
            if start is not None and t==previous and t-start>=dwell_ns:
                self.report['physical_stop_confirmed']=True
                if history_start_ns is not None:
                    self.report.setdefault('stationary_waits',[]).append(dict(
                        entered_ns=entered_ns,qualified_start_ns=start,last_stamp_ns=t,
                        waited_s=(self.now()-entered_ns)*1e-9,reused_history=start<entered_ns))
                return state,joint,t
        self.report['physical_stop_confirmed']=False
        raise StationaryTimeout('fresh measured stationary interval unavailable: continuous stationary conditions not satisfied')

    def check_parameters(self):
        if not self.params.wait_for_service(timeout_sec=5):
            raise RuntimeError('arm parameters unavailable')
        req=GetParameters.Request(names=['approach_clearance_m'])
        values=self.wait(self.params.call_async(req),5).values
        if values[0].type!=3:
            raise RuntimeError('approach_clearance_m unavailable')
        self.approach_clearance_m=values[0].double_value

    def target_position(self, operation, tcp_m):
        """按期望 TCP 终点反算 Action 目标。驱动只在预抓和撤离时加上竖直间隙。"""
        target = list(tcp_m)
        if operation in ('PREGRASP', 'RETREAT'):
            target[2] -= self.approach_clearance_m
        return target

    def action(self,view,plan):
        if not self.report['physical_stop_confirmed']:
            self.stopped()
        deadline=time.monotonic()+3
        if self.stationary_sample() is None:
            self.stopped(timeout=max(0.,deadline-time.monotonic()))
        self.check_parameters()
        client=self.client
        if view['id']!='home' and 'min_tcp_z_m' in self.c:
            from chess_robot_interface.action import MoveArmGuarded
            client=self.guarded_scan_client
            g=MoveArmGuarded.Goal()
            g.min_tcp_z_m=self.c['min_tcp_z_m']
        else:
            g=MoveArm.Goal()
        g.operation=g.HOME if view['id']=='home' else g.PREGRASP;g.profile=self.c['profile'];g.plan_only=plan;g.target.header.frame_id='base_link';g.target.header.stamp=self.n.get_clock().now().to_msg()
        if view['id']!='home':
            p=self.target_position('PREGRASP', view['tcp_position_m'])
            g.target.pose.position.x,g.target.pose.position.y,g.target.pose.position.z=p
            g.target.pose.orientation.x,g.target.pose.orientation.y,g.target.pose.orientation.z,g.target.pose.orientation.w=view['tcp_quaternion_xyzw']
        self.phase('PLAN' if plan else 'MOVE',view_id=view['id'])
        # Parameter checks and logging can outlive the first stopped sample.
        # The embedded scanner's spin also rechecks its owner's gripper and abort.
        self.spin()
        if self.stationary_sample() is None:
            self.stopped(timeout=max(0.,deadline-time.monotonic()))
        self.pending=client.send_goal_async(g);self.goal=self.wait(self.pending,8);self.pending=None
        if not self.goal.accepted:
            raise RuntimeError('arm rejected goal')
        self.terminal=self.goal.get_result_async()
        if not plan:self.report['physical_stop_confirmed']=False
        reply=self.wait(self.terminal,60,monitor=not plan)
        self.report['actions'].append(dict(view_id=view['id'],plan_only=plan,status=reply.status,result=convert(reply.result)))
        if not (reply.status==4 and reply.result.code==(0 if plan else 1) and reply.result.executed==(not plan)):
            raise RuntimeError(reply.result.detail)
        if not plan:
            self.arrived_monotonic=time.monotonic()
            self.arrived_ns=self.now()
            if not reply.result.final_tcp_valid:
                raise RuntimeError('invalid measured final TCP')
            s,j,t=self.stopped()
            if view['id']!='home' and np.linalg.norm(position(s)-view['tcp_position_m'])>.001:
                raise RuntimeError('measured scan view position differs by more than 1 mm')
        self.goal=self.terminal=None
        write(self.out/'run-progress.json',self.report)
    def collect(self,view,attempt=0):
        s,j=self.pair();start=max(self.arrived_ns,stamp(s));self.phase('COLLECT',view_id=view['id'])
        fresh_mode=self.c.get('sampling_mode')=='proposed_wait_fresh_after_stop'
        coarse=fresh_mode or self.c.get('sampling_mode')=='coarse_one_second'
        if fresh_mode:
            deadline=self.arrived_monotonic+self.c['view_deadline_s']
        else:deadline=self.arrived_monotonic+self.c['point_stop_s'] if coarse else time.monotonic()+self.c['collection_s']
        self.collection_deadline=deadline
        if fresh_mode and attempt:
            # 重采沿用本次截止时间，先重新证明连续停稳，不拼接旧窗口。
            s,j,t=self.stopped(timeout=max(0.,deadline-time.monotonic()))
            start=max(start,t)
        self.scene.clear();frames=[];seen=set();generation=None;identity=None;source_generation=None;rejected={};frame_current=False
        stationary_failure=None
        require_targets=fresh_mode and self.c.get('require_target_confirmation',True)
        confirmation=ViewTargetConfirmation(self.c.get('min_confirmed_target_frames',3),self.c.get('confirmed_target_hold_s',1.) if require_targets else 0.)
        stem=view['id']+('-retry'+str(attempt) if attempt else '')
        with (self.out/(stem+'-scene.jsonl')).open('w') as stream:
            while time.monotonic()<deadline:
                self.spin()
                sample=self.stationary_sample()
                if self.arm:
                    current=self.arm[max(self.arm)]
                    if current.feedback_fresh and np.linalg.norm(position(current)-view['tcp_position_m'])>.001:
                        raise RuntimeError('view moved during collection')
                if sample is None:
                    # 短暂失去停稳资格只丢弃当前窗口，沿用原截止时间。
                    frames.clear()
                    self.scene.clear()
                    frame_current=False
                    generation=None
                    confirmation=ViewTargetConfirmation(self.c.get('min_confirmed_target_frames',3),self.c.get('confirmed_target_hold_s',1.) if require_targets else 0.)
                    self.report['physical_stop_confirmed']=False
                    try:
                        _,_,start=self.stopped(timeout=max(0.,deadline-time.monotonic()))
                    except StationaryTimeout as error:
                        if not fresh_mode:
                            raise
                        stationary_failure=str(error)
                        break
                    continue
                while self.scene:
                    r=self.scene.popleft();t=r['stamp_ns'];key=tuple(r.get('rgbd_frame_key') or [r.get('source_epoch'),r.get('sequence'),t])
                    if key in seen or t<start:continue
                    seen.add(key)
                    reason=None
                    if not (r.get('detection_valid') and r.get('base_transform_valid') and r.get('full_scene_coverage') and 0<=(self.now()-t)*1e-9<=.5):reason=r.get('base_transform_reason','unqualified scene frame')
                    if not reason:
                        g=(r['stationary_generation'],r['controller_epoch'],r['track_namespace'])
                        ident=json.dumps(dict(identity=r.get('identity'),K=r.get('source_K')),sort_keys=True)
                        if generation is None:
                            generation=g
                        if identity is None:
                            identity=ident
                            source_generation=g[1:]
                        if ident!=identity or g[1:]!=source_generation:
                            raise RuntimeError('scene epoch/configuration changed within view')
                        if g!=generation:
                            # 停稳区间重新开始：丢弃本窗口已收帧，按新区间重新累计，沿用原截止时间。
                            generation=g;frames=[];frame_current=False
                            confirmation=ViewTargetConfirmation(self.c.get('min_confirmed_target_frames',3),self.c.get('confirmed_target_hold_s',1.) if require_targets else 0.)
                        frames.append(r);stream.write(json.dumps(r,ensure_ascii=False)+'\n');confirmation.observe(r,time.monotonic());frame_current=True
                    else:
                        rejected[reason]=rejected.get(reason,0)+1;confirmation.reject('scene frame rejected: '+reason);frame_current=False
                if fresh_mode and time.monotonic()-self.arrived_monotonic>=self.c['minimum_stop_s'] and len(frames)>=self.c['min_fresh_qualified_frames'] and frame_current and (self.now()-frames[-1]['stamp_ns'])*1e-9<=.5 and (not require_targets or confirmation.status()['requirement_met']):break
        if not coarse:
            if not (frames and len(frames)>=20 and (frames[-1]['stamp_ns']-frames[0]['stamp_ns'])*1e-9>=2):
                raise RuntimeError('not enough independent qualified scene frames')
        v=self.ledger.summarize_view(view,frames);v.update(rejected_frames=rejected,stationary_generation=generation,source_identity=json.loads(identity) if identity else None,footprint_ls_m=view['footprint_ls_m'],all_pixels_validated=False,sampling_mode=self.c.get('sampling_mode','stable_window'),arrival_ns=self.arrived_ns,point_stop_elapsed_s=time.monotonic()-self.arrived_monotonic)
        if coarse:
            v['observation_state']='coarse_only_requires_reconfirmation'
            if not frames:v['coverage_state']='SEEN_UNRESOLVED_NO_QUALIFIED_FRAMES'
        frame_qualified=not fresh_mode or (len(frames)>=self.c['min_fresh_qualified_frames'] and frame_current and (self.now()-frames[-1]['stamp_ns'])*1e-9<=.5)
        target_status=confirmation.status()
        qualified=frame_qualified and (not require_targets or target_status['requirement_met'])
        for target in v['targets']:
            target['attempt']=attempt  # 同一视点重采的目标与首采区分，供跨视点合并判重。
        v.update(attempt=attempt,sampling_requirement_met=qualified,frame_sampling_requirement_met=frame_qualified,
                 require_target_confirmation=require_targets,target_confirmation=target_status)
        if stationary_failure is not None:
            v['stationary_window_failure']=dict(reason=stationary_failure)
        if not frame_qualified:v['coverage_state']='SEEN_UNRESOLVED_INSUFFICIENT_QUALIFIED_FRAMES'
        elif require_targets and not target_status['requirement_met']:v['coverage_state']='SEEN_UNRESOLVED_TARGET_CONFIRMATION_TIMEOUT'
        self.report['views'].append(v);write(self.out/(stem+'-summary.json'),v)
        self.phase('VIEW_RECORDED',view_id=view['id'],frames=len(frames),candidate_hypotheses=len(v['targets']),unlocated_observations=len(v['unlocated_observations']))
        return qualified
    def cancel_owned(self):
        if self.pending is not None:
            try:self.goal=self.wait(self.pending,8,check_abort=False)
            except Exception as e:self.report['acceptance_unknown']=str(e)
        if self.goal is not None and self.goal.accepted and self.execute:
            try:
                self.report['cancel_response']=convert(self.wait(self.goal.cancel_goal_async(),5,check_abort=False))
                if self.terminal is None:self.terminal=self.goal.get_result_async()
                reply=self.wait(self.terminal,10,check_abort=False)
                self.report['terminal_after_cancel']=dict(status=reply.status,result=convert(reply.result))
            except Exception as e:self.report['cancel_error']=str(e)
        try:self.stopped(check_abort=False)
        except Exception as e:self.report['physical_stop_confirmed']=False;self.report['stop_error']=str(e)
    def run(self):
        try:
            self.phase('PRECHECK')
            views=ordered_scan_views(self.c)
            if not self.client.wait_for_server(timeout_sec=5):
                raise RuntimeError('arm action unavailable')
            if 'min_tcp_z_m' in self.c:
                from chess_robot_interface.action import MoveArmGuarded
                self.guarded_scan_client=ActionClient(self.n,MoveArmGuarded,'/arm/move_guarded')
                if not self.guarded_scan_client.wait_for_server(timeout_sec=5):
                    raise RuntimeError('guarded scan requires /arm/move_guarded')
            self.stopped();self.check_parameters()
            # Require live camera/scene before initiating any physical motion.
            deadline=time.monotonic()+5
            while time.monotonic()<deadline:
                self.spin()
                if self.scene and self.scene[-1].get('base_transform_valid') and 0<=(self.now()-self.scene[-1]['stamp_ns'])*1e-9<=.5:break
            else:raise RuntimeError('fresh qualified scene unavailable')
            initial=[dict(id='home')] if self.c.get('initial_home',True) else []
            for v in initial+views:
                self.action(v,not self.execute)
                if self.execute:
                    if v['id']!='home':
                        qualified=self.collect(v)
                        if not qualified and self.c.get('extra_rescan_per_missing_view',0):
                            self.phase('RETRY_VIEW',view_id=v['id'])
                            self.arrived_monotonic=time.monotonic();self.arrived_ns=self.now()
                            self.collect(v,attempt=1)
            self.phase('RETURN_HOME')
            self.action(dict(id='home'),not self.execute)
            self.report['returned_home']=bool(self.execute)
            self.report['status']='PARTIAL' if self.execute else 'PLAN_READY'
            self.report['completion_reason']='finite scan sequence completed; physical coverage/identity not fully verified' if self.execute else 'current-start plans only; no movement'
            self.phase(self.report['status'])
        except BaseException as e:
            self.report['status']='FAULT';self.report['error']=str(e)
            try:
                self.phase('FAULT',reason=str(e))
            except Exception as log_error:
                self.report['fault_log_error']=str(log_error)
            finally:
                self.cancel_owned()
        finally:
            self.report.update(ended_ns=self.now(),target_hypotheses=self.ledger.targets,unique_physical_target_count=None,physical_coverage_fraction=None)
            write(self.out/'scan-result.json',self.report)
            self.result_pub.publish(String(data=json.dumps(dict(scan_id=self.report['scan_id'],status=self.report['status'],result_file=str(self.out/'scan-result.json'),motion_ready=False,grasp_ready=False))))
            self.close_events()
            self.client.destroy()
            if hasattr(self,'guarded_scan_client'):
                self.guarded_scan_client.destroy()
            self.n.destroy_node()
        return self.report['status']!='FAULT'

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',required=True);p.add_argument('--output',required=True);p.add_argument('--execute',action='store_true');a=p.parse_args()
    config=json.loads(Path(a.config).read_text());out=Path(a.output);out.mkdir(parents=False,exist_ok=False);write(out/'config.json',config)
    rclpy.init();controller=Controller(config,out,a.execute)
    signal.signal(signal.SIGINT,lambda *_:setattr(controller,'abort',True));signal.signal(signal.SIGTERM,lambda *_:setattr(controller,'abort',True))
    okay=controller.run();rclpy.shutdown();raise SystemExit(0 if okay else 1)
if __name__=='__main__':main()
