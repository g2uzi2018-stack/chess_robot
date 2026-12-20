#!/usr/bin/env python3
"""Installed demo startup: trusted arm reference -> gripper initialization -> Home."""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import rclpy
from rclpy.parameter import parameter_value_to_python
import yaml
from chess_robot_interface.srv import InitializeReference, RestoreCheckpoint
from chess_robot_tasks.ros_io import RealIO,GetParameters,MoveGripper,convert,position,stamp,write


def stage(io, name, **details):
    io.report['startup_stage']=name
    io.log_event(name, **details)


def wait_stationary_for_recovery(io):
    state,_,_=io.stopped(timeout=15,modes=(4,5),require_reference=False,
                         dwell_s=io.checkpoint_dwell_s)
    return state


def restore_arm_reference(io, attested):
    stage(io,'WAIT_ARM_STATIONARY')
    state=wait_stationary_for_recovery(io)
    if state.reference_valid and state.controller_mode==5:
        stage(io,'REFERENCE_ALREADY_VALID')
        return
    stage(io,'RESTORE_ARM_REFERENCE')
    if not attested:
        raise RuntimeError('启动恢复需要确认停机期间没有手动拖动、碰撞或其他未观测运动；确认后在启动命令末尾加 --no-unobserved-motion')
    client=io.n.create_client(RestoreCheckpoint,'/arm/restore_checkpoint')
    try:
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError('机械臂检查点恢复服务未启动')
        request=RestoreCheckpoint.Request();request.no_unobserved_motion=True
        reply=io.wait(client.call_async(request),15)
        io.report['reference_restore']=dict(success=reply.success,detail=reply.detail)
        if not reply.success:
            raise RuntimeError('可信参考恢复失败：'+reply.detail+'。未初始化夹爪、未启动业务；需要完整历史恢复或正式现场参考重建，重复启动不能修复此记录')
        enabled=wait_stationary_for_recovery(io)
        if enabled.controller_mode!=5:
            raise RuntimeError('可信参考已恢复，但机械臂仍禁用；使能结果：'+reply.detail)
        stage(io,'REFERENCE_RESTORED',detail=reply.detail)
    finally:
        io.n.destroy_client(client)


def fresh_gripper(io):
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
        io.spin()
        g=io.gripper
        if (g is not None and not g.simulated and g.connected and g.feedback_valid
                and g.commands_enabled and not g.busy
                and 0<=g.feedback_age_sec and 0<=(io.now()-stamp(g))*1e-9<=.2
                and g.feedback_age_sec+(io.now()-stamp(g))*1e-9<=io.gripper_freshness):
            return g
    raise RuntimeError('夹爪没有新鲜、有效、空闲反馈；未发送初始化命令')


def initialize_gripper(io):
    stage(io,'CHECK_GRIPPER')
    g=fresh_gripper(io)
    if g.object_detected or g.object_dropped:
        raise RuntimeError('夹爪持物或报告掉落，需要检查现场；不会自动张爪或重新初始化')
    if g.initialization==1:
        stage(io,'GRIPPER_ALREADY_INITIALIZED')
        return
    if g.initialization!=0:
        raise RuntimeError('夹爪初始化状态不允许新请求：'+str(g.initialization))
    # 用户启动声明包含夹爪无物体、手已移开。只发送一次初始化，不自动重试。
    stage(io,'INITIALIZE_GRIPPER')
    if not io.grip_client.wait_for_server(timeout_sec=5):
        raise RuntimeError('夹爪 Action 服务未启动')
    goal=MoveGripper.Goal()
    goal.operation=goal.INITIALIZE;goal.position_raw=1000
    goal.force_percent=io.demo['force_percent'];goal.require_contact=False;goal.timeout_sec=15.
    io.grip_pending=io.grip_client.send_goal_async(goal)
    io.grip_goal=io.wait(io.grip_pending,8);io.grip_pending=None
    if not io.grip_goal.accepted:
        raise RuntimeError('夹爪拒绝初始化请求；未重试')
    io.grip_terminal=io.grip_goal.get_result_async()
    reply=io.wait(io.grip_terminal,20,monitor=True)
    io.report['gripper_actions'].append(dict(operation='INITIALIZE',status=reply.status,result=convert(reply.result)))
    result=reply.result;g=result.final_state
    if not (reply.status==4 and result.code==0 and not result.simulated
            and not g.simulated and g.connected and g.feedback_valid and g.commands_enabled
            and g.initialization==1 and not g.busy
            and not g.object_detected and not g.object_dropped):
        raise RuntimeError('夹爪初始化未得到有效完成反馈：'+result.detail+'；不会自动重试')
    io.receive_gripper(g)
    io.grip_goal=io.grip_terminal=None
    stage(io,'GRIPPER_INITIALIZED')


def home_error(joints, target):
    if len(joints) != 6 or len(target) != 6 or not all(math.isfinite(x) for x in (*joints,*target)):
        raise ValueError('Home 需要六轴有效角度')
    return max(abs(a-b) for a,b in zip(joints,target))


def force_row_home(io):
    from chess_robot_tasks import dev_site
    stage(io,'FORCE_HOME_PRECHECK')
    reference = yaml.safe_load(Path(dev_site.DEV_TWIST_REFERENCE).read_text())['chess_robot_arm']['ros__parameters']['reference']['joint_positions_rad']
    tolerance = io.demo['home_joint_tolerance_rad']
    if home_error(io.home_joints,reference) > tolerance:
        raise RuntimeError('当前 Home 与开发零扭标定不匹配，无法用于本模式')
    io.read_gripper_policy()
    def inspect_start():
        state = wait_stationary_for_recovery(io)
        joints = list(io.joint[stamp(state)].position)
        grip = fresh_gripper(io)
        if state.phase == 'FAULT' or grip.object_detected or grip.object_dropped:
            raise RuntimeError('停机故障、持物或掉落须先现场处理')
        move_needed = home_error(joints,io.home_joints) > tolerance
        io.report['force_home'] = dict(start_joints_rad=joints,start_mode=state.controller_mode,
                                       previous_reference_valid=state.reference_valid,
                                       previous_total_twist_rad=state.total_twist_rad,
                                       direct_move_needed=move_needed,operator_supervised=True)
        stage(io,'FORCE_CONTROLLER_HOME',direct_move_needed=move_needed)
        return move_needed
    dev_site.direct_row_home(io.out.resolve(),inspect_start,io.spin)
    io.arm.clear()
    io.joint.clear()
    state = wait_stationary_for_recovery(io)
    measured = list(io.joint[stamp(state)].position)
    error = home_error(measured,io.home_joints)
    if state.controller_mode != 5 or error > tolerance or home_error(measured,reference) > tolerance:
        raise RuntimeError(f'直接回程后反馈不能确认正式 Home，最大关节偏差 {error:.6f} rad')
    stage(io,'INITIALIZE_AT_VERIFIED_HOME',max_joint_error_rad=error)
    client = io.n.create_client(InitializeReference,'/arm/initialize_reference')
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('新参考初始化服务未就绪')
        reply = io.wait(client.call_async(InitializeReference.Request()),8)
        if not reply.success:
            raise RuntimeError('Home 参考初始化失败：'+reply.detail)
    finally:
        io.n.destroy_client(client)
    wait_shutdown_ready(io)
    io.report['force_home'].update(home_joints_rad=measured,max_joint_error_rad=error,
                                   initialized=True,reference_valid=True)
    stage(io,'FORCE_HOME_REFERENCE_READY',max_joint_error_rad=error)


def prepare_devices(io, attested, force=False):
    if force:
        force_row_home(io)
    else:
        restore_arm_reference(io,attested)
    stage(io,'VERIFY_ARM_READY')
    io.stopped()
    io.check_parameters()
    io.read_gripper_policy()
    initialize_gripper(io)
    io.startup_precheck(io.demo)
    if io.gripper_state(idle=True).object_detected:
        raise RuntimeError('夹爪仍检测到物体；不执行新业务')
    if io.gripper.position_raw<995:
        io.leave_contact_region()
        stage(io,'OPEN_EMPTY_GRIPPER')
        io.open_empty()
    _,joint,_=io.stopped()
    if max(abs(a-b) for a,b in zip(joint.position,io.home_joints))>io.demo['home_joint_tolerance_rad']:
        stage(io,'RETURN_HOME')
        io.home()
    stage(io,'DEVICES_READY_HOME_EMPTY')


def report_speeds(io):
    names=['profiles.names','profiles.roundtrip_low.speed_rad_s','profiles.table_contact.speed_rad_s',
           'profiles.roundtrip_low.acceleration_rad_s2','profiles.table_contact.acceleration_rad_s2',
           'servo.ack_timeout_s','servo.max_pending','servo.aheadtime','servo.gain',
           'servo.command_time_s','sampling.period_s']
    request=GetParameters.Request();request.names=names
    values=io.wait(io.params.call_async(request),5).values
    actual={name:parameter_value_to_python(value) for name,value in zip(request.names,values)}
    io.report['profiles']={k:v for k,v in actual.items() if k.startswith('profiles.')}
    io.report['servo']={k:v for k,v in actual.items() if k.startswith(('servo.','sampling.'))}
    io.log_event('ACTIVE_MOTION_PARAMETERS', **actual)


def wait_shutdown_ready(io):
    state,_,_=io.stopped(timeout=5,modes=(4,5),dwell_s=io.checkpoint_dwell_s)
    if state.phase!='IDLE':
        raise RuntimeError('机械臂尚未进入空闲状态：'+state.phase)
    stage(io,'ARM_STOPPED',reference_valid=state.reference_valid,phase=state.phase,busy=state.busy,
          feedback_fresh=state.feedback_fresh,controller_mode=state.controller_mode,diagnostic=state.diagnostic)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('prepare','before-restart','vertical'))
    parser.add_argument('--force',action='store_true',help='由开发版任务监督执行独立回程并重建参考')
    parser.add_argument('--no-unobserved-motion',action='store_true',
                        help='确认停机或断电期间没有手动拖动、碰撞等未观测运动')
    args=parser.parse_args()
    if args.force and args.mode!='prepare':
        parser.error('--force is only supported by preparation')
    config=json.loads(Path('config/pick/demo.row.live.json').read_text())
    out=Path('runs')/('demo_startup_'+str(time.time_ns()));out.mkdir()
    rclpy.init();io=RealIO(config,out)
    signal.signal(signal.SIGINT,lambda *_:setattr(io,'abort',True))
    signal.signal(signal.SIGTERM,lambda *_:setattr(io,'abort',True))
    code=0
    try:
        prepare_devices(io,args.no_unobserved_motion,args.force)
        if args.mode=='before-restart':
            wait_shutdown_ready(io)
            stage(io,'READY_FOR_CONTROLLED_RESTART')
        else:
            try:
                report_speeds(io)
            except (RuntimeError, TimeoutError) as error:
                io.log_event('ACTIVE_MOTION_PARAMETERS_UNAVAILABLE', detail=str(error))
            io.log_event('READY_HOME_EMPTY', report=str(out/'startup-result.json'))
        if args.mode=='vertical':
            state,_=io.pair();start=position(state).tolist();target=[start[0],start[1],.14]
            for operation,point in (('DESCEND',target),('RETREAT',start)):
                begin=time.monotonic()
                io.arm_request(operation,point,False)
                io.log_event(operation+'_COMPLETED', duration_s=round(time.monotonic()-begin,3))
            io.home()
        io.report['status']='READY' if args.mode!='vertical' else 'EMPTY_VERTICAL_RETURNED_HOME'
    except Exception as error:
        code=2
        io.report.update(status='STARTUP_BLOCKED',error=str(error))
        if any(value is not None for value in (io.goal,io.pending,io.grip_goal,io.grip_pending)):
            io.halt('unknown')
        io.log_event('STARTUP_BLOCKED', level='error', stage=io.report.get('startup_stage'),
                     reason=str(error), report=str(out/'startup-result.json'))
    finally:
        io.report.update(arm_latest=convert(io.arm[max(io.arm)]) if io.arm else None,
                         gripper_latest=convert(io.gripper) if io.gripper else None,
                         no_unobserved_motion_attested=args.no_unobserved_motion)
        write(out/'startup-result.json',io.report)
        io.close();rclpy.shutdown()
    return code


if __name__=='__main__':
    raise SystemExit(main())
