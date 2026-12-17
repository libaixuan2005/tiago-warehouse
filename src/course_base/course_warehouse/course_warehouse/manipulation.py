"""Collision-aware arm transport in the shared warehouse, with explicit grasp model."""
import math
import time
import numpy as np
from std_srvs.srv import SetBool
from std_msgs.msg import String
from moveit_msgs.action import ExecuteTrajectory,MoveGroup
from moveit_msgs.msg import Constraints,JointConstraint,PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene,GetPositionIK,GetStateValidity
from course_tiago.manipulation import Manipulator,box,pose_of
from .description import HOME


def static_boxes(cfg):
    result=[];dx,dy,dz=cfg['table_size'];h=cfg['table_height']
    for name,(x,y) in [*cfg['shelves'].items(),*cfg['packing'].items()]:
        result.append((name+'_deck',(x,y,h-dz/2),(dx,dy,dz)))
        for i,(sx,sy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
            height=1.65 if name.startswith('shelf') else h-dz
            result.append((name+f'_post_{i}',(x+sx*(dx/2-.04),y+sy*(dy/2-.04),height/2),(.04,.04,height)))
        if name.startswith('shelf'):
            result.extend([(name+'_bottom',(x,y,.20),(dx,dy,.035)),
              (name+'_upper',(x,y,1.63),(dx,dy,.035)),
              (name+'_back',(x+dx/2-.012,y,.82),(.024,dy,1.64))])
    result.extend([(name,xyz,size) for name,xyz,size in [
      ('wall_n',(-.65,3.75,.5),(7.5,.06,1.)),('wall_s',(-.65,-3.75,.5),(7.5,.06,1.)),
      ('wall_w',(-4.25,0,.5),(.06,7.5,1.)),('wall_e',(2.95,0,.5),(.06,7.5,1.))]])
    return result


class WarehouseArm(Manipulator):
    # Body-relative targets keep the payload close to the base. The old single
    # world-aligned pose could put the elbow against the tilted camera/head.
    CARRY_OFFSETS=((.35,.10,1.18),(.35,0.,1.10),(.30,.20,1.10))

    def __init__(self,io,cfg,peers):
        super().__init__(io);self.cfg=cfg;self.peers=peers;self.grasp_state='released'
        self.sub=io.create_subscription(String,'/grasp_state',lambda m:setattr(self,'grasp_state',m.data),10)

    def sync_scene(self,inventory,attached=None):
        objects=[box(name,xyz,size) for name,xyz,size in static_boxes(self.cfg)]
        for item in inventory:
            if item['id']!=attached and item.get('state','available') not in ['held','failed_held']:
                objects.append(box(item['id'],item['position'],self.cfg['item_dimensions'][item['class']]))
        for name,peer in self.peers.items():
            if name!=self.io.robot and peer.map_pose is not None:
                p=peer.map_pose.pose.pose.position
                objects.append(box('peer_'+name,(p.x,p.y,.7),(.7,.7,1.4)))
        self.apply(objects)

    def approach_path(self,target,event):
        try:self.cartesian(target)
        except RuntimeError as exc:
            if not str(exc).startswith('Cartesian path incomplete:'):raise
            # An incomplete Cartesian path has not been executed. Request a
            # complete collision-checked joint-space path to the same pose.
            event('CARTESIAN_FALLBACK',reason=str(exc))
            self.move(target)

    def joint_goal(self,positions,plan_only=False):
        goal=MoveGroup.Goal();req=goal.request
        req.group_name='arm_torso';req.pipeline_id='ompl';req.planner_id='RRTConnectkConfigDefault'
        req.num_planning_attempts=5;req.allowed_planning_time=8.
        req.max_velocity_scaling_factor=.25;req.max_acceleration_scaling_factor=.25
        req.start_state.is_diff=True
        constraints=Constraints()
        constraints.joint_constraints=[JointConstraint(joint_name=name,position=float(value),
          tolerance_above=.005 if name=='torso_lift_joint' else .01,
          tolerance_below=.005 if name=='torso_lift_joint' else .01,weight=1.)
          for name,value in positions.items()]
        req.goal_constraints=[constraints]
        goal.planning_options.plan_only=plan_only
        goal.planning_options.planning_scene_diff.is_diff=True
        goal.planning_options.planning_scene_diff.robot_state.is_diff=True
        goal.planning_options.replan=True;goal.planning_options.replan_attempts=2
        return goal

    def stow(self):
        # A new order must observe with the camera clear and drive with a compact
        # arm. Use collision-checked joint-space planning, not direct interpolation.
        positions={f'arm_{i}_joint':value for i,value in enumerate(HOME,1)}
        positions['torso_lift_joint']=.15
        goal=self.joint_goal(positions)
        result=self.io.action(MoveGroup,'/move_action',goal)
        if result.error_code.val!=1:raise RuntimeError(f'MoveIt arm stow failed: {result.error_code.val}')

    def move_to_carry(self,event):
        base=self.io.transform('course_map','base_footprint')
        yaw=base.M.GetRPY()[2];rejected=[]
        scene_request=GetPlanningScene.Request()
        scene_request.components.components=(PlanningSceneComponents.ROBOT_STATE|
          PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        state=self.io.call(GetPlanningScene,'/get_planning_scene',scene_request).scene.robot_state
        for index,(dx,dy,height) in enumerate(self.CARRY_OFFSETS):
            xyz=(base.p.x()+math.cos(yaw)*dx-math.sin(yaw)*dy,
                 base.p.y()+math.sin(yaw)*dx+math.cos(yaw)*dy,height)
            target=self.target(xyz,yaw=yaw+math.pi/2)
            request=GetPositionIK.Request();ik=request.ik_request
            ik.group_name='arm_torso';ik.ik_link_name='gripper_link'
            ik.robot_state=state;ik.avoid_collisions=True;ik.timeout.sec=2
            ik.pose_stamped.header.frame_id='course_map'
            ik.pose_stamped.pose=pose_of(target)
            inverse=self.io.call(GetPositionIK,'/compute_ik',request)
            reason=None
            if inverse.error_code.val!=1:
                reason=f'Collision-aware IK failed: {inverse.error_code.val}'
            else:
                validity=GetStateValidity.Request()
                validity.group_name='arm_torso';validity.robot_state=inverse.solution
                valid=self.io.call(GetStateValidity,'/check_state_validity',validity)
                if not valid.valid:reason='IK state failed collision/constraint validation'
            if reason is None:
                joints=dict(zip(inverse.solution.joint_state.name,inverse.solution.joint_state.position))
                names=[f'arm_{i}_joint' for i in range(1,8)]+['torso_lift_joint']
                positions={name:joints[name] for name in names}
                event('CARRY_PLAN',candidate=index,target=list(xyz))
                plan=self.io.action(MoveGroup,'/move_action',self.joint_goal(positions,plan_only=True))
                if plan.error_code.val!=1:
                    reason=f'Full carry path planning failed: {plan.error_code.val}'
                elif not plan.planned_trajectory.joint_trajectory.points:
                    reason='Carry planner returned an empty trajectory'
            if reason is not None:
                rejected.append({'candidate':index,'reason':reason})
                event('CARRY_CANDIDATE_REJECTED',candidate=index,reason=reason)
                continue
            # Only unexecuted plans may fall back. Never retry another target
            # after execution fails, because the arm may already have moved.
            execution=self.io.action(ExecuteTrajectory,'/execute_trajectory',
              ExecuteTrajectory.Goal(trajectory=plan.planned_trajectory))
            if execution.error_code.val!=1:
                raise RuntimeError(f'Carry trajectory execution failed: {execution.error_code.val}')
            receipt={'candidate':index,'target':list(xyz),'rejected':rejected}
            event('CARRY_READY',**receipt)
            return receipt
        raise RuntimeError('No collision-free carry posture/path: '+str(rejected))

    def retract_and_stow(self,event):
        # Retract above the base before lowering the torso to HOME. A joint-space
        # shortcut directly from the extended release pose can sweep the table
        # when localization and physical geometry differ by a few centimetres.
        event('RETRACT_ARM');self.move_to_carry(event)
        event('STOW_ARM');self.stow()

    def retreat_after_release(self,item,goal,event):
        # Detaching an object does not suffice to keep its final world pose in
        # every MoveIt scene. Explicitly retain the released payload as an obstacle.
        size=[d+.01 for d in self.cfg['item_dimensions'][item['class']]]
        self.apply([box(item['id'],goal,size)])
        time.sleep(.7)
        event('CLEAR_RELEASED_OBJECT')
        self.approach_path(self.target((goal[0],goal[1],goal[2]+.38)),event)
        time.sleep(.8);self.retract_and_stow(event)

    def pick(self,item,inventory,event,evaluator):
        target=item['position'];dimensions=self.cfg['item_dimensions'][item['class']]
        self.gripper(.09);self.sync_scene(inventory)
        event('PREGRASP');self.move(self.target((target[0],target[1],target[2]+.35)))
        event('APPROACH');self.approach_path(self.target((target[0],target[1],target[2]+.20)),event)
        event('CLOSE_GRIPPER');self.io.call(SetBool,'/grasp',SetBool.Request(data=True))
        self.gripper(max(.04,dimensions[0]-.002))
        self.io.wait(lambda:self.grasp_state!='released',4,'finite-distance grasp constraint')
        model=self.grasp_state
        event('PAYLOAD_ATTACHED',grasped_model=model)
        initial=evaluator.pose(self.io,model)[2]  # Scoring only; never passed to planning.
        self.attach_for_planning(item['id'],target,dimensions)
        event('LIFT');self.approach_path(self.target((target[0],target[1],target[2]+.32)),event);time.sleep(.8)
        lift=evaluator.pose(self.io,model)[2]-initial
        if lift<.05:raise RuntimeError(f'Measured payload lift too small: {lift:.3f} m')
        event('CARRY',lift_m=lift)
        carry=self.move_to_carry(event)
        return {'grasped_model':model,'lift_m':lift,'carry':carry}

    def place(self,item,goal,inventory,event):
        self.sync_scene(inventory,attached=item['id'])
        event('PREPLACE');self.move(self.target((goal[0],goal[1],goal[2]+.35)))
        # Release 2 cm above support to tolerate the measured grasp offset.
        # The physical object settles under gravity; its final target is unchanged.
        event('LOWER');self.approach_path(self.target((goal[0],goal[1],goal[2]+.22)),event)
        event('RELEASE');self.gripper(.09)
        self.io.call(SetBool,'/grasp',SetBool.Request(data=False));self.detach_for_planning(item['id'])
        event('PAYLOAD_RELEASED',position=list(goal))
        self.retreat_after_release(item,goal,event)

