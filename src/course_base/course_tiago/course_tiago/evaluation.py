"""Ground truth is isolated here for scoring; it never supplies grasp targets."""
import math
from gazebo_msgs.srv import GetEntityState


def entity_pose(io,name):
    request=GetEntityState.Request(name=name,reference_frame='world')
    response=io.call(GetEntityState,'/course_sim/get_entity_state',request,10)
    if not response.success:raise RuntimeError(f'Evaluation entity missing: {name}')
    p=response.state.pose.position
    return [p.x,p.y,p.z]


def placement_score(actual,target,lift):
    error=math.hypot(actual[0]-target[0],actual[1]-target[1])
    height_error=abs(actual[2]-target[2])
    return {'success':bool(error<.08 and height_error<.035 and lift>=.05),
            'placement_error_m':error,'height_error_m':height_error,
            'lift_m':lift,'actual_position':actual,'target_position':list(target)}


def navigation_score(io,goal):
    actual=entity_pose(io,'tiago')
    raw=io.odom.pose.pose.position
    corrected=io.map_pose.pose.pose.position
    return {'ground_truth_goal_error_m':math.hypot(actual[0]-goal[0],actual[1]-goal[1]),
            'localization_error_m':math.hypot(corrected.x-actual[0],corrected.y-actual[1]),
            'wheel_odometry_error_m':math.hypot(raw.x-actual[0],raw.y-actual[1])}
