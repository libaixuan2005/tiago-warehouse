"""Simulator ground truth is confined to independent scoring, not target generation."""
import json
from pathlib import Path
import numpy as np
from gazebo_msgs.srv import GetEntityState


class Evaluator:
    def __init__(self,manifest):
        values=json.loads(Path(manifest).read_text())['objects']
        self.classes={item['model']:item['class'] for item in values}

    def pose(self,io,model):
        req=GetEntityState.Request(name=model,reference_frame='world')
        result=io.call(GetEntityState,'/warehouse_sim/get_entity_state',req)
        if not result.success:raise RuntimeError('Scoring entity unavailable: '+model)
        p=result.state.pose.position;return [p.x,p.y,p.z]

    def placement(self,io,model,kind,goal,lift):
        actual=self.pose(io,model);error=float(np.linalg.norm(np.array(actual[:2])-goal[:2]))
        height=abs(actual[2]-goal[2]);correct=self.classes.get(model)==kind
        return {'success':bool(correct and lift>=.05 and error<.08 and height<.035),
          'actual_class':self.classes.get(model),'correct_object':correct,'placement_error_m':error,
          'height_error_m':height,'actual_position':actual,'target_position':goal}
