"""Reuse baseline bounded ROS calls while scoping every robot interface."""
import time
from course_tiago.ros_io import RobotIO


class FleetIO(RobotIO):
    def __init__(self,robot,name='worker'):
        self.robot=robot
        self.navigation_active=False;self.link_incidents=[];self.link_gap=None
        self.communication_event=lambda *args,**kwargs:None
        super().__init__(f'{robot}_{name}')
        self.create_timer(.1,self.check_navigation_link)

    def check_navigation_link(self):
        # Navigation also enforces this limit in its control loop. The watchdog
        # records loss/recovery; it never extrapolates an unobserved robot pose.
        if not self.navigation_active or not self.map_received:return
        age=time.monotonic()-self.map_received
        if age>1.:
            self.stop()
            if self.link_gap is None:
                self.link_gap={'stale_age_s':age,'detected_monotonic':time.monotonic()}
                self.communication_event('COMMUNICATION_WAIT',robot=self.robot,stale_age_s=age)

    def on_map(self,message):
        super().on_map(message)
        if self.link_gap is not None:
            incident={**self.link_gap,'stopped_s':time.monotonic()-self.link_gap['detected_monotonic']}
            self.link_incidents.append(incident);self.link_gap=None
            self.communication_event('COMMUNICATION_RECOVERED',robot=self.robot,**incident)

    def scope(self,topic):
        if not topic.startswith('/') or topic.startswith(('/warehouse','/'+self.robot+'/')) or topic in ['/clock','/parameter_events','/rosout']:
            return topic
        if topic=='/cmd_vel':return f'/{self.robot}/mobile_base_controller/cmd_vel_unstamped'
        return '/'+self.robot+topic

    def create_subscription(self,msg_type,topic,*args,**kwargs):
        return super().create_subscription(msg_type,self.scope(topic),*args,**kwargs)

    def create_publisher(self,msg_type,topic,*args,**kwargs):
        return super().create_publisher(msg_type,self.scope(topic),*args,**kwargs)

    def call(self,type,name,request,timeout=30):
        return super().call(type,self.scope(name),request,timeout)

    def action(self,type,name,goal,timeout=150):
        return super().action(type,self.scope(name),goal,timeout)
