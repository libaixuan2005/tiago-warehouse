// Explicit idealized constraints: actual approach/closure/lift, no pose setting.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <map>
#include <mutex>
#include <sstream>
#include <vector>

namespace gazebo {
class WarehouseGrasp : public WorldPlugin {
  struct Hand { bool armed=false,release=false; physics::JointPtr joint; std::string object; };
  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  event::ConnectionPtr update_;
  std::map<std::string,Hand> hands_;
  std::map<std::string,rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> pubs_;
  std::vector<rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr> services_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr contacts_;
  std::mutex mutex_;
  double last_publish_=0.; unsigned long robot_contacts_=0,robot_events_=0,obstacle_events_=0;
  std::map<std::string,double> last_contact_;
 public:
  void Load(physics::WorldPtr world,sdf::ElementPtr sdf) override {
    world_=world;node_=gazebo_ros::Node::Get(sdf);
    std::stringstream stream(sdf->Get<std::string>("robots"));std::string robot;
    while(std::getline(stream,robot,',')) {
      hands_[robot]=Hand();
      pubs_[robot]=node_->create_publisher<std_msgs::msg::String>("/"+robot+"/grasp_state",10);
      services_.push_back(node_->create_service<std_srvs::srv::SetBool>("/"+robot+"/grasp",
        [this,robot](std_srvs::srv::SetBool::Request::SharedPtr req,std_srvs::srv::SetBool::Response::SharedPtr res){
          std::lock_guard<std::mutex> lock(mutex_);
          hands_[robot].armed=req->data;hands_[robot].release=!req->data;
          res->success=true;res->message=req->data?"Armed; waiting for geometry and closure":"Release queued";
        }));
    }
    contacts_=node_->create_publisher<std_msgs::msg::String>("/warehouse_sim/contact_metrics",10);
    world_->Physics()->GetContactManager()->SetNeverDropContacts(true);
    update_=event::Events::ConnectWorldUpdateBegin(std::bind(&WarehouseGrasp::Update,this));
  }
  void Update() {
    std::lock_guard<std::mutex> lock(mutex_);
    for(auto & [robot,hand]:hands_) {
      auto model=world_->ModelByName(robot);if(!model)continue;
      auto left=model->GetJoint("gripper_left_finger_joint"),right=model->GetJoint("gripper_right_finger_joint");
      if(!left||!right)continue;
      const double opening=left->Position(0)+right->Position(0);
      if(hand.release||(hand.joint&&opening>.078)) {
        if(hand.joint){hand.joint->Detach();hand.joint->Fini();hand.joint.reset();}
        hand.object.clear();hand.armed=false;hand.release=false;
      }
      if(hand.armed&&!hand.joint&&opening<.066) {
        auto palm=left->GetParent();auto a=left->GetChild(),b=right->GetChild();
        if(!palm||!a||!b)continue;
        auto pose=a->WorldPose();pose.Pos()=(a->WorldPose().Pos()+b->WorldPose().Pos())*.5+
          pose.Rot().RotateVector(ignition::math::Vector3d(0,0,.01));
        for(auto & object:world_->Models()) {
          auto name=object->GetName();if(name.rfind("stock_",0)!=0)continue;
          bool held=false;for(auto & pair:hands_)if(pair.second.object==name)held=true;
          if(held)continue;
          auto link=object->GetLink("link");if(!link)continue;
          auto p=(pose.Inverse()*link->WorldPose()).Pos();
          if(std::abs(p.X())>.038||std::abs(p.Y())>.038||p.Z()<-.25||p.Z()>-.10)continue;
          hand.joint=world_->Physics()->CreateJoint("fixed",model);
          hand.joint->SetName(robot+"_idealized_grasp");hand.joint->Load(palm,link,ignition::math::Pose3d());hand.joint->Init();
          hand.object=name;RCLCPP_INFO(node_->get_logger(),"%s attached %s under idealized constraint",robot.c_str(),name.c_str());break;
        }
      }
    }
    auto manager=world_->Physics()->GetContactManager();
    bool collided=false;
    const double now=world_->SimTime().Double();
    for(unsigned int i=0;i<manager->GetContactCount();++i) {
      auto contact=manager->GetContact(i);if(!contact)continue;
      std::string a=contact->collision1->GetModel()->GetName(),b=contact->collision2->GetModel()->GetName();
      const bool robot_pair=a!=b&&hands_.count(a)&&hands_.count(b);
      auto obstacle=[](const std::string & name){return name.rfind("shelf",0)==0||name.rfind("wall_",0)==0||
        name=="A_deck"||name=="B_deck"||name=="C_deck"||name.find("_post_")!=std::string::npos;};
      const bool world_pair=a!=b&&((hands_.count(a)&&obstacle(b))||(hands_.count(b)&&obstacle(a)));
      if(robot_pair)collided=true;
      if(robot_pair||world_pair) {
        auto key=std::min(a,b)+"|"+std::max(a,b);
        if(!last_contact_.count(key)||now-last_contact_[key]>.2) {
          if(robot_pair)++robot_events_;else ++obstacle_events_;
        }
        last_contact_[key]=now;
      }
    }
    if(collided)++robot_contacts_;
    if(now-last_publish_>.1) {
      for(auto & [robot,hand]:hands_){std_msgs::msg::String msg;msg.data=hand.object.empty()?"released":hand.object;pubs_[robot]->publish(msg);}
      std_msgs::msg::String msg;msg.data="{\"robot_contact_steps\":"+std::to_string(robot_contacts_)+
        ",\"robot_collision_events\":"+std::to_string(robot_events_)+
        ",\"static_obstacle_collision_events\":"+std::to_string(obstacle_events_)+"}";contacts_->publish(msg);
      last_publish_=now;
    }
  }
};
GZ_REGISTER_WORLD_PLUGIN(WarehouseGrasp)
}
