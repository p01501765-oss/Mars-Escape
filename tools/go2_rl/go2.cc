// Isolated simulation only. Unitree Go2 robot_lab policy from rl_sar.
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Util.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <Eigen/Dense>
#include <fstream>
#include <mutex>
#include <algorithm>
#include <cmath>

using namespace gz::sim;
using Vec = Eigen::VectorXf;
using Mat = Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;

#include "carry.hh"
class Go2Policy : public System, public ISystemConfigure, public ISystemPreUpdate {
  Joint joints[12];
  Carry c;
  Link samples[3];
  double toeLoad[4]={};
  double hipAssist[4]={};
  Link base, calves[4];
  bool course=false;
  Joint arm[7];
  const double stow[7]={0,-1,-1.95,1.25,0,0,0};
  int phase=0;
  double speed=0, brakeAt=-1;
  bool ready=false, fallen=false;
  int tick=0;
  double yawTarget=0, yawIntegral=0;
  Mat W[4];
  Vec b[4], nominal=Vec::Zero(12), action=Vec::Zero(12);
  Eigen::Vector3f cmd=Eigen::Vector3f::Zero(), requested=cmd;
  std::ofstream log;
  std::mutex mutex;
  std::chrono::steady_clock::time_point last;
  gz::transport::Node node;
  bool manual=false;
  std::string releaseRequest;
  void input(const gz::msgs::Twist &m) {
    std::lock_guard<std::mutex> lock(mutex);
    Eigen::Vector3f next(m.linear().x(),m.linear().y(),m.angular().z());
    if (next.allFinite()) {
      requested=next.cwiseMin(Eigen::Vector3f(1.2,.4,1)).cwiseMax(Eigen::Vector3f(-.6,-.4,-1));
      last=std::chrono::steady_clock::now();
    }
  }
 public:
  void Configure(const Entity &id, const std::shared_ptr<const sdf::Element> &s,
                 EntityComponentManager &ecm, EventManager &) override {
    Model model(id);
    base=Link(model.LinkByName(ecm,s->Get<std::string>("base")));
    if (!base.Valid(ecm)) throw std::runtime_error("missing Go2 base");
    base.EnableVelocityChecks(ecm);
    std::ifstream in(s->Get<std::string>("weights"),std::ios::binary);
    int sizes[]={45,512,256,128,12};
    for(int i=0;i<4;i++) {
      W[i].resize(sizes[i+1],sizes[i]); b[i].resize(sizes[i+1]);
      in.read(reinterpret_cast<char*>(W[i].data()),W[i].size()*sizeof(float));
      in.read(reinterpret_cast<char*>(b[i].data()),b[i].size()*sizeof(float));
      if(!in) throw std::runtime_error("invalid Go2 weights");
    }
    const char* legs[]={"rf","lf","rh","lh"};
    const char* axes[]={"hip","upper_leg","lower_leg"};
    for(int j=0;j<12;j++) {
      std::string name=std::string(legs[j/3])+"_"+axes[j%3]+"_joint";
      joints[j]=Joint(model.JointByName(ecm,name));
      if(!joints[j].Valid(ecm)) throw std::runtime_error(name);
      nominal[j]=j%3==0?0:(j%3==1?.8f:-1.5f);
      joints[j].EnablePositionCheck(ecm);
      joints[j].EnableVelocityCheck(ecm);
      joints[j].ResetPosition(ecm,{nominal[j]});
    }
    course=s->HasElement("course") && s->Get<bool>("course");
    if(s->HasElement("stairs")) speed=s->Get<double>("stairs");
    if(speed>0) for(int i=0;i<4;i++) {
      calves[i]=Link(model.LinkByName(ecm,std::string(legs[i])+"_lower_leg_link"));
      if(!calves[i].Valid(ecm)) throw std::runtime_error("missing calf");
    }
    if(course) {
      const char* names[]={"base_joint","shoulder_joint","elbow_joint","wrist_joint",
                           "finger_joint_1","finger_joint_2","finger_joint_3"};
      for(int i=0;i<7;++i) {
        arm[i]=Joint(model.JointByName(ecm,names[i]));
        if(!arm[i].Valid(ecm)) throw std::runtime_error(names[i]);
        arm[i].EnablePositionCheck(ecm);
        arm[i].EnableVelocityCheck(ecm);
        arm[i].ResetPosition(ecm,{stow[i]});
      }
    }
    if(s->HasElement("ball")) {
      c.enabled=true;
      c.mission=s->HasElement("mission");
      if(c.mission) {
        int idx=0;
        for(std::string color:{"red","green","blue"}) {
          Model sample(ecm.EntityByComponents(components::Name("me332_stair_marker_"+color),components::Model()));
          Link &body=samples[idx++];
          body=Link(sample.LinkByName(ecm,"marker"));
          if(!body.Valid(ecm)) throw std::runtime_error("missing sample link");
          body.EnableVelocityChecks(ecm);
        }
      }
      auto name="me332_stair_marker_"+s->Get<std::string>("ball");
      c.ballId=ecm.EntityByComponents(components::Name(name),components::Model());
      c.wrist=Link(model.LinkByName(ecm,"wrist_link"));
      if(c.ballId==kNullEntity || !c.wrist.Valid(ecm)) throw std::runtime_error(name);
      c.target=worldPose(c.ballId,ecm).Pos();
    }
    manual=s->Get<bool>("manual");
    if(c.mission && s->HasElement("release_request"))
      releaseRequest=s->Get<std::string>("release_request");
    if(manual) node.Subscribe("/go2_rl/cmd_vel",&Go2Policy::input,this);
    log.open(s->Get<std::string>("record"));
    log<<"t,x,y,z,roll,pitch,yaw,vx,vy,wz,cmd_x,cmd_y,cmd_yaw";
    for(int j=0;j<12;j++) log<<",q"<<j;
    if(course) log<<",arm_error,phase";
    if(speed>0) for(auto leg:legs) log<<","<<leg<<"_x,"<<leg<<"_y,"<<leg<<"_z";
    if(c.enabled) log<<",bx,by,bz,padx,pady,padz,gap,elapsed,grip,failed,f1,f2,f3";
    log<<std::endl;
    ready=true;
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if(!ready || info.paused) return;
    auto omega=base.WorldAngularVelocity(ecm), vel=base.WorldLinearVelocity(ecm);
    if(!omega || !vel) return;
    const double t=tick*.001;
    // The DART Coulomb contact alone leaves ideal spheres rolling indefinitely.
    // Resist horizontal spin on supported 15 mm spheres, regardless of colour.
    // No translational force, position target, attachment or in-flight damping.
    if(c.mission) for(auto &sample:samples) {
      auto p=worldPose(sample.Entity(),ecm).Pos();
      double surface=std::hypot(p.X()+6,p.Y()+6)<.4 ? .021 : 0.;
      if(std::abs(p.Z()-.015-surface)>.0001) continue;
      auto spin=sample.WorldAngularVelocity(ecm);
      if(!spin) continue;
      auto w=gz::math::Vector3d(spin->X(),spin->Y(),0.);
      if(w.Length()<1e-6) continue;
      // Cap the resisting moment at weight times a 0.25 mm rolling lever arm.
      sample.AddWorldWrench(ecm,{0,0,0},-std::min(4e-5,.02*9.81*.00025/w.Length())*w);
    }
    if(c.enabled) {
      c.ball=worldPose(c.ballId,ecm).Pos();
      auto wp=worldPose(c.wrist.Entity(),ecm);
      c.pad=wp.Pos()+wp.Rot().RotateVector({.1605,0,0});
      c.gap=c.pad.Distance(c.ball);
      if(c.start>=0) c.update(t,worldPose(base.Entity(),ecm));
    }
    double armError=0;
    if(course) {
      const double kp[]={55,140,105,22,1,1,1};
      const double kd[]={1.5,5,3,.32,.006,.006,.006};
      const double limit[]={20,20,15,8,3,3,3};
      for(int i=0;i<7;++i) {
        auto a=arm[i].Position(ecm), rate=arm[i].Velocity(ecm);
        if(!a || !rate || a->empty() || rate->empty()) return;
        double error=(c.enabled ? (i<4?c.ref[i]:c.grip) : stow[i])-a->at(0);
        if(c.start>=0 && (phase==4 || phase==16)) {
          if(i<4) {
            c.bias[i]=std::clamp(c.bias[i]+.012*error,-.06,.06);
            arm[i].SetForce(ecm,{std::clamp(kp[i]*(error+c.bias[i])-kd[i]*rate->at(0),-limit[i],limit[i])});
          } else arm[i].SetForce(ecm,{std::clamp(4.*error-.012*rate->at(0),-.5,.5)});
          if(i<4) armError=std::max(armError,std::abs(error));
          continue;
        }
        if(c.enabled && i>=4 && c.grip>0) {
          arm[i].SetForce(ecm,{std::clamp(4.*error-.012*rate->at(0),-.5,.5)});
          continue;
        }
        armError=std::max(armError,std::abs(error));
        arm[i].SetForce(ecm,{std::clamp(kp[i]*error-kd[i]*rate->at(0),-limit[i],limit[i])});
      }
    }
    Vec q(12),dq(12);
    for(int i=0;i<12;i++) {
      auto p=joints[i].Position(ecm), v=joints[i].Velocity(ecm);
      if(!p || !v || p->empty() || v->empty()) return;
      q[i]=p->at(0);dq[i]=v->at(0);
    }
    // This world uses a 1 ms physics step and 20 ms policy period.
    if(tick++%20==0) {
      auto pose=worldPose(base.Entity(),ecm);
      auto rot=pose.Rot();
      auto g=rot.RotateVectorReverse({0,0,-1});
      auto w=rot.RotateVectorReverse(*omega);
      auto v=rot.RotateVectorReverse(*vel);
      gz::math::Vector3d feet[4];
      if(speed>0) for(int i=0;i<4;i++) {
        auto c=worldPose(calves[i].Entity(),ecm);
        feet[i]=c.Pos()+c.Rot().RotateVector({0,0,-.213});
      }
      if(c.enabled && phase==6) {
        // Maintain light knee extension on a foot unloading after braking.
        for(int i=0;i<4;i++)
          toeLoad[i]=std::clamp(toeLoad[i]+8.*(feet[i].Z()-.0201),0.,3.0);
        // A foot can rebound after first contact. Assist only if knee
        // support has saturated and the landing has had time to settle.
        if(t-c.returnAt>.8)
          for(int i=2;i<4;i++)
            if(toeLoad[i]>=3.0 && feet[i].Z()>.024)
              hipAssist[i]=std::min(3.,hipAssist[i]+4.*(feet[i].Z()-.0201));
      }
      Eigen::Vector3f goal=Eigen::Vector3f::Zero();
      if(manual) {
        std::lock_guard<std::mutex> lock(mutex);
        if(std::chrono::steady_clock::now()-last<std::chrono::milliseconds(350)) goal=requested;
      } else if(course) {
        // Follow the first corridor, turn right, approach the first riser.
        const double px=pose.Pos().X(), py=pose.Pos().Y();
        if(t>1.5 && phase==0) phase=1;
        if(phase==4 && c.enabled) {
          if(c.start<0 && std::abs(v.X())<.10 && std::abs(v.Y())<.10) {
            c.start=t; c.stand=q; c.target=c.ball;
            for(int j=0;j<12;j++) c.support[j]=20*(nominal[j]+(j%3==0?.125:.25)*action[j]-q[j]);
          }
          if(c.start>=0 && c.motionTime(t-c.start)>18.5 && !c.failed) {
            if(!releaseRequest.empty() && std::ifstream(releaseRequest)) {
              // Preserve the original world-space pickup XY, clear the floor by 9 mm.
              c.target.Z(.024);
              phase=15;
            } else phase=7;
          }
        } else if(phase==4 && speed>0 && std::abs(v.X())<.1) phase=5;
        if(phase==7) {
          goal.x()=std::clamp(2.*(px+.68),-.36,.28);
          goal.y()=std::clamp(2.*(py+3.78),-.28,.32);
          if(px>-.775 && py< -3.72) phase=5;
        }
        if(phase==5) {
          // The nose is 0.33 m ahead of the base and the barrier starts at -4.10.
          const double cap=px< -2.38 ? .58 : speed;
          goal.x()=std::clamp(2.0*(px+3.79),std::min(c.enabled?.38:.26,cap),cap);
          goal.y()=std::clamp(1.6*(py+3.76),-.23,.23);
          // Brake for the barrier even if a foot is still on the last tread.
          // Only report completion once both rear feet are on the floor.
          if(px< (c.enabled? -3.65:-3.67) && brakeAt<0) brakeAt=t;
          if(brakeAt>=0) {
            bool pastEdge=true, grounded=true;
            for(auto &f:feet) {
              pastEdge &= f.X()< -3.46;
              grounded &= f.Z()<.033;
            }
            const bool clear=pastEdge && grounded;
            // Once the last swing is over there may be no space for another
            // step. Start the landing support before waiting for touchdown.
            if(c.enabled && pastEdge && !grounded && t-brakeAt>1.5 &&
               px<=-3.72 && std::abs(v.X())<.05) {
              for(int i=2;i<4;i++)
                toeLoad[i]=std::clamp(toeLoad[i]+4.*(feet[i].Z()-.0201),0.,3.0);
            }
            goal.setZero();
            // Allow the last swing to settle before requesting a short extra step.
            if(!clear && t-brakeAt>.66 && px> (c.enabled? -3.685:-3.705)) goal.x()=.24;
            // A rear toe can stay on the last riser after the first braking
            // pulse. Allow another short step only while there is nose clearance.
            if(c.mission && !clear && t-brakeAt>3.2 && px> -3.72 &&
               (feet[2].Z()>.065 || feet[3].Z()>.065)) goal.x()=.29;
            if(clear && std::abs(v.X())<.12) {
              phase=6;
              if(c.enabled) c.returnAt=t;
            }
          }
        }
        if(c.mission && !c.failed) {
          // Leave the narrow landing sideways before turning into the south bypass.
          auto turn=[&](double yaw) {
            goal.z()=std::clamp(2.4*(yaw-yawTarget),-.98,.98);
            if(std::abs(yaw-yawTarget)<.023 &&
               std::abs(std::remainder(rot.Yaw()-yaw,2*M_PI))<.085) ++phase;
          };
          auto drive=[&](double remaining,double lateral,double vmax) {
            goal.x()=std::clamp(2.0*remaining,.21,vmax);
            goal.y()=std::clamp(2.2*lateral,-.23,.23);
            if(remaining<.055) { goal.setZero(); ++phase; }
          };
          if(phase==6 && t-c.returnAt>3.5) {
            if(!releaseRequest.empty() && std::ifstream(releaseRequest)) {
              c.target={px-.11,py+.255,.024};
              phase=15;
            } else phase=8;
          }
          switch(phase) {
            case 8:
              goal.y()=.32;
              goal.x()=std::clamp(2.*(px+(py< -4.36?3.45:3.74)),-.38,.15);
              if(py< -4.66) phase=9;
              break;
            case 9: turn(0); break;
            case 10: drive(-.04-px,-4.79-py,.72); break;
            case 11: turn(-M_PI/2); break;
            case 12: drive(py+6.,-.04-px,.60); break;
            case 13: turn(-M_PI); break;
            case 14: drive(px+5.98,py+6.,.72); break;
            case 15:
              if(std::hypot(v.X(),v.Y())<.075 &&
                 (std::hypot(px+6,py+6)<.21 || (!releaseRequest.empty() && std::ifstream(releaseRequest)))) {
                c.placing=true; c.placeAt=t;
                if(std::hypot(px+6,py+6)<.21) c.target={px-.11,py+.255,.045};
                c.stand=q; c.bias.setZero();
                for(int j=0;j<12;j++) c.support[j]=20*(nominal[j]+(j%3==0?.125:.25)*action[j]-q[j]);
                phase=16;
              }
              break;
            case 16:
              if(c.motionTime(t-c.placeAt)>20.) phase=17;
              break;
          }
        }
        if(phase==1) {
          goal.x()=std::clamp(1.5*(py+3.74),0.,.72);
          goal.y()=std::clamp(-1.3*px,-.2,.2);
          if(py< -3.66 && std::abs(v.X())<.17) phase=2;
        } else if(phase==2) {
          goal.z()=std::clamp(2.*(-M_PI-yawTarget),-.85,0.);
          if(std::abs(yawTarget+M_PI)<.02 && std::abs(std::remainder(rot.Yaw()+M_PI,2*M_PI))<.09) phase=3;
        } else if(phase==3) {
          goal.x()=std::clamp(1.5*(px+.82),0.,.44);
          goal.y()=std::clamp(1.4*(py+3.76),-.17,.17);
          if(c.enabled) {
            double dx=px-(c.target.X()+.135);
            goal.x()=std::clamp(2.*dx,.20,.44);
            goal.y()=std::clamp(2.8*(py+3.61),-.22,.22);
            if(dx<.035) phase=4;
          } else if(px<-.76) phase=4;
        }
      } else if(t>=2 && t<7) goal.x()=.65;
      else if(t>=8 && t<11) goal.z()=.65;
      else if(t>=12 && t<15) goal.y()=.3;
      else if(t>=16 && t<19) goal.x()=-.4;
      if(c.failed) goal.setZero();
      cmd+=(goal-cmd).cwiseMax(-.04f).cwiseMin(.04f);
      if(t<.6) yawTarget=rot.Yaw();
      yawTarget+=.02*cmd[2];
      double err=std::remainder(yawTarget-rot.Yaw(), 2*M_PI);
      yawIntegral=std::clamp(yawIntegral+.02*err,-.22,.22);
      double heading=std::clamp(cmd[2]+3.0*err+1.6*yawIntegral,-1.3,1.3);
      if(t>.2 && (g.Z()>-.65 || pose.Pos().Z()<.12)) fallen=true;
      if(t>=.6 && !fallen) {
        Vec x(45);
        x<<w.X()*.25,w.Y()*.25,w.Z()*.25,g.X(),g.Y(),g.Z(),cmd[0],cmd[1],heading,q-nominal,.05f*dq,action;
        x=x.cwiseMax(-100.f).cwiseMin(100.f);
        for(int i=0;i<4;i++) {
          Vec next=W[i]*x+b[i];
          if(i<3) next=next.unaryExpr([](float a){return a>=0?a:std::expm1(a);});
          x=next;
        }
        if(!x.allFinite()) fallen=true;
        else action=x.cwiseMax(-100.f).cwiseMin(100.f);
      }
      log<<t<<','<<pose.Pos().X()<<','<<pose.Pos().Y()<<','<<pose.Pos().Z()<<','
         <<rot.Roll()<<','<<rot.Pitch()<<','<<rot.Yaw()<<','<<v.X()<<','<<v.Y()<<','<<w.Z()
         <<','<<cmd[0]<<','<<cmd[1]<<','<<cmd[2];
      for(int j=0;j<12;j++) log<<','<<q[j];
      if(course) log<<','<<armError<<','<<phase;
      if(speed>0) for(auto &foot:feet)
        log<<','<<foot.X()<<','<<foot.Y()<<','<<foot.Z();
      if(c.enabled) {
        for(auto &point:{c.ball,c.pad}) log<<','<<point.X()<<','<<point.Y()<<','<<point.Z();
        log<<','<<c.gap<<','<<(c.start<0?-1:t-c.start)<<','<<c.grip<<','<<c.failed;
        for(int i=4;i<7;i++) log<<','<<arm[i].Position(ecm)->at(0);
      }
      log<<std::endl;
    }
    for(int j=0;j<12;j++) {
      double ref=nominal[j]+(j%3==0?.125:.25)*action[j];
      double tau=t<.6?80*(nominal[j]-q[j])-3*dq[j]:20*(ref-q[j])-.5*dq[j];
      if(c.start>=0 && (phase==4 || phase==16)) {
        double u=t-(c.placing?c.placeAt:c.start);
        if(c.placing && u>6.55) u=std::max(6.55,u-1.1);
        u=c.motionTime(u);
        double blend=Carry::smooth(u/.15)*(1-Carry::smooth((u-17.8)/.6));
        double shift=(j%3==0?0:j%3==1?.17:-.34)*Carry::smooth(u/.7)*(1-Carry::smooth((u-17.1)/.7));
        double hold=95*(c.stand[j]+shift-q[j])-3*dq[j]+c.support[j];
        tau+=(hold-tau)*blend;
      }
      // With both rear feet descending, bias the upper legs forward so
      // the body settles back from the end wall without stepping backwards.
      if(c.enabled && brakeAt>=0 && phase<=6 && j%3==1) {
        double retreat=Carry::smooth((-worldPose(base.Entity(),ecm).Pos().X()-3.685)/.075);
        tau-=2.4*retreat;
      }
      // Draw the unloaded hind leg inward while extending its knee. The
      // left and right hips need opposite signs.
      if((phase==5 || phase==6) && (j==6 || j==9))
        tau+=(j==9?-1.:1.)*(phase==5?toeLoad[j/3]:hipAssist[j/3]);
      if((phase==5 || phase==6) && j%3==2) tau+=toeLoad[j/3];
      joints[j].SetForce(ecm,{fallen?0.:std::clamp(tau,-23.5,23.5)});
    }
  }
};
GZ_ADD_PLUGIN(Go2Policy, System, ISystemConfigure, ISystemPreUpdate)
