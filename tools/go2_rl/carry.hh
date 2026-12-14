// Simulation-only arm trajectory. Joint targets in rad, distances in metres.
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Model.hh>
struct Carry {
  using V=gz::math::Vector3d;
  using Q=Eigen::Vector4d;
  gz::sim::Entity ballId=gz::sim::kNullEntity;
  gz::sim::Link wrist;
  V ball,pad,target;
  double start=-1,gap=0,grip=0,returnAt=-1;
  Q ref{0,-1,-1.95,1.25}, bias=Q::Zero(), low=ref;
  Vec stand=Vec::Zero(12),support=stand;
  bool mission=false, placing=false;
  double placeAt=-1;
  bool enabled=false,failed=false;
  static double smooth(double x) {
    x=std::clamp(x,0.,1.);
    return x*x*(3-2*x);
  }
  Q ik(const gz::math::Pose3d &pose,double dz) {
    auto p=pose.Rot().RotateVectorReverse(target+V(0,0,dz)-pose.Pos())-V(-.04,0,.1975);
    double r=std::hypot(p.X(),p.Y())-.1605*std::cos(1.55);
    double down=-p.Z()-.1605*std::sin(1.55);
    double elbow=std::acos(std::clamp((r*r+down*down)/.0968-1.,-1.,1.));
    double shoulder=std::atan2(down,r)-elbow*.5;
    return Q(std::atan2(p.Y(),p.X()),shoulder,elbow,1.55-shoulder-elbow);
  }
  // Move turret, elbow and wrist together through the high-clearance arc.
  // 3.45 rad in 2.95 s with 0.5 s ramps gives a 1.41 rad/s peak.
  static double sweep(double s) {
    s=std::clamp(s,0.,2.95);
    if(s<.5) return s*s/2.45;
    if(s>2.45) return 1-(2.95-s)*(2.95-s)/2.45;
    return (s-.25)/2.45;
  }
  // Map real simulation seconds to the original controller milestones.
  double motionTime(double elapsed) const {
    if(!mission || elapsed<.8) return elapsed;
    if(elapsed<3.75) return .8+5.2*sweep(elapsed-.8);
    if(elapsed<9.65) return elapsed+2.25;
    if(elapsed<12.6) return 11.9+5.2*sweep(elapsed-9.65);
    return elapsed+4.5;
  }
  void update(double t,const gz::math::Pose3d &pose) {
    double u=t-(placing?placeAt:start);
    if(placing && u<7.75 && gap>.025) failed=true;
    Q home(0,-1,-1.95,1.25);
    if(u<.8) return;
    if(placing && u>6.55) u=std::max(6.55,u-1.1);
    u=motionTime(u);
    if(u<7.2) low=ik(pose,.074);
    Q high(0,-1,-.25,.15), turn(low[0],-1,-.25,.15), bend(low[0],-1,1.5,.2);
    auto blend=[&](Q a,Q b,double when,double duration)->Q {
      return a+(b-a)*smooth((u-when)/duration);
    };
    if(mission && (u<6 || u>=11.9)) {
      double progress=std::clamp(u<6 ? (u-.8)/5.2 : (17.1-u)/5.2,0.,1.);
      ref=home+progress*(bend-home);
      ref[0]=low[0]*smooth(progress);
    } else if(u<2.6) ref=blend(home,high,.8,1.8);
    else if(u<4.2) ref=blend(high,turn,2.6,1.6);
    else if(u<6) ref=blend(turn,bend,4.2,1.8);
    else if(u<7.6) ref=blend(bend,ik(pose,.074),6,1.6);
    else if(u<10.3) {
      double dz=.074*(1-smooth((u-7.7)/1.0)+smooth((u-9.4)/.9));
      ref=ik(pose,dz);
      low=ref;
    } else if(u<11.9) ref=blend(low,bend,10.3,1.6);
    else if(u<13.7) ref=blend(bend,turn,11.9,1.8);
    else if(u<15.3) ref=blend(turn,high,13.7,1.6);
    else ref=blend(high,home,15.3,1.8);
    if(placing) {
      grip=.15*(1-smooth((u-8.9)/.4));
      return;
    }
    grip=.15*smooth((u-8.9)/.35);
    if(u>10.25 && (gap>.035 || ball.Z()<.048)) failed=true;
  }
};
