#include "dynamic_roi.hpp"
#include <cassert>
#include <iostream>
using namespace mid360_obstacle_avoidance;

int main()
{
  for (const auto & p : std::array<std::array<double,2>,9>{{
    {{1.38,2.205}},{{1,2.026014492753623}},{{.8,1.931811594202899}},
    {{.6,1.837608695652174}},{{.4,1.743405797101449}},{{.2,1.649202898550725}},
    {{0,1.555}},{{-2,1.555}},{{3,2.205}}}})
  {assert(std::abs(dynamic_x(p[0])-p[1])<1e-12);}
  bool threw=false;
  try {dynamic_x(std::numeric_limits<double>::quiet_NaN());} catch (...) {threw=true;}
  assert(threw);
  RoiBounds manual{.1,1.56229,-.78,.14,-.1,.37466};
  DynamicRoi e; std::string message;
  assert(!e.set_enabled(true,manual,message,0) && !e.enabled);
  e.config.geometry_verified=e.config.pose_semantics_verified=true;
  assert(!e.set_enabled(true,manual,message,0) && !e.enabled);
  assert(message.find("heartbeat")!=std::string::npos);
  LoadingContext c; c.session="a"; c.version=1; c.sequence=1; c.box=2;
  c.phase="loading"; c.valid=true; c.map="m"; c.reference="controller_table_0x100";
  c.p18={9,0,3.14}; c.p20={10,0,3.14};
  e.receive_context(c,.01);
  assert(!e.set_enabled(true,manual,message,.01));
  assert(message.find("pose")!=std::string::npos);
  VehiclePose p; p.source="s"; p.map="m"; p.reference=c.reference; p.valid=true;
  p.x=9.2; p.y=4; p.yaw=3.14;
  for (int i=1;i<=3;++i) {p.sequence=i;e.receive_pose(p,.02*i);}
  e.set_external_fault(true);
  assert(!e.set_enabled(true,manual,message,.06));
  e.set_external_fault(false);
  assert(e.set_enabled(true,manual,message,.066));
  for (int i=4;i<=6;++i) {p.sequence=i;e.receive_pose(p,.067+(i-4)*.001);}
  assert(e.evaluate(manual,.07).mode=="recovering");
  assert(std::abs(e.evaluate(manual,.07).effective-2.205)<1e-12);
  e.confirm_cloud(manual,.07);
  assert(e.evaluate(manual,.07).mode=="dynamic");
  assert(std::abs(e.evaluate(manual,.07).distance-.8)<1e-12);
  assert(manual.max_x==1.56229);
  assert(e.evaluate(manual,.6).fault); // timer detects loss without clouds
  c.sequence++;e.receive_context(c,.61);
  for (int i=0;i<3;++i) {p.sequence++;e.receive_pose(p,.61+i*.02);}
  assert(e.evaluate(manual,.65).fault);
  e.confirm_cloud(manual,.65);assert(!e.evaluate(manual,.65).fault);
  p.sequence++;p.x=4;e.receive_pose(p,.67);assert(e.evaluate(manual,.67).fault);
  c.sequence++;c.p20[0]=11;e.receive_context(c,.68);
  assert(e.evaluate(manual,.68).reason.find("version")!=std::string::npos);
  c.sequence++;c.version++;c.p18={10,0,0};c.p20={11,0,0};
  e.receive_context(c,.69);
  p.x=10.5;
  for(int i=0;i<3;++i){p.sequence++;e.receive_pose(p,.70+i*.02);}
  e.confirm_cloud(manual,.74);assert(!e.evaluate(manual,.74).fault);
  p.sequence++;p.map="other";e.receive_pose(p,.76);assert(e.evaluate(manual,.76).fault);
  p.sequence++;p.map="m";e.receive_pose(p,.78);assert(e.evaluate(manual,.78).fault); // latched map binding
  c.sequence++;c.version++;e.receive_context(c,.79);
  assert(e.evaluate(manual,.79).fault); // changing targets cannot certify a changed map
  c.session="fresh-scan";c.sequence=1;c.version=1;e.receive_context(c,.80);
  for(int i=0;i<3;++i){p.sequence++;e.receive_pose(p,.81+i*.02);}
  e.confirm_cloud(manual,.85);assert(!e.evaluate(manual,.85).fault);
  c.sequence++;c.phase="return";e.receive_context(c,.86);
  assert(e.evaluate(manual,.86).effective==manual.max_x && !e.evaluate(manual,.86).fault);
  c.sequence++;c.phase="loading";c.box=3;c.version++;e.receive_context(c,.87);
  assert(e.evaluate(manual,.87).mode=="fixed");
  assert(e.set_enabled(false,manual,message,10));
  assert(e.evaluate(manual,.88).effective==manual.max_x);
  manual.max_x=4;
  assert(e.evaluate(manual,10).effective==4);
  manual.min_x=1.55;assert(!e.set_enabled(true,manual,message,10));
  // Non-axis-aligned projection, with a reverse-facing vehicle.
  DynamicRoi rotated;rotated.config.geometry_verified=rotated.config.pose_semantics_verified=true;
  manual.min_x=.1;
  c.session="r";c.sequence=1;c.box=4;c.version=1;c.p18={0,0,0};c.p20={1,1,0};
  rotated.receive_context(c,0);
  p.source="r";p.sequence=1;p.x=1-.8/std::sqrt(2.);p.y=p.x;
  for(int i=1;i<=3;++i){p.sequence=i;rotated.receive_pose(p,i*.01);}
  assert(rotated.set_enabled(true,manual,message,.03));
  for(int i=4;i<=6;++i){p.sequence=i;rotated.receive_pose(p,.031+(i-4)*.001);}
  rotated.confirm_cloud(manual,.034);
  assert(std::abs(rotated.evaluate(manual,.034).distance-.8)<1e-12);
  // 90-degree approach must use projected Y, never global X difference.
  c.session="ninety";c.sequence=1;c.version=1;c.p18={2,0,0};c.p20={2,1,0};
  rotated.receive_context(c,1);
  p.source="ninety";p.x=2;p.y=.2;
  for(int i=1;i<=3;++i){p.sequence=i;rotated.receive_pose(p,1+i*.01);}
  rotated.confirm_cloud(manual,1.03);
  assert(std::abs(rotated.evaluate(manual,1.03).distance-.8)<1e-12);
  assert(std::abs(second_box_dynamic_x(.8)-2.205)<1e-12);
  assert(std::abs(second_box_dynamic_x(0)-1.52)<1e-12);
  assert(std::abs(second_box_dynamic_x(-.05)-1.47)<1e-12);
  assert(std::abs(second_box_dynamic_x(3)-2.205)<1e-12);
  // Reverse from arbitrary headings, including signed overshoot and illegal bounds.
  for (double yaw : {0., 1.5707963267948966, 3.141592653589793, -.73}) {
    for (double distance : {.8, .2, 0., -.05, -1.5}) {
      DynamicRoi reverse;reverse.config.geometry_verified=reverse.config.pose_semantics_verified=true;
      LoadingContext task;task.session="reverse";task.sequence=1;task.version=1;
      task.box=2;task.phase="loading";task.map="m";task.reference="controller_table_0x100";task.valid=true;
      task.p20={12,-4,yaw};task.p18={12+std::cos(yaw),-4+std::sin(yaw),yaw};
      reverse.receive_context(task,0);
      VehiclePose pose;pose.source="reverse";pose.map=task.map;pose.reference=task.reference;pose.valid=true;
      pose.x=12+distance*std::cos(yaw);pose.y=-4+distance*std::sin(yaw);pose.yaw=yaw;pose.sequence=1;
      reverse.receive_pose(pose,.01);
      const bool accepted=reverse.set_enabled(true,manual,message,.01);
      if (distance < -1) {assert(!accepted);continue;}
      assert(accepted);
      for(int i=2;i<=4;++i){pose.sequence=i;reverse.receive_pose(pose,.01+i*.01);}
      reverse.confirm_cloud(manual,.06);
      const auto result=reverse.evaluate(manual,.06);
      assert(result.mode=="dynamic");
      assert(std::abs(result.distance-distance)<1e-12);
      assert(std::abs(result.effective-std::min(2.205,1.52+distance))<1e-12);
    }
  }
  // A localization reset cannot be healed by receiving old-map coordinates again.
  p.sequence++;p.binding_invalidated=true;rotated.receive_pose(p,1.04);
  p.sequence++;p.binding_invalidated=false;rotated.receive_pose(p,1.05);
  assert(rotated.evaluate(manual,1.05).fault);
  // Direct input: accept every valid coordinate, hold through missing input,
  // recover on the first sample, and never reuse a previous target's pose.
  for (double hz : {24.,50.}) {
    DynamicRoi direct; direct.config.geometry_verified=direct.config.pose_semantics_verified=true;
    LoadingContext task;task.session="direct";task.sequence=1;task.version=1;
    task.box=2;task.direct_pose=true;task.phase="loading";task.valid=true;
    task.map="m";task.reference="controller_table_0x100";
    task.p18={0,0,0};task.p20={1,1,0};
    direct.receive_context(task,0);
    assert(!direct.set_enabled(true,manual,message,0));
    VehiclePose v;v.source="direct";v.sequence=1;v.map="m";v.reference=task.reference;v.valid=true;
    v.x=1-.8/std::sqrt(2.);v.y=v.x;
    direct.receive_pose(v,.01);
    manual.min_x=.1;
    assert(direct.set_enabled(true,manual,message,.01));
    assert(direct.evaluate(manual,.01).mode=="dynamic");
    double now=.01;
    for (double d : {.8,.4,0.,-.05,.3}) {
      now+=1/hz;++v.sequence;v.x=1-d/std::sqrt(2.);v.y=v.x;
      task.sequence++;direct.receive_context(task,now);direct.receive_pose(v,now);
      const auto result=direct.evaluate(manual,now);
      assert(!result.fault && std::abs(result.effective-std::min(2.205,1.52+d))<1e-12);
    }
    for (double interval : {.007,.043,.121,.021,.083}) {
      now+=interval;task.sequence++;direct.receive_context(task,now);
      v.sequence++;direct.receive_pose(v,now);
      assert(std::abs(direct.evaluate(manual,now).effective-1.82)<1e-12);
    }
    const double boundary=direct.evaluate(manual,now).effective;
    now+=.8;task.sequence++;direct.receive_context(task,now);
    assert(direct.holding_pose(now));
    assert(!direct.evaluate(manual,now).fault && direct.evaluate(manual,now).effective==boundary);
    v.sequence++;v.valid=false;direct.receive_pose(v,now);
    assert(direct.pose_at<now && direct.evaluate(manual,now).effective==boundary);
    v.sequence++;v.valid=true;v.x=1;v.y=1;direct.receive_pose(v,now+.01);
    assert(!direct.holding_pose(now+.01));
    assert(std::abs(direct.evaluate(manual,now+.01).effective-1.52)<1e-12);
    task.sequence++;task.version++;task.p20={2,2,0};direct.receive_context(task,now+.02);
    assert(direct.evaluate(manual,now+.02).fault);
    v.sequence++;direct.receive_pose(v,now+.03);
    assert(!direct.evaluate(manual,now+.03).fault);
  }
  std::cout << "Dynamic projection, interpolation, gating, faults, recovery and binding OK\n";
}
