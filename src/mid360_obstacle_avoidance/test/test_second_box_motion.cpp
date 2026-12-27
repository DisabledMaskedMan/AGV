#include "second_box_motion.hpp"
#include <cassert>
#include <cmath>
using namespace mid360_obstacle_avoidance;

MotionSample sample(int seq, double stamp, double distance) {
  MotionSample s;
  s.stage="tracking";s.source="sampler";s.session="test";s.version=1;s.map="map";s.mode="on";
  s.sequence=seq;s.stamp=stamp;s.distance=distance;s.speed=.1;
  s.valid=s.qualified=true;s.uncertainty=.005;s.clock_uncertainty=.001;
  s.source_age=.01;s.qualification="verified";return s;
}
int main() {
  // An exact sample needs no interpolation across an earlier delivery gap.
  // The gap itself must still use conservative geometry/fail closed.
  for(const auto & strategy : {"rolling", "immediate"}) {
    SecondBoxMotion exact;exact.bind("test",1,"map");
    auto a=sample(1,100.,.5);a.strategy=strategy;
    auto b=sample(2,100.2,.48);b.strategy=strategy;
    exact.receive(a,1.,100.);exact.receive(b,1.2,100.2);
    auto current=exact.query(100.2,1.2,100.2);
    assert(current.active && current.valid && !current.conservative);
    assert(std::abs(current.distance-.48)<1e-9);
    auto between=exact.query(100.1,1.2,100.2);
    if(b.strategy=="immediate") {assert(between.valid && between.conservative);}
    else {assert(!between.valid);}
  }
  // Replay the observed 230 ms TABLE delay: no blind long extrapolation.
  {
    SecondBoxMotion immediate; immediate.bind("test",1,"map");
    auto a=sample(1,100, .5);a.strategy="immediate";
    immediate.receive(a,1,100);
    auto d=immediate.query(100.127,1.13,100.13);
    assert(d.active && d.valid && d.conservative);
    auto b=sample(2,100.13,.487);b.strategy="immediate";
    immediate.receive(b,1.245,100.245);
    b.sequence=3;b.stamp=100.25;b.distance=.475;
    immediate.receive(b,1.26,100.26);
    auto recovered=immediate.query(100.2,1.27,100.27);
    assert(recovered.valid && !recovered.conservative);
    // Startup buffered cloud, then fresh data: old query never poisons history.
    d=immediate.query(99.99,1.28,100.28);assert(d.valid && d.conservative);
    assert(immediate.query(100.25,1.29,100.29).valid);
    // Keep fresh input but repeatedly fail alignment: conservative mode remains recoverable.
    d=immediate.query(100.36,1.3,100.36);assert(d.conservative);
    for(int i=1;i<=5;++i) {
      b.sequence++;b.stamp=100.25+.09*i;
      immediate.receive(b,1.3+.09*i,b.stamp);
      d=immediate.query(b.stamp+.11,1.3+.09*i,b.stamp+.11);
      assert(d.valid && d.conservative);
    }
    assert(immediate.health(1.81).empty());
    d=immediate.query(b.stamp+.11,1.82,b.stamp+.11);
    assert(d.valid && d.conservative);
    b.sequence++; b.stamp=100.8; b.distance=.42;
    immediate.receive(b,1.83,100.8);
    d=immediate.query(100.8,1.84,100.8);
    assert(d.valid && !d.conservative);
    // A malformed timing estimate uses conservative geometry, then recovers.
    b.sequence++; b.stamp=100.9; b.source_age=.2;
    immediate.receive(b,1.9,100.9);
    d=immediate.query(100.9,1.91,100.9);
    assert(d.valid && d.conservative);
    b.sequence++; b.stamp=101.; b.source_age=.01;
    immediate.receive(b,2.,101.);
    d=immediate.query(101.,2.01,101.);
    assert(d.valid && !d.conservative);
    b.sequence++; b.stamp=101.1; b.valid=false; b.reason="temporary table read failure";
    immediate.receive(b,2.1,101.1);
    d=immediate.query(101.1,2.11,101.1);
    assert(d.valid && d.conservative);
    b.sequence++; b.stamp=101.2; b.valid=true; b.reason.clear();
    immediate.receive(b,2.2,101.2);
    d=immediate.query(101.2,2.21,101.2);
    assert(d.valid && !d.conservative);
    b.sequence++; b.stamp=101.3; b.valid=false; b.stage="fault";
    b.reason="只读运动采样超时：TABLE";
    immediate.receive(b,2.3,101.3);
    d=immediate.query(101.3,2.31,101.3);
    assert(d.valid && d.conservative);
    b.sequence++; b.stamp=101.4; b.valid=true; b.stage="tracking"; b.reason.clear();
    immediate.receive(b,2.4,101.4);
    d=immediate.query(101.4,2.41,101.4);
    assert(d.valid && !d.conservative);
    // A source outage keeps the existing stricter 0.3 s stop deadline.
    immediate.bind("new",2,"map");b.session="new";b.version=2;
    b.sequence=1;b.stamp=200;immediate.receive(b,2,200);
    assert(!immediate.health(2.301).empty());
    immediate.bind("new",3,"map");b.version=3;immediate.receive(b,3,200);
    b.sequence=2;b.strategy="rolling";immediate.receive(b,3.01,200.01);
    assert(!immediate.health(3.01).empty());
  }
  SecondBoxMotion m;m.bind("test",1,"map");
  auto waiting=sample(1,99.9,1.);waiting.stage="waiting";
  m.receive(waiting,.9,99.9);
  assert(!m.query(99.9,.9,99.9).active);
  auto lost=m.query(100.3,1.3,100.3);
  assert(lost.active && !lost.valid);
  m.bind("test",2,"map");m.bind("test",1,"map");
  auto a=sample(1,100,1.);
  a.mode="shadow";m.receive(a,1,100);
  assert(!m.query(100,1,100).active);
  a.mode="on";m.receive(a,1,100);
  m.receive(sample(2,100.1,.99),1.1,100.1);
  auto r=m.query(100.05,1.1,100.1);
  assert(r.active && r.valid && std::abs(r.distance-.995)<1e-9);
  assert(r.sequence==2 && r.source=="sampler");
  assert(m.query(100.05,1.1,100.1,false,.06).valid);
  // The cloud's time, not current receipt time, defines its boundary.
  assert(std::abs(m.query(100,1.1,100.1).distance-1)<1e-9);
  assert(m.query(100.15,1.1,100.15).valid);
  auto other=sample(3,100.2,.98);other.session="other";m.receive(other,1.2,100.2);
  assert(m.query(100.1,1.2,100.2).valid);
  auto shadow=sample(3,100.2,.98);shadow.mode="shadow";m.receive(shadow,1.2,100.2);
  assert(!m.query(100.1,1.2,100.2).valid);
  m.bind("test",4,"map");
  auto tracking=sample(1,101,1.);tracking.version=4;m.receive(tracking,2,101);
  tracking.sequence=2;tracking.stage="waiting";tracking.stamp=101.05;m.receive(tracking,2.05,101.05);
  assert(!m.query(101.05,2.05,101.05).valid);
  // A new task resets ownership and the failure latch, not the old publisher.
  m.bind("test",2,"map");assert(!m.query(100,1,100).active);
  a=sample(1,101,0.);a.version=2;m.receive(a,2,101);
  auto b=sample(2,101.1,-.05);b.version=2;m.receive(b,2.1,101.1);
  assert(std::abs(m.query(101.1,2.1,101.1).distance+.05)<1e-9);
  // Uncertainty is not a takeover gate: a large error estimate still drives the boundary.
  b.sequence=3;b.stamp=101.2;b.uncertainty=.06;m.receive(b,2.2,101.2);
  assert(m.query(101.1,2.2,101.2).valid);
  b.sequence=4;b.stamp=101.3;b.uncertainty=.005;m.receive(b,2.3,101.3);
  assert(m.query(101.3,2.3,101.3).valid);
  // Staleness of the motion input still fails closed.
  assert(!m.query(101.3,3.0,101.3).valid);
  // Interpolation error is accepted; extrapolation longer than 0.1 s still faults.
  m.bind("test",3,"map");
  a=sample(1,102,0.);a.version=3;a.speed=0.;a.uncertainty=.049;
  b=a;b.sequence=2;b.stamp=102.14;
  m.receive(a,3,102);m.receive(b,3.14,102.14);
  assert(m.query(102.07,3.14,102.14).valid);
  assert(m.query(102.23,3.14,102.23).valid);
  assert(!m.query(102.25,3.14,102.25).valid);
  for(int fault=0;fault<4;++fault) {
    int version=10+fault;m.bind("test",version,"map");
    a=sample(1,200,1.);a.version=version;m.receive(a,10,200);
    b=sample(2,200.1,.99);b.version=version;m.receive(b,10.1,200.1);
    if(fault==0) {assert(!m.query(200.25,10.1,200.25).valid);}
    if(fault==1) {assert(!m.query(199,10.1,200.1).valid);}
    if(fault==2) {assert(!m.query(200.1,10.5,200.2).valid);}
    if(fault==3) {assert(!m.query(200.1,10.1,200.1,true).valid);}
    b.sequence=3;b.stamp=200.15;m.receive(b,10.15,200.15);
    assert(!m.query(200.15,10.15,200.15).valid);
  }
  // A 0.1 s whole-frame span is accepted without an error-budget gate.
  m.bind("test",40,"map");
  a=sample(1,300,1.);a.version=40;m.receive(a,20,300);
  b=sample(2,300.1,.99);b.version=40;m.receive(b,20.1,300.1);
  assert(m.query(300.05,20.1,300.1,false,.1).valid);
  // Invalid acquisition spans still fail closed.
  for(int fault=1;fault<3;++fault) {
    int version=30+fault;m.bind("test",version,"map");
    a=sample(1,300,1.);a.version=version;m.receive(a,20,300);
    b=sample(2,300.1,.99);b.version=version;m.receive(b,20.1,300.1);
    const double span=fault==1 ? -.01 : fault==2 ? .2 : 0.;
    auto invalid=m.query(300.05,20.1,300.1,false,span,fault!=3);
    assert(invalid.active && !invalid.valid && !invalid.reason.empty());
    assert(!m.query(300.05,20.1,300.1).valid);
  }
  // Unverified cloud clock falls back to the fixed receipt time of that frame.
  m.bind("test",50,"map");
  a=sample(1,400,1.);a.version=50;a.qualified=false;m.receive(a,30,400);
  b=sample(2,400.1,.99);b.version=50;m.receive(b,30.1,400.1);
  auto first=m.query(10,30.1,400.1,false,0,false,400.05);
  auto later=m.query(10,30.2,400.2,false,0,false,400.05);
  assert(first.valid && later.valid && std::abs(first.distance-.995)<1e-9);
  assert(first.distance==later.distance);
  assert(!m.query(10,30.2,400.2,false,0,false).valid);
  // Fast response-driven sampling must retain older frame times beyond 100 samples.
  m.bind("test",60,"map");
  for(int i=0;i<=500;++i) {
    a=sample(i+1,500+i*.001,1-i*.0001);a.version=60;
    m.receive(a,40+i*.001,500+i*.001);
  }
  auto buffered=m.query(500.1,40.5,500.5);
  assert(buffered.valid && std::abs(buffered.distance-.99)<1e-9);
}
