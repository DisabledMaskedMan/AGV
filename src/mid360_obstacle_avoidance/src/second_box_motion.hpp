#ifndef SECOND_BOX_MOTION_HPP_
#define SECOND_BOX_MOTION_HPP_
#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
#include <cstdint>

namespace mid360_obstacle_avoidance {
struct MotionSample {
  std::string source, session, map, mode, reason, qualification, stage, strategy="rolling";
  uint64_t sequence=0, version=0;
  bool valid=false, qualified=false;
  double stamp=0, distance=0, speed=0, uncertainty=0, clock_uncertainty=0, source_age=0;
};
struct MotionQuery {
  bool active=false, valid=false, conservative=false;
  double distance=0, uncertainty=0, speed=0;
  uint64_t sequence=0;
  std::string reason, source;
};

// Hard failures belong to the task; immediate timing gaps use bounded conservative detection.
class SecondBoxMotion {
public:
  void bind(const std::string & session, uint64_t version, const std::string & map) {
    if (session!=session_ || version!=version_ || map!=map_) {
      session_=session; version_=version; map_=map;
      samples_.clear(); active_=false; waiting_=false; source_.clear(); qualification_.clear(); error_.clear();
      strategy_.clear(); timing_reason_.clear(); degraded_since_=-1; sequence_=0; received_=-1; engaged_=-1;
    }
  }
  void receive(const MotionSample & s, double steady, double wall) {
    if (s.session!=session_ || s.version!=version_ || s.map!=map_) {return;}
    if (s.mode!="on") {
      if (active_) {error_="Active motion compensation cannot change mode within a task";}
      return;
    }
    if ((s.strategy!="rolling" && s.strategy!="immediate") ||
        (!strategy_.empty() && s.strategy!=strategy_)) {
      active_=true; error_="Motion strategy changed or is invalid"; return;
    }
    strategy_=s.strategy;
    if (s.stage!="waiting" && s.stage!="tracking") {
      if (s.strategy=="immediate" && s.stage=="fault" && !s.valid &&
          (s.reason.find("超时")!=std::string::npos || s.reason.find("未就绪")!=std::string::npos ||
           s.reason.find("未更新")!=std::string::npos || s.reason.find("只读")!=std::string::npos)) {
        strategy_="immediate";waiting_=true;active_=true;source_=s.source;
        qualification_=s.qualification;sequence_=s.sequence;received_=steady;
        timing_reason_=s.reason;return;
      }
      active_=true; error_="Invalid motion stage: "+s.reason; return;
    }
    if (active_ && s.stage=="waiting") {error_="Motion cannot return to waiting after takeover";return;}
    waiting_=true;
    if (s.stage=="tracking") {if(!active_) {engaged_=steady;} active_=true;}
    if (s.source.empty() || (!source_.empty() && s.source!=source_) ||
        (!qualification_.empty() && s.qualification!=qualification_)) {
      error_="Motion publisher or qualification changed within a task"; return;
    }
    if (s.sequence<=sequence_) {return;}
    source_=s.source; qualification_=s.qualification; sequence_=s.sequence; received_=steady;
    // Error estimates are not takeover gates; only validity and data freshness are.
    if (!s.valid) {
      if (strategy_=="immediate") {timing_reason_=s.reason.empty() ? "Motion estimate temporarily unavailable" : s.reason;return;}
      error_="Invalid second-box motion: "+s.reason; return;
    }
    for(double v:{s.stamp,s.distance,s.speed,s.uncertainty,s.clock_uncertainty,s.source_age}) {
      if (!std::isfinite(v)) {error_="Non-finite second-box motion input";return;}
    }
    received_=steady;
    if (s.uncertainty<0 || s.clock_uncertainty<0 || s.source_age<0) {
      error_="Invalid second-box motion timing values";return;
    }
    if (s.source_age>.15 || wall-s.stamp>.3 || s.stamp-wall>.02) {
      if (strategy_=="immediate") {timing_reason_="Second-box motion timing or staleness exceeded";return;}
      error_="Second-box motion timing or staleness exceeded";return;
    }
    timing_reason_.clear();
    if (s.stage=="waiting") {return;}
    if (!samples_.empty() && s.stamp<=samples_.back().stamp) {
      if (strategy_=="immediate") {timing_reason_="Out-of-order second-box motion input";return;}
      error_="Out-of-order second-box motion input";return;
    }
    samples_.push_back(s);
    // Preserve a time window even when TABLE responds faster than 20 Hz.
    while(samples_.size()>20000 || (samples_.size()>2 &&
          samples_.back().stamp-samples_.front().stamp>2.)) {samples_.pop_front();}
  }
  MotionQuery query(double stamp, double steady, double wall, bool duplicate=false, double span=0,
                    bool cloud_clock_consistent=true, double cloud_received_wall=0) {
    MotionQuery r; r.active=active_;
    if(!active_ && !waiting_) {return r;}
    r.reason=health(steady, duplicate);
    if(!r.reason.empty()) {error_=r.reason;r.active=true;return r;}
    if(!active_) {return r;}
    if(strategy_=="immediate" && !timing_reason_.empty())
      return alignment_failure(r, timing_reason_, steady);
    if(!std::isfinite(span) || span<0 || span>.15) {
      r.reason="Invalid point-cloud acquisition span";error_=r.reason;return r;
    }
    // Fallback belongs to this frame, never the time of a later timer callback.
    const double eff=cloud_clock_consistent ? stamp : cloud_received_wall;
    if(r.reason.empty() && (!std::isfinite(eff) || wall-eff>.5 || eff-wall>.02)) {
      r.reason="Point-cloud clock is not aligned with motion history";
    }
    if(!r.reason.empty()) {error_=r.reason;r.active=true;return r;}
    // A buffered cloud acquired before takeover keeps its original geometry;
    // never apply a future pose to it. This grace ends after 0.3 seconds.
    if(strategy_!="immediate" && !samples_.empty() && eff<samples_.front().stamp &&
        samples_.front().stamp-eff<=.3 && steady-engaged_<=.3 && wall-eff<=.3) {
      r.active=false; return r;
    }
    if(samples_.empty() || eff<samples_.front().stamp) {
      return alignment_failure(r, "Point cloud predates qualified motion history", steady);
    }
    auto hi=std::lower_bound(samples_.begin(),samples_.end(),eff,
      [](const MotionSample & s,double t){return s.stamp<t;});
    if(hi!=samples_.end()) {
      r.sequence=hi->sequence;r.source=hi->source;
      r.uncertainty=hi->uncertainty;r.speed=std::abs(hi->speed);
      // A measured pose at exactly this frame time does not depend on the
      // preceding interval. Only interpolation needs the 0.15 s gap check.
      if(hi==samples_.begin() || hi->stamp==eff) {r.distance=hi->distance;}
      else {
        const auto & lo=*std::prev(hi);
        if(hi->stamp-lo.stamp>.15) {return alignment_failure(r, "Gap in motion history", steady);}
        const double gap=hi->stamp-lo.stamp;
        r.uncertainty=std::max(lo.uncertainty,hi->uncertainty)+gap*gap/8.;
        r.speed=std::max(std::abs(lo.speed),std::abs(hi->speed))+gap/2.;
        r.distance=lo.distance+(hi->distance-lo.distance)*(eff-lo.stamp)/(hi->stamp-lo.stamp);
      }
    } else {
      const auto & last=samples_.back();
      r.sequence=last.sequence;r.source=last.source;
      r.speed=std::abs(last.speed);
      double dt=eff-last.stamp, advance=last.speed*dt;
      r.speed+=dt;  // speed at the cloud header can grow during extrapolation
      // Never extrapolate across a delivery gap. Immediate uses conservative geometry.
      if(dt>.1) {
        return alignment_failure(r, "Motion extrapolation exceeded 0.1 s", steady);
      }
      r.distance=last.distance-advance;
      r.uncertainty=last.uncertainty+std::abs(advance)+.5*dt*dt;
    }
    // One ROI is used for the complete cloud. Account for all motion from
    // the header time to its final point, including acceleration at standstill.
    r.uncertainty+=r.speed*span+.5*span*span;
    degraded_since_=-1; r.valid=true;return r;
  }
  std::string health(double steady, bool duplicate=false) {
    if (!active_ && !waiting_) {return {};}
    if (error_.empty() && duplicate) {error_="Multiple second-box motion publishers";}
    if (error_.empty() && (received_<0 || steady-received_>.3)) {error_="Second-box motion input stale";}
    return error_;
  }
  bool immediate() const {return strategy_=="immediate";}
private:
  MotionQuery alignment_failure(MotionQuery r, const std::string & reason, double steady) {
    r.reason=reason;
    if (strategy_!="immediate") {error_=reason;return r;}
    if (degraded_since_<0) {degraded_since_=steady;}
    r.valid=true;r.conservative=true;return r;
  }
  std::string session_, map_, source_, qualification_, error_, timing_reason_;
  std::string strategy_;
  double degraded_since_=-1;
  uint64_t version_=0, sequence_=0;
  bool active_=false, waiting_=false;
  double received_=-1, engaged_=-1;
  std::deque<MotionSample> samples_;
};
}
#endif
