// Geometry kernels only. No sockets, controller state, thresholds or random RNG.
// NumPy supplies the original sample sequence and argsort tie ordering.
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>
namespace py=pybind11;
extern "C" void dgesdd_(const char*,const int*,const int*,double*,const int*,double*,double*,const int*,double*,const int*,double*,const int*,int*,int*);
extern "C" void dsyevd_(const char*,const char*,const int*,double*,const int*,double*,double*,const int*,int*,const int*,int*);
using V=Eigen::Vector2d;
using Points=std::vector<V>;
using Array=py::array_t<double,py::array::c_style|py::array::forcecast>;
using Ints=py::array_t<int64_t,py::array::c_style|py::array::forcecast>;
constexpr double pi=3.14159265358979323846;
Points read(Array a) {
 if(a.ndim()!=2||a.shape(1)!=2)throw std::invalid_argument("expected (N,2) points");
 auto p=a.unchecked<2>();Points out;out.reserve(a.shape(0));
 for(ssize_t i=0;i<a.shape(0);++i)out.emplace_back(p(i,0),p(i,1));return out;
}
py::array_t<double> array(const Points& p) {
 py::array_t<double> a({ssize_t(p.size()),ssize_t(2)});auto q=a.mutable_unchecked<2>();
 for(size_t i=0;i<p.size();++i){q(i,0)=p[i].x();q(i,1)=p[i].y();}return a;
}
double quantile(std::vector<double> x,double q) {
 if(x.empty())return NAN;double rank=(x.size()-1)*q/100.;size_t lo=std::floor(rank),hi=std::ceil(rank);
 std::nth_element(x.begin(),x.begin()+lo,x.end());double low=x[lo];
 if(hi==lo)return low;std::nth_element(x.begin(),x.begin()+hi,x.end());return low+(rank-lo)*(x[hi]-low);
}
double angle(V a,V b){return std::acos(std::clamp(std::abs(a.dot(b)),0.,1.));}
struct Line {V n,dir;double d=0,coverage=0,rms=0;Points support;std::vector<size_t> indices;};
Line tls(const Points& p,bool front=false,V axis=V(1,0)) {
 if(p.size()<2)throw std::invalid_argument("TLS needs at least two points");
 V c=V::Zero();for(auto x:p)c+=x;c/=double(p.size());Line out;
 if(front){Eigen::Matrix2d cov=Eigen::Matrix2d::Zero();for(auto x:p){V z=x-c;cov+=z*z.transpose();}
  // Use the board's LAPACK drivers also used by NumPy: preserve decisions at
  // exact angular boundaries without expanding a recognition tolerance.
  char job='V',uplo='L';int two=2,lwork=64,liwork=16,info=0;double values[2],work[64];int iwork[16];
  dsyevd_(&job,&uplo,&two,cov.data(),&two,values,work,&lwork,iwork,&liwork,&info);
  if(info)throw std::runtime_error("TLS dsyevd failed");
  out.n=cov.col(0);if(out.n.dot(axis)<0)out.n=-out.n;out.dir=V(out.n.y(),-out.n.x());out.d=-out.n.dot(c);
 }else{
  Eigen::Matrix<double,Eigen::Dynamic,2> work(p.size(),2);for(size_t i=0;i<p.size();++i)work.row(i)=(p[i]-c).transpose();
  int m=int(p.size()),two=2,lwork=-1,info=0,iw[16];double singular[2],vt[4],query;char job='S';std::vector<double> u(m*2);
  dgesdd_(&job,&m,&two,work.data(),&m,singular,u.data(),&m,vt,&two,&query,&lwork,iw,&info);
  lwork=int(query);std::vector<double> scratch(lwork);
  dgesdd_(&job,&m,&two,work.data(),&m,singular,u.data(),&m,vt,&two,scratch.data(),&lwork,iw,&info);
  if(info)throw std::runtime_error("TLS dgesdd failed");out.dir=V(vt[0],vt[2]).normalized();
  out.n=V(-out.dir.y(),out.dir.x());out.d=-out.n.dot(c);
 }return out;
}
std::vector<size_t> support(const Points& p,V n,double d,double threshold) {
 std::vector<size_t> ids;for(size_t i=0;i<p.size();++i)if(std::abs(p[i].dot(n)+d)<=threshold)ids.push_back(i);return ids;
}
Points subset(const Points& p,const std::vector<size_t>& ids){Points w;w.reserve(ids.size());for(auto i:ids)w.push_back(p[i]);return w;}
double coverage(const Points& p,V direction,bool full=false){std::vector<double> x;for(auto a:p)x.push_back(a.dot(direction));
 if(full){auto r=std::minmax_element(x.begin(),x.end());return *r.second-*r.first;}return quantile(x,95)-quantile(x,5);}
bool occupied(const Points& p,V dir,double low,double high) {
 int bins=0;for(int b=0;b<6;++b){double a=low+(high-low)*b/6.,z=b==5?high:low+(high-low)*(b+1)/6.;
  for(auto x:p)if(x.dot(dir)>=a&&x.dot(dir)<=z){++bins;break;}}return bins>=4;
}
py::dict line_dict(const Line& l){py::dict d;d["normal"]=py::make_tuple(l.n.x(),l.n.y());d["direction"]=py::make_tuple(l.dir.x(),l.dir.y());
 d["d"]=l.d;d["coverage"]=l.coverage;d["rms"]=l.rms;d["support_points"]=array(l.support);d["indices"]=l.indices;d["inliers"]=l.support.size();return d;}
py::tuple hypotheses(Array input,Ints samples,double threshold,double cosine,bool front,Array ax) {
 Points p=read(input),models;std::vector<double> offsets;std::vector<int64_t> counts;auto ids=samples.unchecked<2>();auto av=ax.unchecked<1>();V axis(av(0),av(1));
 {py::gil_scoped_release release;
 for(ssize_t i=0;i<samples.shape(0);++i){V start=p.at(ids(i,0)),delta=p.at(ids(i,1))-start;double len=delta.norm();
  if(front?len<.05:len<=std::max(.05,2*threshold))continue;V dir=delta/len,n(-dir.y(),dir.x());
  if(front){if(n.dot(axis)<0)n=-n;if(n.dot(axis)<cosine)continue;}else if(std::abs(dir.x())<cosine)continue;
  double d=-n.dot(start);if(front&&d>=0)continue;int64_t votes=0;for(auto x:p)votes+=std::abs(x.dot(n)+d)<=threshold;
  models.push_back(n);offsets.push_back(d);counts.push_back(votes);
 }}
 return py::make_tuple(array(models),py::cast(offsets),py::cast(counts));
}
py::dict refine_candidates(Array input,Array ns,Array ds,Ints order,double threshold,int minimum,double mincoverage,double cosine,bool front,Array ax,Array lat,double maxrms){
 Points p=read(input),normals=read(ns);auto off=ds.unchecked<1>();auto ord=order.unchecked<1>();auto av=ax.unchecked<1>(),lv=lat.unchecked<1>();V axis(av(0),av(1)),lateral(lv(0),lv(1));
 std::vector<Line> candidates,refined;std::set<std::vector<size_t>> seen;std::string error;
 {py::gil_scoped_release release;
 for(ssize_t oi=0;oi<order.shape(0);++oi){size_t k=ord(oi);V n=normals[k];double d=off(k);auto ids=support(p,n,d,threshold);if(int(ids.size())<minimum)break;
  if(!front){if(n.y()<0){n=-n;d=-d;}bool duplicate=false;for(auto& c:candidates)if(std::abs(n.dot(c.n))>=std::cos(2*pi/180)&&std::abs(d-c.d)<2*threshold){duplicate=true;break;}if(duplicate)continue;}
  if(!seen.insert(ids).second)continue;
  if(front){bool same=false;for(auto& c:refined)if(std::abs(d-c.d)<threshold*2&&n.dot(c.n)>std::cos(5*pi/180)){
    size_t overlap=0,a=0,b=0;while(a<ids.size()&&b<c.indices.size()){if(ids[a]==c.indices[b]){++overlap;++a;++b;}else if(ids[a]<c.indices[b])++a;else ++b;}
    if(overlap>=.8*ids.size()){same=true;break;}}
   if(same)continue;if(refined.size()>=32){error="front_complex_scene";break;}Line r;r.n=n;r.d=d;r.indices=ids;refined.push_back(r);}
  Line fit=tls(subset(p,ids),front,axis);ids=support(p,fit.n,fit.d,threshold);if(int(ids.size())<minimum)continue;
  auto work=subset(p,ids);fit=tls(work,front,axis);fit.indices=ids;fit.support=std::move(work);
  if(front){fit.coverage=coverage(fit.support,lateral,true);double sum=0;for(auto x:fit.support)sum+=std::pow(x.dot(fit.n)+fit.d,2);fit.rms=std::sqrt(sum/fit.support.size());
   if(fit.n.dot(axis)<cosine||fit.d>=0||fit.rms>maxrms||fit.coverage<mincoverage)continue;
   bool duplicate=false;for(auto& c:candidates)if(std::abs(fit.d-c.d)<.05&&std::abs(fit.n.dot(c.n))>std::cos(2*pi/180)){duplicate=true;break;}if(duplicate)continue;
  }else{if(std::abs(fit.dir.x())<cosine)continue;std::vector<double> along;for(auto x:fit.support)along.push_back(x.dot(fit.dir));double lo=quantile(along,5),hi=quantile(along,95);fit.coverage=hi-lo;
   if(fit.coverage<mincoverage||!occupied(fit.support,fit.dir,lo,hi))continue;if(fit.n.y()<0){fit.n=-fit.n;fit.d=-fit.d;}}
  candidates.push_back(std::move(fit));if(!front&&candidates.size()>=8)break;
 }
 if(front)std::stable_sort(candidates.begin(),candidates.end(),[](const Line&a,const Line&b){if(a.support.size()!=b.support.size())return a.support.size()>b.support.size();return a.rms<b.rms;});
 }
 py::list result;for(auto& c:candidates)result.append(line_dict(c));py::dict out;out["candidates"]=result;out["refined_count"]=refined.size();out["error"]=error;return out;
}
py::list startup_candidates(Array input,Ints samples,double threshold,int min_inliers,double mincoverage,int max_candidates,Array ax,double tolerance,bool constrained){
 auto p=read(input);auto ids=samples.unchecked<2>();auto av=ax.unchecked<1>();V axis(av(0),av(1));std::vector<Line> candidates,selected;
 {py::gil_scoped_release release;
 for(ssize_t i=0;i<samples.shape(0);++i){V start=p.at(ids(i,0)),delta=p.at(ids(i,1))-start;double length=delta.norm();if(length<std::max(.05,threshold*2))continue;V dir=delta/length;
  if(constrained&&std::min(angle(dir,axis),angle(dir,V(-axis.y(),axis.x())))>tolerance)continue;
  V n(-dir.y(),dir.x());double d=-n.dot(start);auto mask=support(p,n,d,threshold);if(int(mask.size())<min_inliers)continue;
  auto fit=tls(subset(p,mask));mask=support(p,fit.n,fit.d,threshold);if(int(mask.size())<min_inliers)continue;
  fit.support=subset(p,mask);fit.indices=mask;std::vector<double> along;for(auto x:fit.support)along.push_back(x.dot(fit.dir));double lo=quantile(along,5),hi=quantile(along,95);fit.coverage=hi-lo;
  if(fit.coverage<mincoverage||(hi>lo&&!occupied(fit.support,fit.dir,lo,hi)))continue;
  bool duplicate=false;for(auto& c:candidates)if(angle(fit.dir,c.dir)<=2*pi/180&&std::min(std::abs(fit.d-c.d),std::abs(fit.d+c.d))<=threshold*2){duplicate=true;
    if(fit.support.size()*fit.coverage>c.support.size()*c.coverage)c=std::move(fit);break;}
  if(!duplicate)candidates.push_back(std::move(fit));
 }
 std::stable_sort(candidates.begin(),candidates.end(),[](const Line&a,const Line&b){return a.support.size()*a.coverage>b.support.size()*b.coverage;});
 std::map<int,int> counts;std::map<int,std::vector<double>> offsets;std::set<size_t> chosen;int cap=std::max(4,int(std::ceil(max_candidates/4.)));
 for(size_t i=0;i<candidates.size();++i){auto& c=candidates[i];double a=std::fmod(std::atan2(c.dir.y(),c.dir.x())+pi,pi);int bucket=int(std::floor(a/(10*pi/180)));if(counts[bucket]>=cap)continue;
  double d=c.d;if(c.n.x()<-1e-9||(std::abs(c.n.x())<=1e-9&&c.n.y()<0))d=-d;bool duplicate=false;for(double z:offsets[bucket])if(std::abs(d-z)<std::max(.1,threshold*4)){duplicate=true;break;}
  if(duplicate)continue;chosen.insert(i);selected.push_back(c);++counts[bucket];offsets[bucket].push_back(d);if(int(selected.size())>=max_candidates)break;
 }
 if(int(selected.size())<max_candidates)for(size_t i=0;i<candidates.size();++i)if(!chosen.count(i)){selected.push_back(candidates[i]);if(int(selected.size())>=max_candidates)break;}
 }
 py::list out;for(auto& c:selected)out.append(line_dict(c));return out;
}
py::dict evaluate(Array input,Array origin,double yaw,double length,double width,double threshold){
 Points p=read(input);auto o=origin.unchecked<1>();V start(o(0),o(1)),axis(std::cos(yaw),std::sin(yaw)),left(-axis.y(),axis.x()),right=start-width*left;
 std::array<V,3> starts={start,start,right},ends={right,start+length*axis,right+length*axis};std::array<double,3> sizes={width,length,length};
 py::array_t<double> residual(p.size());py::array_t<bool> inliers(p.size());auto r=residual.mutable_unchecked<1>();auto m=inliers.mutable_unchecked<1>();std::array<std::vector<double>,3> params;double sum=0;int total=0;
 {py::gil_scoped_release release;for(size_t i=0;i<p.size();++i){double best=INFINITY,tbest=0;int assignment=0;
  for(int k=0;k<3;++k){V segment=ends[k]-starts[k];double len2=segment.squaredNorm(),t=len2<=1e-12?0:std::clamp((p[i]-starts[k]).dot(segment)/len2,0.,1.);double d=(p[i]-(starts[k]+t*segment)).norm();
   if(d<best){best=d;assignment=k;tbest=t;}}
  r(i)=best;m(i)=best<=threshold;if(m(i)){params[assignment].push_back(tbest);sum+=best*best;++total;}
 }}
 py::tuple covers(3),supports(3);for(int k=0;k<3;++k){supports[k]=params[k].size();covers[k]=params[k].size()>=2?(quantile(params[k],95)-quantile(params[k],5))*sizes[k]:0.;}
 py::dict out;out["residual"]=residual;out["inliers"]=inliers;out["inlier_count"]=total;out["supports"]=supports;out["coverages"]=covers;out["rms"]=total?std::sqrt(sum/total):INFINITY;return out;
}
py::array_t<double> voxel(Array input,double size){auto p=read(input);if(size<=0)return array(p);std::map<std::pair<int64_t,int64_t>,std::pair<V,size_t>> bins;
 {py::gil_scoped_release release;for(auto x:p){auto key=std::make_pair(int64_t(std::floor(x.x()/size)),int64_t(std::floor(x.y()/size)));auto it=bins.find(key);if(it==bins.end())bins.emplace(key,std::make_pair(x,size_t(1)));else{it->second.first+=x;++it->second.second;}}
 p.clear();for(auto& kv:bins)p.push_back(kv.second.first/double(kv.second.second));}return array(p);
}
py::array_t<double> scan(Array input,double start,double step,double low,double high,double yaw){
 auto raw=input.unchecked<1>();Points points;{py::gil_scoped_release release;for(ssize_t i=0;i<input.size();++i){double r=raw(i)/1000.;if(!std::isfinite(r)||r<low||r>high)continue;double a=start+i*step+yaw;points.emplace_back(r*std::cos(a),r*std::sin(a));}}return array(points);
}
double projection_median(const Points& p,V normal){std::vector<double> values;values.reserve(p.size());for(auto x:p)values.push_back(x.dot(normal));return quantile(values,50);}
double line_angle(double a){double r=std::fmod(a+pi/2,pi);if(r<0)r+=pi;return r-pi/2;}
PYBIND11_MODULE(_native,m){m.attr("API_VERSION")=2;m.attr("BUILD_VERSION")=HEAD_BUILD_VERSION;
 m.def("hypotheses",&hypotheses);m.def("refine_candidates",&refine_candidates);m.def("startup_candidates",&startup_candidates);m.def("evaluate",&evaluate);m.def("voxel",&voxel);m.def("scan",&scan);
 m.def("tls",[](Array p){Line l;auto points=read(p);{py::gil_scoped_release release;l=tls(points);}return line_dict(l);});
 m.def("projection_stats",[](Array input,Array normal){auto points=read(input);auto n=normal.unchecked<1>();V axis(n(0),n(1));double median,rms;
  {py::gil_scoped_release release;median=projection_median(points,axis);double sum=0;for(auto p:points){double z=p.dot(axis)-median;sum+=z*z;}rms=std::sqrt(sum/points.size());}
  return py::make_tuple(median,rms);
 });
 m.def("score_pairs",[](py::list left,py::list right,std::vector<double> ly,std::vector<double> ry,std::vector<double> lrms,std::vector<double> rrms,double nominal,double width_tolerance,double parallel){
  std::vector<Points> ls,rs;for(auto a:left)ls.push_back(read(py::cast<Array>(a)));for(auto a:right)rs.push_back(read(py::cast<Array>(a)));std::vector<std::array<double,6>> pairs;
  {py::gil_scoped_release release;for(size_t l=0;l<ls.size();++l)for(size_t r=0;r<rs.size();++r){double delta=std::abs(line_angle(ly[l]-ry[r]));if(delta>parallel)continue;
    double theta=line_angle(ly[l]+.5*line_angle(ry[r]-ly[l]));V n(-std::sin(theta),std::cos(theta));double dl=projection_median(ls[l],n),dr=-projection_median(rs[r],n),width=dl+dr;
    if(std::min(dl,dr)<=0||std::abs(width-nominal)>width_tolerance+1e-9)continue;
    pairs.push_back({lrms[l]+rrms[r]+.2*delta,dl,dr,double(l),double(r),width});}}
  return pairs;
 });
 m.def("roi_records",[](Array input,double amin,double amax,double rmin,double rmax){
  auto rows=input.unchecked<2>();std::vector<size_t> ids;
  {py::gil_scoped_release release;for(ssize_t i=0;i<input.shape(0);++i){double degrees=rows(i,1)*(180./pi);
    if(degrees>=amin&&degrees<=amax&&rows(i,2)>=rmin&&rows(i,2)<=rmax)ids.push_back(i);}}
  py::array_t<double> output({ssize_t(ids.size()),ssize_t(5)});auto out=output.mutable_unchecked<2>();
  for(size_t i=0;i<ids.size();++i)for(int j=0;j<5;++j)out(i,j)=rows(ids[i],j);return output;
 });
 m.def("transform",[](Array input,Array laser,Array level,Array translation,Array pose){
  auto points=read(input);auto a=laser.unchecked<2>(),b=level.unchecked<2>();auto t=translation.unchecked<1>(),map=pose.unchecked<1>();
  Eigen::Matrix3d rotation,leveling;Eigen::Vector3d shift(t(0),t(1),t(2));
  for(int i=0;i<3;++i)for(int j=0;j<3;++j){rotation(i,j)=a(i,j);leveling(i,j)=b(i,j);}
  double c=std::cos(map(2)),s=std::sin(map(2)),x=map(0),y=map(1);
  {py::gil_scoped_release release;for(auto& p:points){auto z=(leveling*(rotation*Eigen::Vector3d(p.x(),p.y(),0.)+shift)).eval();
    p=V(z.x()*c-z.y()*s+x,z.x()*s+z.y()*c+y);}}return array(points);
 });
 m.def("scan_records",[](Array input,double start,double step,double low,double high){
  auto raw=input.unchecked<1>();std::vector<std::array<double,5>> rows;
  {py::gil_scoped_release release;for(ssize_t i=0;i<input.size();++i){double r=raw(i)/1000.;if(!std::isfinite(r)||r<low||r>high)continue;
   double a=start+i*step;rows.push_back({double(i),a,r,r*std::cos(a),r*std::sin(a)});}}
  py::array_t<double> output({ssize_t(rows.size()),ssize_t(5)});auto out=output.mutable_unchecked<2>();
  for(size_t i=0;i<rows.size();++i)for(int j=0;j<5;++j)out(i,j)=rows[i][j];return output;
 });
}
