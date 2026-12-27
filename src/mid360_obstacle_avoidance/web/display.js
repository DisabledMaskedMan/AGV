// Browser receipt times describe transport, not the detector's input health.
export class DisplayStats {
 constructor(){this.reset();}
 reset(){this.samples=[];this.lastAt=null;this.frame=null;}
 record(frame,bytes,now){
  this.frame=frame;this.lastAt=now;this.samples.push({at:now,bytes});this.trim(now);
 }
 trim(now){while(this.samples.length&&this.samples[0].at<now-5000)this.samples.shift();}
 view(now){
  this.trim(now);
  const span=this.samples.length>1?Math.max(.001,(now-this.samples[0].at)/1000):0;
  return {age:this.lastAt===null?null:(now-this.lastAt)/1000,
   fps:span?(this.samples.length-1)/span:0,
   mbps:span?this.samples.slice(1).reduce((sum,s)=>sum+s.bytes,0)*8/span/1e6:0};
 }
}

export function transportView(open,age,sourceFresh){
 if(!open)return {text:'网页点云通道断开 · 正在重连',className:'badge bad'};
 if(age===null)return {text:'网页点云通道已连接 · 等待显示帧',className:'badge'};
 if(age>2)return {text:sourceFresh?'网页点云传输延迟 / 中断':'网页暂无新显示帧 · 请检查雷达输入',className:'badge bad'};
 return {text:'网页点云传输正常',className:'badge good'};
}
