// Offline: the real LadderController + S1LossWindow (VRX) and RcAgent + AirClock (camera), both with
// the real settings files, over the signal of real flights. Modelled: the air, the encoder, the FEC count.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>
#include "air_clock.h"
#include "chip_pace.h"
#include "drone_config.h"
#include "ladder_controller.h"
#include "mabur/profile.h"
#include "mabur/rc_proto.h"
#include "rc_agent.h"
#include "s1_loss.h"
#include "gs_config.h"
using namespace mabur; using namespace mabur::rc;
struct Opt { bool real=false; bool only20=false; int chip=145; double pace=0, idrmin=100; double ackhold=0,ackw=0,popage=0,ackrate=0; double age=0; bool flush=false, reprice=false; int retries=0; double weakoff=0; double ov01=-1; std::vector<double> floors; double D=0,sig=4,tau=80,brate=0.02,blen=150,bdep=25,upx=0; int seeds=4; double budget=0,lim=100,nk2=2,limx=60,retry=300,life=0,askms=50,loc=0,tick=100,idrov=0; std::string bins; };
struct Act:Actuator{ AppliedOp op; int kbps=1000,fps=30; uint64_t now=0; int idr=0; std::deque<std::pair<uint64_t,int>> q; std::vector<uint8_t> ctl;
  void apply_op(const AppliedOp&o)override{op=o;} void send_control(const std::vector<uint8_t>&f)override{ctl=f;}
  bool set_bitrate_kbps(int k)override{q.push_back({now+50,k});return true;} bool set_roi_qp(int)override{return true;} bool set_fps(int f)override{fps=f;return true;}
  void request_idr()override{idr=1;} void retune(uint8_t,const char*)override{} bool set_record(bool)override{return true;} };
struct Body{int frame,layer;bool rep;double t;int m=0,bw=20,tries=1;double tc=0;};
struct Frame{double cap;int layer,need,rep,got=0,sent=0,lost=0,queued=0;bool idr=false,done=false,dead=false;double tdone=0,tlast=0;int nack=0;};
static double thr(int mcs,int bw){ static const double t[8]={7,10,12,16,19,23,25,26}; return t[mcs]+(bw==40?3:0);} // signal % where half the packets go
struct Res{ std::vector<double> lat; double bytes=0,secs=0; int slow=0,n1=0; double maxgap=0; int freezes=0; std::map<int,std::vector<double>> mb,fp; double qmax=0; int downs=0; std::map<int,std::array<double,2>> pre; };
static void run(const std::string&file,const maburgs::Config&gc,const Config&dc0,const Opt&o,unsigned seed,Res&R){
  std::ifstream in(file); int fps0,cap; in>>fps0>>cap; std::vector<std::array<double,4>> tr; std::array<double,4> x; while(in>>x[0]>>x[1]>>x[2]>>x[3])tr.push_back(x);
  if(tr.size()<10)return; const double WU=12000; for(auto&a:tr)a[0]+=WU/1000; tr.insert(tr.begin(),{0,tr[0][1],0,0}); const double T=tr.back()[0]*1000;
  Config dc=dc0; if(o.budget>0)dc.encoder.airtime_budget=o.budget;
  auto lc=gc.link.ladder_cfg; lc.rssi_floor_dbm=o.floors; if(o.ov01>=0)for(int i=0;i<2;i++)lc.ladder[i].overhead_base=lc.ladder[i].overhead_enh=o.ov01;
  maburgs::LadderController L(lc); Act act; RcAgent ag(dc,act); AirClock clk(256);
  std::mt19937 g(seed); std::normal_distribution<double> N(0,1); std::uniform_real_distribution<double> U(0,1);
  const uint64_t B=100000; act.now=B; ag.tick(B,RadioHealth{}); Disc d; d.vrx_nonce=0x1234; d.seq=1; auto w=pack_disc(d); ag.on_rc_frame(w.data(),w.size(),B);
  auto ack=parse_disc_ack(act.ctl.data(),act.ctl.size()); if(!ack){puts("no link");exit(1);} ag.note_arm_state(true,B); if(cap)ag.set_camera_limits(fps0,cap);
  L.restore((int)lc.ladder.size()-3,0);
  maburgs::S1LossWindow wb,we,rb,re,wp; uint64_t eb=0,ab=0,ee=0,ae=0,rbe=0,rba=0,ree=0,rea=0,pe=0,pa=0,pb=0;
  std::deque<Body> q,chip; ChipPace cp; double cp_sleep=-1; std::vector<Frame> F; std::deque<int> open; double fade=0,air_free=0,next_f=0,burst_end=-1,last_show=0; int probe_last=-1; bool chain=true; double last_idr=-1e9,want_idr=-1,idr_go=-1; int fcount=0; size_t ti=0; uint32_t seq=2; double lastpkt=0; bool any=false; double depth=0;
  std::deque<std::pair<double,std::vector<uint8_t>>> up; int lastrung=3; std::vector<double> show; std::vector<std::pair<double,double>> shown; uint32_t gen=0; std::deque<std::pair<double,int>> nk; double probecnt=0; uint64_t idrep=0;
  double rs_ema=NAN; const double rho=std::exp(-1.0/o.tau),k1=std::sqrt(1-rho*rho); int lastbpsmcs=-1; double secb=0; size_t shi=0; double ackhold=-1;
  auto sigat=[&](double t){ while(ti+1<tr.size()&&tr[ti+1][0]*1000<=t)ti++; size_t j=std::min(ti+1,tr.size()-1); double a=tr[ti][0]*1000,b=tr[j][0]*1000; double f=b>a?(t-a)/(b-a):0; return tr[ti][1]+(tr[j][1]-tr[ti][1])*std::min(1.0,f);};
  auto per=[&](double s,int m,int bw){return 1/(1+std::exp((s-thr(m,bw))/0.8));};
  const int tph=(int)(seed%97); bool armed=false; double bump=0; // RefreshRequester: one request outstanding, asked again after `retry`; the epoch rides in every RCF (20 a second)
  auto ask=[&](double t){ bump=t; double w=t+6+(o.askms<50?0:50*U(g)); while(U(g)<per(sigat(t)-o.D-o.upx,0,20)&&w<t+400)w+=o.askms; if(want_idr<0)want_idr=w; };
  auto lose_chain=[&](double t){ chain=false; if(!armed){armed=true;ask(t);} };
  for(double t=0;t<T;t+=1){
    uint64_t now=B+(uint64_t)t; act.now=now; fade=fade*rho+k1*N(g); if(burst_end<t&&U(g)<o.brate/1000){burst_end=t+o.blen*(-std::log(1-U(g)));depth=o.bdep*U(g);}
    const double s0=sigat(t), s=s0-o.D+o.sig*fade-(burst_end>t?depth:0);
    while(!act.q.empty()&&act.q.front().first<=now){act.kbps=act.q.front().second;act.q.pop_front();}
    while(!up.empty()&&up.front().first<=t){ if(U(g)>=std::min(1.0,per(s-o.upx,0,20))) ag.on_rc_frame(up.front().second.data(),up.front().second.size(),now); up.pop_front(); }
    if((int)t%100==0){RadioHealth h;h.txq_depth=q.size();h.txq_cap=256;ag.tick(now,h);}
    const auto&op=act.op; const int mcs=op.ladder[0].mcs,bw=op.ladder[0].bw; const bool ht40=bw==40;
    auto rate=[&](int m,bool w40){return phy_rate_mbps(ladder_from(PhyMode::HT,m,w40?40:20)[0])*(w40?dc.air_clock.efficiency_40[m]:dc.air_clock.efficiency_20[m]);};
    const double rt=rate(mcs,ht40); clk.set_rates(rt,rt,rt,0);
    if(lastbpsmcs!=mcs*100+bw){ if(lastbpsmcs>=0&&(mcs*100+bw)<lastbpsmcs&&o.flush&&q.size()*1420*8/rt/1000>60){ // too much waiting for the new speed
          for(auto&b:q){auto&f=F[b.frame]; if(!f.done){f.dead=true; if(f.layer==0)lose_chain(t);} } q.clear(); }
      lastbpsmcs=mcs*100+bw; }
    if(armed&&t-bump>=o.retry)ask(t);
    // the camera serves a request on its next tick, then the encoder on its next picture
    if(want_idr>=0&&t>=want_idr&&idr_go<0&&(o.tick<=0||(int)(t+tph)%(int)o.tick==0)&&t-last_idr>o.idrmin)idr_go=t;
    // encoder
    if(t>=next_f){ next_f=std::max(next_f+1000.0/act.fps,t); const bool idr=idr_go>=0||act.idr; act.idr=0;
      if(idr){want_idr=-1;idr_go=-1;last_idr=t;fcount=0;}
      const int layer=idr?0:(fcount%2); fcount++; double by=act.kbps*1000.0/8/act.fps*(layer?0.8:1.2)*std::exp(.18*N(g)); if(idr)by=std::max(4500.0,by*1.6);
      const double backlog_real=q.size()*1420*8/rt; // us
      const double back=o.reprice?backlog_real:clk.backlog_us(now*1000);
      bool drop=layer==1&&(op.shed[1]||back>=25000);
      if(o.age>0&&!drop&&backlog_real>o.age*1000&&!idr){ drop=true; if(layer==0)lose_chain(t); }
      if(!drop){ Frame f; f.cap=t; f.layer=layer; f.idr=idr; f.need=std::max(1,(int)std::ceil(by/1328)); f.rep=(int)std::ceil(f.need*(idr&&o.idrov>0?std::max(o.idrov,(double)op.fec_ov_base):(layer?op.fec_ov_enh:op.fec_ov_base))); f.queued=f.need+f.rep; int id=F.size(); F.push_back(f); open.push_back(id);
        for(int i=0;i<f.need+f.rep;i++){ if(q.size()>=256){auto b=q.front();q.pop_front();F[b.frame].lost++; if(b.layer)ee++;else eb++;} q.push_back({id,layer,i>=f.need,t+4}); clk.book(now*1000,1420,layer);} 
        if(probe_last>=0){ int m=probe_last/100,b=probe_last%100; const double cost=1420*8/rate(m,b==40)/1000; air_free=std::max(air_free,t)+cost; for(int i=0;i<4;i++){pe++; } bool ok=U(g)>=per(s,m,b); if(ok)pa+=4; pb++; } }
    }
    // air
    // queue -> the chip's own queue: speed and repeats are fixed here, as in the packet's descriptor
    while(!q.empty()&&q.front().t<=t&&(int)chip.size()<o.chip){
      if(o.pace>0&&(!o.only20||bw==20)){ double us=0; for(auto&c:chip)us+=1420*8/rate(c.m,c.bw==40); if(us/1000>o.pace)break; }
      if(o.real&&dc.radio.chip_ms>0&&bw==20){ if(t<cp_sleep)break;
        if(!cp.room(ChipPace::allowed(rate(mcs,false),dc.radio.chip_ms),(uint64_t)((t+1)*1000),[&](int&u){u=std::max(0,(int)chip.size()*12-64);return true;})){cp_sleep=t+2;break;} }
      cp.handed(1420);
      Body b=q.front(); q.pop_front(); if(t>WU)R.qmax=std::max(R.qmax,t-b.t); auto&f=F[b.frame];
      if(o.popage>0&&t-f.cap>o.popage&&!f.done){ if(!f.dead){f.dead=true; if(f.layer==0){lose_chain(t); if(o.loc&&t-last_idr>o.loc)want_idr=t+2;}} }
      if(f.dead){f.lost++; continue;}
      if(o.ackw>0&&t-b.t>o.ackw)ackhold=t+o.ackhold; b.tries=1+(o.retries&&s0>=o.weakoff&&(ackhold<0||t>ackhold)?o.retries:0); b.m=mcs; b.bw=bw; b.tc=t; chip.push_back(b);
    }
    while(!chip.empty()&&air_free<t+1){ Body b=chip.front(); chip.pop_front(); auto&f=F[b.frame]; const double cost=1420*8/rate(b.m,b.bw==40)/1000; double st=std::max(air_free,t); bool ok=false,had=false;
      for(int i=0;i<b.tries&&!ok;i++){ if(o.life>0&&st-b.tc>o.life)break; st+=cost; const bool got=U(g)>=per(s,b.m,b.bw); had|=got; ok=got&&(b.tries==1||U(g)>=per(s-o.upx,0,20)); /* the answer can be lost too */ } ok|=had; air_free=st; f.sent++; if(t>WU){auto&pr=R.pre[b.m*100+b.bw]; pr[0]++; if(!ok)pr[1]++;}
      if(b.layer){ee++;ae+=ok;}else{eb++;ab+=ok;} if(ok){f.got++;lastpkt=t;any=true;}else f.lost++;
      if(ok&&!f.done&&!f.dead&&f.got>=f.need){f.done=true;f.tdone=st+3;}
    }
    // receiver: in order, resend asked once or twice, then given up
    while(!nk.empty()&&nk.front().first<=t){ int id=nk.front().second; nk.pop_front(); auto&f=F[id]; if(!f.done&&!f.dead){int miss=f.need-f.got; for(int i=0;i<miss;i++){q.push_front({id,f.layer,true,t});f.queued++;} } }
    while(!open.empty()){ auto&f=F[open.front()]; if(f.done){ if(f.tdone>t)break; bool show_it= f.layer==0?(f.idr||chain):chain; if(f.idr){chain=true;armed=false;} if(show_it){ if(t>WU)R.lat.push_back(f.tdone-f.cap); shown.push_back({t,(double)f.need*1328}); double gap=t-last_show; if(t>WU){R.maxgap=std::max(R.maxgap,gap); if(gap>250)R.freezes++;} last_show=t;} (f.layer?ree:rbe)+=f.need; (f.layer?rea:rba)+=f.need; open.pop_front(); continue; }
      const bool all=f.sent+0>=f.queued||f.lost+f.got>=f.queued; if(all&&f.tlast==0)f.tlast=t; if(!all)f.tlast=0;
      const double lim=rt<8?o.lim:std::min(o.lim,30.0); 
      if(f.dead||(all&&f.nack>=2&&t-f.tlast>12)||(all&&t-f.cap>lim+o.limx)){ (f.layer?ree:rbe)+=f.need; (f.layer?rea:rba)+=std::min(f.got,f.need-1); f.dead=true; if(f.layer==0)lose_chain(t); open.pop_front(); continue; }
      if(all&&f.nack<2&&t-f.tlast>=3){ f.nack++; f.tlast=0; f.queued+=0; if(U(g)>=per(s-o.upx,0,20))nk.push_back({t+4,open.front()}); else f.tlast=t; }
      break; }
    // VRX control, 20 a second
    if((int)t%50==0){ wb.add(eb,ab,t);we.add(ee,ae,t);rb.add(rbe,rba,t);re.add(ree,rea,t);wp.add(pe,pa,t); rs_ema=std::isnan(rs_ema)?s:rs_ema*.7+s*.3;
      maburgs::LinkHealth h; auto a=wb.sample(t),b=we.sample(t),c=rb.sample(t),e=re.sample(t),p=wp.sample(t); h.sample_valid=a.valid; h.pre_fec_loss=a.loss; h.residual_loss=c.valid?c.loss:0; h.video_starved=any&&t-lastpkt>50+1000.0/act.fps; h.s3_valid=b.valid;h.s3_pre_fec_loss=b.loss;h.s3_residual_loss=e.valid?e.loss:0;h.s3_expected_syms=we.expected_in_window(t)*4;
      h.rf_rssi_dbm=(s0+(s-s0)*.0)-100; h.rf_snr_db=rs_ema; h.probe_valid=p.valid;h.probe_loss=p.loss;h.probe_expected_syms=wp.expected_in_window(t);h.probe_bodies_total=pb;h.probe_rung=L.probe_rung();h.capped_kbps=cap;
      int before=L.rung(); L.update(h,t); L.on_tick(t); int r=L.rung(); if(r!=before){ if(r<before&&t>WU)R.downs++; rb.blank_until(t+150);re.blank_until(t+150);wb.blank_until(t);we.blank_until(t);wp.blank_until(t+150);} 
      int pr=L.probe_rung(); probe_last=pr<0?-1:lc.ladder[pr].mcs*100+lc.ladder[pr].bw; const auto&ru=lc.ladder[r]; Rcf f; f.seq=(uint16_t)seq; f.profile=encode_profile(PhyMode::HT,ru.mcs,ru.bw); f.fec_overhead_base=ru.overhead_base; f.fec_overhead_enh=ru.overhead_enh; up.push_back({t+6,pack_rcf(f,dc.link.key,TagCtx{0x1234,ack->vtx_nonce,seq})}); seq++; }
    if(getenv("DBG")&&(int)t%500==0)fprintf(stderr,"t%.0f s%.0f rung%d mcs%d/%d ov%.2f kbps%d fps%d q%zu clk%u shed%d open%zu air+%.0f chain%d u%.2f lat%.0f\n",t,s,L.rung(),mcs,bw,act.op.fec_ov_base,act.kbps,act.fps,q.size(),clk.backlog_us(now*1000)/1000,(int)act.op.shed[1],open.size(),air_free-t,(int)chain,wb.sample(t).loss,R.lat.empty()?0:R.lat.back());
    if((int)t%1000==999){ double by=0;int n=0; while(shi<shown.size()){by+=shown[shi].second;n++;shi++;} if(t<WU)continue; R.n1++; if(n<15)R.slow++; int bin=(int)(s0/6)*6; R.mb[bin].push_back(by*8/1e6); R.fp[bin].push_back(n); }
  }
  R.maxgap=std::max(R.maxgap,T-last_show); R.secs+=(T-WU)/1000;
}
static double pct(std::vector<double> v,double p){ if(v.empty())return 0; std::sort(v.begin(),v.end()); return v[(size_t)(p*(v.size()-1))]; }
int main(int c,char**v){ Opt o; std::string gf,df; std::vector<std::string> fs; bool detail=false;
  for(int i=1;i<c;i++){ std::string a=v[i]; auto n=[&]{return atof(v[++i]);}; if(a=="-g")gf=v[++i]; else if(a=="-d")df=v[++i]; else if(a=="-age")o.age=n(); else if(a=="-ackw")o.ackw=n(); else if(a=="-ackhold")o.ackhold=n(); else if(a=="-chip")o.chip=n(); else if(a=="-pace")o.pace=n(); else if(a=="-idrmin")o.idrmin=n(); else if(a=="-only20")o.only20=1; else if(a=="-real")o.real=1; else if(a=="-popage")o.popage=n(); else if(a=="-ackrate")o.ackrate=n(); else if(a=="-flush")o.flush=1; else if(a=="-reprice")o.reprice=1; else if(a=="-ret")o.retries=n(); else if(a=="-weakoff")o.weakoff=n(); else if(a=="-ov")o.ov01=n(); else if(a=="-D")o.D=n(); else if(a=="-sig")o.sig=n(); else if(a=="-tau")o.tau=n(); else if(a=="-brate")o.brate=n(); else if(a=="-blen")o.blen=n(); else if(a=="-bdep")o.bdep=n(); else if(a=="-upx")o.upx=n(); else if(a=="-seeds")o.seeds=n(); else if(a=="-budget")o.budget=n(); else if(a=="-retry")o.retry=n(); else if(a=="-life")o.life=n(); else if(a=="-ask")o.askms=n(); else if(a=="-loc")o.loc=n(); else if(a=="-idrov")o.idrov=n(); else if(a=="-tick")o.tick=n(); else if(a=="-lim")o.lim=n(); else if(a=="-limx")o.limx=n(); else if(a=="-v")detail=1; else if(a=="-floors"){ for(char*p=strtok(v[++i],",");p;p=strtok(0,","))o.floors.push_back(atof(p)); } else fs.push_back(a); }
  auto gc=maburgs::load_config(gf); auto dc=load_config(df); Res R; for(auto&f:fs)for(int s=1;s<=o.seeds;s++)run(f,gc,dc,o,s*7919,R);
  {size_t a=0,b=0;for(double x:R.lat){a+=x>60;b+=x>100;} printf(">60ms %.2f%% >100ms %.2f%% | ",100.0*a/R.lat.size(),100.0*b/R.lat.size());}
  printf("q max %.0f | lat p50 %.0f p95 %.0f p99 %.0f max %.0f | <15fps %.1f%% freezes/min %.2f longest %.0f ms | downs/min %.1f |",R.qmax,pct(R.lat,.5),pct(R.lat,.95),pct(R.lat,.99),pct(R.lat,1),100.0*R.slow/R.n1,R.freezes*60/R.secs,R.maxgap,R.downs*60/R.secs);
  for(auto&[b,m]:R.mb)printf(" %d%%:%.1f/%.0f",b,pct(m,.5),pct(R.fp[b],.5)); puts("");
  if(detail){for(auto&[k,p]:R.pre)if(k>=100000)printf("  mcs%d/%d signal %d+ pre-FEC %.1f%% n%.0f\n",(k-100000)/10000,(k-100000)%10000/100,k%100,100*p[1]/p[0],p[0]);} }
