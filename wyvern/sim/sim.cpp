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
#include "narrow_ctl.h"
using namespace mabur; using namespace mabur::rc;
static double SLOPE=0.8; static double OLD_N=0,OLD_250=0,OLD_1000=0;
static double TLN=0,TL250=0,TL1000=0,TLMAX=0; static std::vector<double> TLGAP;
struct Opt { double tlm=0,tb=126,tn5=0,tdup=1; bool real=false; bool only20=false; int chip=145; double pace=0, idrmin=100; double ackhold=0,ackw=0,popage=0,ackrate=0; double age=0; bool flush=false, reprice=false; int retries=0; double weakoff=0; double ov01=-1; std::vector<double> floors; double D=0,sig=4,tau=80,brate=0.02,blen=150,bdep=25,upx=0; int seeds=4; double budget=0,lim=100,nk2=2,limx=60,retry=300,life=0,askms=50,loc=0,tick=100,div=0,bad=0,ltr=0,purge=0,ackidr=0,heal=0,idrov=0,far=0,n10=0,n5=0,nhys=4,nhold=1500,ngap=40,nmin=1000,nov=0.5,nair=0.5,nq=0,nowk=0,dose=0,dth=0.02,dhold=2000,dsig=0,n5fps=99,seed0=0,bdown=0,idrdown=0,early=0,idrkb=4500,idrx=1.6,nkm=2,nkw=12,burst=0,reb=1,intra=0,nfps=99,rdelay=0,hop=0,hopad=0,hgap=5,hshare=0,bret=-1,real_n=0,ov5=-1,ov10=-1,kb5=0,fps5=0,orc=0,rten=-96,rfive=-102,rback=4,rhold=1500,wall=0,wlen=2000,wdb=0,ncfps=0; std::string bins; };
struct Act:Actuator{ AppliedOp op; int kbps=1000,fps=30; uint64_t now=0; int idr=0; std::deque<std::pair<uint64_t,int>> q; std::vector<uint8_t> ctl;
  void apply_op(const AppliedOp&o)override{op=o;} void send_control(const std::vector<uint8_t>&f)override{ctl=f;}
  bool set_bitrate_kbps(int k)override{q.push_back({now+50,k});return true;} bool set_roi_qp(int)override{return true;} bool set_fps(int f)override{fps=f;return true;}
  void request_idr()override{idr=1;} void retune(uint8_t,const char*)override{} bool set_record(bool)override{return true;} };
struct Body{int frame,layer;bool rep;double t;int m=0,bw=20,tries=1;double tc=0;};
struct Frame{double cap;int layer,need,rep,got=0,sent=0,lost=0,queued=0;bool idr=false,done=false,dead=false;double tdone=0,tlast=0,by=0;int nack=0;};
static double thr(int mcs,int bw){ static const double t[8]={7,10,12,16,19,23,25,26}; return t[mcs]+(bw==40?3:0);} // signal % where half the packets go
struct Res{ std::vector<double> lat; double bytes=0,secs=0; int slow=0,n1=0; double maxgap=0; int freezes=0; std::map<int,std::vector<double>> mb,fp; double qmax=0; int downs=0,wsw=0; std::map<int,std::array<double,2>> pre; };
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
  std::deque<Body> q,chip; ChipPace cp; double cp_sleep=-1; std::vector<Frame> F; std::mt19937 g2(seed+99); std::map<int,int> lostb; bool brk=false; double fade2=0,burst2=-1,dep2=0; std::deque<int> open; double fade=0,air_free=0,next_f=0,burst_end=-1,last_show=0; int probe_last=-1; bool chain=true; double last_idr=-1e9,want_idr=-1,idr_go=-1; int fcount=0; size_t ti=0; uint32_t seq=2; double lastpkt=0; bool any=false; double depth=0;
  std::deque<std::pair<double,std::vector<uint8_t>>> up; int lastrung=3; std::vector<double> show; std::vector<std::pair<double,double>> shown; uint32_t gen=0; std::deque<std::pair<double,int>> nk; double probecnt=0; uint64_t idrep=0;
  int W=1,Wnext=0; int H=0; double hlast=0,slow_=NAN; bool intra=false; std::deque<Body> late; double dclean=0,earlyat=-1; bool served=false; bool dlow=false; double wdark=-1,word=-1,wsince=0; int wsw=0; double rs_ema=NAN; const double rho=std::exp(-1.0/o.tau),k1=std::sqrt(1-rho*rho); int lastbpsmcs=-1; double secb=0; size_t shi=0; double ackhold=-1;
  auto sigat=[&](double t){ while(ti+1<tr.size()&&tr[ti+1][0]*1000<=t)ti++; size_t j=std::min(ti+1,tr.size()-1); double a=tr[ti][0]*1000,b=tr[j][0]*1000; double f=b>a?(t-a)/(b-a):0; return tr[ti][1]+(tr[j][1]-tr[ti][1])*std::min(1.0,f)-(t>WU?o.far:0);};
  const double k1n=0; (void)k1n; int CW=0,GW=0; double cdeaf=-1,gdeaf=-1; bool nhold=false; int gostage=0; double gohold=0; uint8_t telem=0; double ntel=0,nrcf=0,nheard=-1e18; struct Nm{double t;int w;std::vector<uint8_t> f;uint8_t tw;}; std::deque<Nm> nup,ndn; Rcf lastf; bool haveop=false; double gotune=-1,vpk=-1e18; auto bw40=[](int b){return b==40;};
  maburgs::NarrowCfg ncfg; ncfg.enable=o.real_n>0; ncfg.ten_dbm=o.rten; ncfg.five_dbm=o.rfive; ncfg.back_db=o.rback; ncfg.hold_ms=(int)o.rhold; maburgs::NarrowCtl NC(ncfg);
  double T0=0; auto per=[&](double s,int m,int bw){ if(T0<wdark||(o.real_n>0&&(CW!=GW||T0<cdeaf||T0<gdeaf)))return 1.0; s+=W==1?0:W==2?3:6; return 1/(1+std::exp((s-thr(m,bw))/SLOPE));};
  const int tph=(int)(seed%97); bool armed=false; double bump=0; // RefreshRequester: one request outstanding, asked again after `retry`; the epoch rides in every RCF (20 a second)
  double snow=99; bool pend=false; double nextask=0; auto ask=[&](double t){ bump=t; if(!pend){pend=true; nextask=t+(o.askms<50?0:50*U(g));} };
  auto lose_chain=[&](double t){ chain=false; if(!armed){armed=true; if(earlyat>=0&&(want_idr>=0||pend||last_idr>=earlyat))bump=t; else ask(t); earlyat=-1;} };
  double capshown=0; struct Tm{double t,by,nw;}; std::deque<Tm> tq,tq2; double tnext=0,tnew=0,tflush=-1e9,tgot=0; int tpend=0;
  for(double t=0;t<T;t+=1){
    uint64_t now=B+(uint64_t)t; act.now=now; T0=t; fade=fade*rho+k1*N(g); if(burst_end<t&&U(g)<o.brate/1000){burst_end=t+o.blen*(-std::log(1-U(g)));depth=o.bdep*U(g);}
    fade2=fade2*rho+k1*N(g2); if(burst2<t&&U(g2)<o.brate/1000){burst2=t+o.blen*(-std::log(1-U(g2)));dep2=o.bdep*U(g2);}
    double wl=0; if(o.wall>0){ const int k=(int)(t/o.wall); std::mt19937 gw(k*7919+13); std::uniform_real_distribution<double> Q(0,1); const double st=k*o.wall+Q(gw)*o.wall*.3, ln=o.wlen*(.5+Q(gw)), dp=o.wdb*(.5+Q(gw)); wl=dp*std::clamp(std::min((t-st)/150,(st+ln-t)/150),0.0,1.0); }
    const double s0=sigat(t)-wl, s1=s0-o.D+o.sig*fade-(burst_end>t?depth:0), s2=s0-o.D+o.sig*fade2-(o.hshare>0?(burst_end>t?depth:0):(burst2>t?dep2:0)), s=o.div?std::max(s1,s2):H?s2:s1;
    snow=s; if(pend&&t>=nextask){ nextask=t+o.askms; if(U(g)>=per(s-o.upx,0,20)){pend=false; if(want_idr<0)want_idr=t+6;} } while(!act.q.empty()&&act.q.front().first<=now){if(!o.nowk&&act.q.front().second!=act.kbps)act.idr=1; act.kbps=act.q.front().second;act.q.pop_front();}
    while(!up.empty()&&up.front().first<=t){ if(U(g)>=std::min(1.0,per(s-o.upx,0,20))) ag.on_rc_frame(up.front().second.data(),up.front().second.size(),now); up.pop_front(); }
    if(o.orc>0){ const int m=act.op.ladder[0].mcs,b=act.op.ladder[0].bw; W=b==20&&m<=1?(s<8&&o.orc>1?4:s<14?2:1):1; }
    if(o.real_n>0){
      while(!nup.empty()&&nup.front().t<=t){ auto&m=nup.front(); if(m.w==CW&&t>=cdeaf&&U(g)>=per(s-o.upx,0,20))ag.on_rc_frame(m.f.data(),m.f.size(),now); nup.pop_front(); }
      auto word=[&](int n){ for(int i=0;i<n;i++)ndn.push_back({t+1,CW,{},ag.narrow()}); };
      auto tune=[&]{ const bool w40=bw40(act.op.ladder[0].bw); (void)w40; cdeaf=t+6; CW=ag.narrow(); W=CW==10?2:CW==5?4:1; ag.narrow_tuned(now+6); wsw++; };
      if(gostage){ if(chip.empty()||t>gohold+40){ gostage=0; word(3); for(auto&b:chip){F[b.frame].lost++; if(b.layer)ee++;else eb++;} chip.clear(); gotune=t+3; } }
      else if(gotune>0){ if(t>=gotune){ gotune=-1; tune(); } }
      else if(t>=cdeaf) switch(ag.narrow_next(now)){ case NarrowLink::Do::Nothing: break;
        case NarrowLink::Do::Go: nhold=true; gostage=1; gohold=t; break;
        case NarrowLink::Do::Tune: for(auto&b:chip){F[b.frame].lost++; if(b.layer)ee++;else eb++;} chip.clear(); tune(); nhold=false; ndn.push_back({t+7,CW,{},ag.narrow()}); break;
        case NarrowLink::Do::Resume: word(1); nhold=false; break; }
      if(t>=ntel){ntel=t+1000;word(1);}
      while(!ndn.empty()&&ndn.front().t<=t){ auto&m=ndn.front(); if(m.w==CW&&m.w==GW&&U(g)>=per(s,0,20)){telem=m.tw;nheard=t;} ndn.pop_front(); }
      if(vpk>nheard)nheard=vpk;
      if(t>=gdeaf){ maburgs::NarrowCtl::In in; in.now=t; in.may=t-nheard<1000&&t>3000; in.rssi_dbm=t-nheard<60?s-110:NAN; const auto&ru=lc.ladder[L.rung()]; in.slow=ru.bw!=40&&ru.mcs<=1; in.camera=telem; in.heard_ms=nheard;
        if(auto to=NC.step(in)){ gdeaf=t+(*to?12:33); GW=*to; NC.tuned(gdeaf); nrcf=gdeaf; }
        if(haveop&&t>=nrcf&&t>=gdeaf){ nrcf=t+(NC.busy()?10:50); Rcf f=lastf; f.seq=(uint16_t)seq; const auto&ru2=lc.ladder[L.rung()]; const uint8_t oo=NC.order(); f.profile=encode_profile(PhyMode::HT,oo?std::min(2,(int)ru2.mcs):ru2.mcs,oo?oo:ru2.bw); f.rec=(GW==10?kSentTen:GW==5?kSentFive:0)|(in.may?kSeeksTen|(NC.five()?kSeeksFive:0):0); if(GW==5&&o.ov5>=0)f.fec_overhead_base=f.fec_overhead_enh=o.ov5; if(GW==10&&o.ov10>=0)f.fec_overhead_base=f.fec_overhead_enh=o.ov10; nup.push_back({t+4,GW,pack_rcf(f,dc.link.key,TagCtx{0x1234,ack->vtx_nonce,seq}),0}); seq++; } }
    }
    if((int)t%100==0){RadioHealth h;h.txq_depth=q.size();h.txq_cap=256;ag.tick(now,h);}
    if(o.hop>0&&t-hlast>=o.hop){H^=1;hlast=t;wdark=std::max(wdark,t+o.hgap);}
    if(o.hopad>0){ slow_=std::isnan(slow_)?s:slow_*.8+s*.2; const double g_=W==1?0:W==2?3:6; if(t>=wdark&&t-hlast>o.hopad&&slow_+g_<thr(act.op.ladder[0].mcs,act.op.ladder[0].bw)+2&&U(g)>=per(s-o.upx,0,20)){H^=1;hlast=t;wdark=t+o.hgap;slow_=NAN;} }
    while(!late.empty()&&late.front().t<=t){q.push_back(late.front());late.pop_front();}
    const auto&op=act.op; const int mcs=op.ladder[0].mcs,bw=op.ladder[0].bw<20?20:op.ladder[0].bw; const bool ht40=bw==40;
    auto rate=[&](int m,bool w40){return phy_rate_mbps(ladder_from(PhyMode::HT,m,w40?40:20)[0])*(w40?dc.air_clock.efficiency_40[m]:dc.air_clock.efficiency_20[m])/W;};
    int cr=0; for(int i=0;i<(int)lc.ladder.size();i++)if(lc.ladder[i].mcs==mcs&&lc.ladder[i].bw==bw)cr=i;
    auto low=[&](int n){ int i=std::max(0,cr-n); return std::pair<int,int>(lc.ladder[i].mcs,lc.ladder[i].bw); };
    const double rt=rate(mcs,ht40); clk.set_rates(rt,rt,rt,0);
    if(lastbpsmcs!=mcs*100+bw){ if(lastbpsmcs>=0&&(mcs*100+bw)<lastbpsmcs&&o.flush&&q.size()*1420*8/rt/1000>60){ // too much waiting for the new speed
          for(auto&b:q){auto&f=F[b.frame]; if(!f.done){f.dead=true; if(f.layer==0)lose_chain(t);} } q.clear(); }
      lastbpsmcs=mcs*100+bw; }
    if(armed&&t-bump>=o.retry)ask(t);
    // the camera serves a request on its next tick, then the encoder on its next picture
    if(want_idr>=0&&t>=want_idr&&idr_go<0&&(o.tick<=0||(int)(t+tph)%(int)o.tick==0)&&t-last_idr>o.idrmin)idr_go=t;
    // encoder
    if(t>=next_f){ const int fps=o.real_n>0?(CW==5&&o.fps5>0?std::min<int>(act.fps,o.fps5):act.fps):W==4?std::min<int>(act.fps,o.n5fps):W==2?std::min<int>(act.fps,o.nfps):act.fps; next_f=std::max(next_f+1000.0/fps,t); if(idr_go>=0)served=true; if(served&&!armed&&want_idr<0&&U(g)>=per(s-o.upx,0,20))served=false; if(o.intra>0&&!std::isnan(rs_ema)){ if(rs_ema<o.intra)intra=true; else if(rs_ema>o.intra+4)intra=false; } const bool idr=intra||idr_go>=0||act.idr||(o.burst>0&&served&&armed&&t-last_idr>=o.burst); act.idr=0;
      if(idr){want_idr=-1;idr_go=-1; if(o.purge){ std::deque<Body> k; for(auto&b:q){auto&f=F[b.frame]; if(!f.done){f.dead=true;} f.lost++;} q.clear(); }last_idr=t;fcount=0;}
      const int layer=idr?0:(fcount%2); fcount++; const bool om=W>1&&o.real_n<=0; const double ovb=om?std::min((double)op.fec_ov_base,o.nov):op.fec_ov_base, ove=om?std::min((double)op.fec_ov_enh,o.nov):op.fec_ov_enh; const double kb=om?std::max(o.nmin,std::min((double)act.kbps,o.nair*rt*1000/(1+.6*ovb+.4*ove))):(CW==5&&o.kb5>0?std::min((double)act.kbps,o.kb5):act.kbps); const auto bl=low((int)o.bdown); const double split=1/(.6*rt/rate(bl.first,bl.second==40)+.4); double by=(o.bdown?std::max(1000.0,kb*split):kb)*1000.0/8/fps*(layer?0.8:1.2)*std::exp(.18*N(g)); if(idr&&!o.ltr)by=o.idrx>0?std::max(o.idrkb,by*o.idrx):o.idrkb*std::exp(.18*N(g)); else if(last_idr>0&&fcount<=4)by*=o.reb;
      double backlog_real=0; for(auto&z:q){ const auto w=low(z.layer==0?(int)std::max(o.bdown,F[z.frame].idr?o.idrdown:0):0); backlog_real+=1420*8/rate(w.first,w.second==40);} // us
      const double back=o.reprice?backlog_real:clk.backlog_us(now*1000);
      bool drop=layer==1&&(op.shed[1]||back>=25000);
      if(o.age>0&&!drop&&backlog_real>o.age*1000&&!idr){ drop=true; if(layer==0)lose_chain(t); }
      if(!drop){ Frame f; f.cap=t; f.layer=layer; f.idr=idr; f.by=by; f.need=std::max(1,(int)std::ceil(by/1328)); f.rep=(int)std::ceil(f.need*(idr&&o.idrov>0?std::max(o.idrov,(double)op.fec_ov_base):(layer?ove:ovb))); f.queued=f.need+f.rep; int id=F.size(); F.push_back(f); open.push_back(id);
        for(int i=0;i<f.need+f.rep;i++){ if(q.size()>=256){auto b=q.front();q.pop_front();F[b.frame].lost++; if(b.layer)ee++;else eb++;} if(o.rdelay>0&&i>=f.need&&layer==0)late.push_back({id,layer,true,t+4+o.rdelay}); else q.push_back({id,layer,i>=f.need,t+4}); clk.book(now*1000,1420,layer);} 
        if(probe_last>=0){ int m=probe_last/100,b=probe_last%100; const double cost=1420*8/rate(m,b==40)/1000; air_free=std::max(air_free,t)+cost; for(int i=0;i<4;i++){pe++; } bool ok=U(g)>=per(s,m,b); if(ok)pa+=4; pb++; } }
    }
    // air
    // queue -> the chip's own queue: speed and repeats are fixed here, as in the packet's descriptor
    while(!nhold&&t>=cdeaf&&!q.empty()&&q.front().t<=t&&(int)chip.size()<o.chip){
      if(o.pace>0&&(!o.only20||bw==20)){ double us=0; for(auto&c:chip)us+=1420*8/rate(c.m,c.bw==40); if(us/1000>o.pace)break; }
      if(o.real&&dc.radio.chip_ms>0&&bw==20){ if(t<cp_sleep)break;
        if(!cp.room(ChipPace::allowed(rate(mcs,false),dc.radio.chip_ms),(uint64_t)((t+1)*1000),[&](int&u){u=std::max(0,(int)chip.size()*12-64);return true;})){cp_sleep=t+2;break;} }
      cp.handed(1420);
      Body b=q.front(); q.pop_front(); if(t>WU)R.qmax=std::max(R.qmax,t-b.t); auto&f=F[b.frame];
      if(o.popage>0&&t-f.cap>o.popage&&!f.done&&t>cdeaf+200){ if(!f.dead){f.dead=true; if(f.layer==0){lose_chain(t); if(o.loc&&t-last_idr>o.loc)want_idr=t+2;}} }
      if(f.dead){f.lost++; continue;}
      if(o.ackw>0&&t-b.t>o.ackw)ackhold=t+o.ackhold; b.tries=1+(o.retries&&s0>=o.weakoff&&(ackhold<0||t>ackhold)?o.retries:0); {const auto w=low(b.layer==0?(int)std::max(o.bdown,f.idr?o.idrdown:0):0); b.m=w.first; b.bw=w.second;} if(o.bret>=0&&b.layer==0)b.tries=1+(int)o.bret; b.tc=t; chip.push_back(b);
    }
    if(o.tlm>0&&t>=tnext){ tnext=std::max(tnext+1000/o.tlm,t); tpend++; tnew=t; }
    if(tpend>0&&(CW!=5||o.tn5<=0||t-tflush>=o.tn5)){ tflush=t; const double by=48+(o.tb-48)*tpend; tq.push_back({t,by,tnew}); if(CW==5)for(int i=1;i<(int)o.tdup;i++)tq2.push_back({t+o.tn5/2*i,by,tnew}); tpend=0; }
    while(!tq2.empty()&&tq2.front().t<=t){tq.push_back(tq2.front());tq2.pop_front();}
    auto tsend=[&]{ while(!tq.empty()&&air_free<t+1&&t>=cdeaf&&!nhold&&(chip.empty()||tq.front().t<=chip.front().tc)){ auto m=tq.front(); tq.pop_front(); const double us=(m.by*8/6.5+36)*(CW==5?4:CW==10?2:1)+100; air_free=std::max(air_free,t)+us/1000; if(U(g)>=per(s,0,20))tgot=std::max(tgot,m.nw); } }; tsend();
    if(o.tlm>0&&t>WU){ const double a=t-tgot; TLN++; TL250+=a>250; TL1000+=a>1000; TLMAX=std::max(TLMAX,a); }
    while(!chip.empty()&&air_free<t+1&&!(o.nq&&t<wdark)&&t>=cdeaf){ Body b=chip.front(); chip.pop_front(); auto&f=F[b.frame]; const double cost=1420*8/rate(b.m,b.bw==40)/1000; double st=std::max(air_free,t); bool ok=false,had=false;
      for(int i=0;i<b.tries&&!ok;i++){ if(o.life>0&&st-b.tc>o.life)break; st+=cost; const bool got=U(g)>=per(s,b.m,b.bw); had|=got; ok=got&&(b.tries==1||U(g)>=per(s-o.upx,0,20)); /* the answer can be lost too */ } ok|=had; air_free=st; f.sent++; if(t>WU){auto&pr=R.pre[b.m*100+b.bw]; pr[0]++; if(!ok)pr[1]++;}
      if(b.layer){ee++;ae+=ok;}else{eb++;ab+=ok;} if(ok){f.got++;lastpkt=vpk=t;any=true;}else f.lost++;
      if(o.ackidr&&b.tries>1){ if(!ok&&b.layer==0)lostb[b.frame]++; if(!ok&&b.layer==0&&f.need+f.rep-lostb[b.frame]<f.need&&!brk){brk=true;} if(ok&&brk&&t-last_idr>o.ackidr){brk=false;want_idr=t;idr_go=t;} }
      if(ok&&!f.done&&!f.dead&&f.got>=f.need){f.done=true;f.tdone=st+3;}
      tsend();
    }
    // receiver: in order, resend asked once or twice, then given up
    while(!nk.empty()&&nk.front().first<=t){ int id=nk.front().second; nk.pop_front(); auto&f=F[id]; if(!f.done&&!f.dead){int miss=f.need-f.got; for(int i=0;i<miss;i++){q.push_front({id,f.layer,true,t});f.queued++;} } }
    while(!open.empty()){ auto&f=F[open.front()]; if(f.done){ if(f.tdone>t)break; bool show_it= o.bad||(o.heal&&true)||(f.layer==0?(f.idr||chain):chain); if(f.idr){chain=true;armed=false;} if(show_it){ capshown=std::max(capshown,f.cap); if(t>WU)R.lat.push_back(f.tdone-f.cap); shown.push_back({t,f.by}); double gap=t-last_show; if(t>WU){R.maxgap=std::max(R.maxgap,gap); if(gap>250)R.freezes++;} last_show=t;} (f.layer?ree:rbe)+=f.need; (f.layer?rea:rba)+=f.need; open.pop_front(); continue; }
      const bool all=f.sent+0>=f.queued||f.lost+f.got>=f.queued; if(all&&f.tlast==0)f.tlast=t; if(!all)f.tlast=0;
      const double lim=rt<8?o.lim:std::min(o.lim,30.0); 
      if(f.dead||(all&&f.nack>=(int)o.nkm&&t-f.tlast>o.nkw)||(all&&t-f.cap>lim+o.limx)){ (f.layer?ree:rbe)+=f.need; (f.layer?rea:rba)+=std::min(f.got,f.need-1); f.dead=true; if(f.layer==0)lose_chain(t); open.pop_front(); continue; }
      if(all&&f.nack<(int)o.nkm&&t-f.tlast>=3){ f.nack++; if(o.early>0&&f.layer==0&&f.nack>=(int)o.early&&!armed&&earlyat<0){earlyat=t;ask(t);} else if(earlyat>=0&&t-earlyat>400)earlyat=-1; f.tlast=0; f.queued+=0; if(U(g)>=per(s-o.upx,0,20))nk.push_back({t+4,open.front()}); else f.tlast=t; }
      break; }
    // VRX control, 20 a second
    if((int)t%50==0){ wb.add(eb,ab,t);we.add(ee,ae,t);rb.add(rbe,rba,t);re.add(ree,rea,t);wp.add(pe,pa,t); rs_ema=std::isnan(rs_ema)?s+o.D:rs_ema*.7+(s+o.D)*.3;
      maburgs::LinkHealth h; auto a=wb.sample(t),b=we.sample(t),c=rb.sample(t),e=re.sample(t),p=wp.sample(t); h.sample_valid=a.valid; h.pre_fec_loss=a.loss; h.residual_loss=c.valid?c.loss:0; h.video_starved=any&&t-lastpkt>50+1000.0/act.fps; h.s3_valid=b.valid;h.s3_pre_fec_loss=b.loss;h.s3_residual_loss=e.valid?e.loss:0;h.s3_expected_syms=we.expected_in_window(t)*4;
      h.rf_rssi_dbm=(s0+(s-s0)*.0)-100; h.rf_snr_db=rs_ema; h.probe_valid=p.valid;h.probe_loss=p.loss;h.probe_expected_syms=wp.expected_in_window(t);h.probe_bodies_total=pb;h.probe_rung=L.probe_rung();h.capped_kbps=cap;
      if(o.n10>0){ const int m=lc.ladder[L.rung()].mcs,b=lc.ladder[L.rung()].bw; int want=W; 
        if(W==1&&rs_ema<o.n10&&b==20&&m<=1)want=2; if(W==2&&o.n5>0&&rs_ema<o.n5)want=4; if(W==4&&rs_ema>o.n5+o.nhys&&t-wsince>o.nhold)want=2; if(W==2&&rs_ema>o.n10+o.nhys&&t-wsince>o.nhold)want=1;
        if(t<wdark)want=W; if(want!=W&&U(g)>=per(s-o.upx,0,20)){ W=want; if(!o.nowk)act.idr=1; wdark=t+o.ngap; wsince=t; wsw++; rb.blank_until(t+o.ngap+150);re.blank_until(t+o.ngap+150);wb.blank_until(t+o.ngap);we.blank_until(t+o.ngap);wp.blank_until(t+o.ngap+150); }
        if(t<wdark+100)lastpkt=t; }
      int before=L.rung(); L.update(h,t); L.on_tick(t); int r=L.rung(); if(r!=before){ if(r<before&&t>WU)R.downs++; rb.blank_until(t+150);re.blank_until(t+150);wb.blank_until(t);we.blank_until(t);wp.blank_until(t+150);} 
      int pr=L.probe_rung(); probe_last=pr<0?-1:lc.ladder[pr].mcs*100+lc.ladder[pr].bw; const auto&ru=lc.ladder[r]; Rcf f; f.seq=(uint16_t)seq; f.profile=encode_profile(PhyMode::HT,ru.mcs,ru.bw); double eb_=ru.overhead_base,ee_=ru.overhead_enh; if(o.dose>0){ const bool badnow=(a.valid&&a.loss>o.dth)||r!=before||r==0||t<wdark||(o.dsig>0&&rs_ema<thr(ru.mcs,ru.bw)+o.dsig); if(badnow)dclean=t; dlow=t-dclean>o.dhold; if(dlow){eb_=std::min(eb_,o.dose);ee_=std::min(ee_,o.dose);} } f.fec_overhead_base=eb_; f.fec_overhead_enh=ee_; lastf=f; haveop=true; if(o.real_n<=0)up.push_back({t+6,pack_rcf(f,dc.link.key,TagCtx{0x1234,ack->vtx_nonce,seq})}); if(o.real_n<=0)seq++; if(o.real_n>0&&(NC.busy()||t<gdeaf+100)){lastpkt=std::max(lastpkt,t-50);} }
    if(getenv("DBG")&&(int)t%500==0)fprintf(stderr,"t%.0f s%.0f rung%d mcs%d/%d ov%.2f kbps%d fps%d q%zu clk%u shed%d open%zu air+%.0f chain%d u%.2f lat%.0f CW%d GW%d hold%d st%d may%d order%d busy%d tw%d since%.0f state%d\n",t,s,L.rung(),mcs,bw,act.op.fec_ov_base,act.kbps,act.fps,q.size(),clk.backlog_us(now*1000)/1000,(int)act.op.shed[1],open.size(),air_free-t,(int)chain,wb.sample(t).loss,R.lat.empty()?0:R.lat.back(),CW,GW,nhold,gostage,(int)(t-nheard<2000),NC.order(),NC.busy(),telem,t-nheard,(int)ag.state());
    if(t>WU){OLD_N++; OLD_250+=t-capshown>250; OLD_1000+=t-capshown>1000;}
    if((int)t%1000==999){ double by=0;int n=0; while(shi<shown.size()){by+=shown[shi].second;n++;shi++;} if(t<WU)continue; R.n1++; if(n<15)R.slow++; int bin=(int)(s0/6)*6; R.mb[bin].push_back(by*8/1e6); R.fp[bin].push_back(n); }
  }
  R.maxgap=std::max(R.maxgap,T-last_show); R.secs+=(T-WU)/1000; R.wsw+=wsw;
}
static double pct(std::vector<double> v,double p){ if(v.empty())return 0; std::sort(v.begin(),v.end()); return v[(size_t)(p*(v.size()-1))]; }
int main(int c,char**v){ Opt o; std::string gf,df; std::vector<std::string> fs; bool detail=false;
  for(int i=1;i<c;i++){ std::string a=v[i]; auto n=[&]{return atof(v[++i]);}; if(a=="-g")gf=v[++i]; else if(a=="-tlm")o.tlm=n(); else if(a=="-tb")o.tb=n(); else if(a=="-tn5")o.tn5=n(); else if(a=="-tdup")o.tdup=n(); else if(a=="-d")df=v[++i]; else if(a=="-age")o.age=n(); else if(a=="-bdown")o.bdown=n(); else if(a=="-bret")o.bret=n(); else if(a=="-idrdown")o.idrdown=n(); else if(a=="-early")o.early=n(); else if(a=="-idrkb")o.idrkb=n(); else if(a=="-idrx")o.idrx=n(); else if(a=="-nkm")o.nkm=n(); else if(a=="-nkw")o.nkw=n(); else if(a=="-burst")o.burst=n(); else if(a=="-reb")o.reb=n(); else if(a=="-intra")o.intra=n(); else if(a=="-nfps")o.nfps=n(); else if(a=="-rdelay")o.rdelay=n(); else if(a=="-hop")o.hop=n(); else if(a=="-hopad")o.hopad=n(); else if(a=="-hgap")o.hgap=n(); else if(a=="-hshare")o.hshare=n(); else if(a=="-nowk")o.nowk=n(); else if(a=="-slope")SLOPE=n(); else if(a=="-dose")o.dose=n(); else if(a=="-dth")o.dth=n(); else if(a=="-dhold")o.dhold=n(); else if(a=="-dsig")o.dsig=n(); else if(a=="-n5fps")o.n5fps=n(); else if(a=="-seed0")o.seed0=n(); else if(a=="-nq")o.nq=n(); else if(a=="-far")o.far=n(); else if(a=="-n10")o.n10=n(); else if(a=="-n5")o.n5=n(); else if(a=="-nhys")o.nhys=n(); else if(a=="-nhold")o.nhold=n(); else if(a=="-ngap")o.ngap=n(); else if(a=="-nmin")o.nmin=n(); else if(a=="-nov")o.nov=n(); else if(a=="-nair")o.nair=n(); else if(a=="-real_n")o.real_n=n(); else if(a=="-orc")o.orc=n(); else if(a=="-ten")o.rten=n(); else if(a=="-ov5")o.ov5=n(); else if(a=="-ov10")o.ov10=n(); else if(a=="-kb5")o.kb5=n(); else if(a=="-fps5")o.fps5=n(); else if(a=="-five")o.rfive=n(); else if(a=="-back")o.rback=n(); else if(a=="-rhold")o.rhold=n(); else if(a=="-wall")o.wall=n(); else if(a=="-wlen")o.wlen=n(); else if(a=="-wdb")o.wdb=n(); else if(a=="-ackw")o.ackw=n(); else if(a=="-ackhold")o.ackhold=n(); else if(a=="-chip")o.chip=n(); else if(a=="-pace")o.pace=n(); else if(a=="-idrmin")o.idrmin=n(); else if(a=="-only20")o.only20=1; else if(a=="-real")o.real=1; else if(a=="-popage")o.popage=n(); else if(a=="-ackrate")o.ackrate=n(); else if(a=="-flush")o.flush=1; else if(a=="-reprice")o.reprice=1; else if(a=="-ret")o.retries=n(); else if(a=="-weakoff")o.weakoff=n(); else if(a=="-ov")o.ov01=n(); else if(a=="-D")o.D=n(); else if(a=="-sig")o.sig=n(); else if(a=="-tau")o.tau=n(); else if(a=="-brate")o.brate=n(); else if(a=="-blen")o.blen=n(); else if(a=="-bdep")o.bdep=n(); else if(a=="-upx")o.upx=n(); else if(a=="-seeds")o.seeds=n(); else if(a=="-budget")o.budget=n(); else if(a=="-retry")o.retry=n(); else if(a=="-life")o.life=n(); else if(a=="-ask")o.askms=n(); else if(a=="-loc")o.loc=n(); else if(a=="-idrov")o.idrov=n(); else if(a=="-tick")o.tick=n(); else if(a=="-div")o.div=1; else if(a=="-bad")o.bad=1; else if(a=="-ltr")o.ltr=1; else if(a=="-purge")o.purge=1; else if(a=="-ackidr")o.ackidr=n(); else if(a=="-heal")o.heal=1; else if(a=="-lim")o.lim=n(); else if(a=="-limx")o.limx=n(); else if(a=="-v")detail=1; else if(a=="-floors"){ for(char*p=strtok(v[++i],",");p;p=strtok(0,","))o.floors.push_back(atof(p)); } else fs.push_back(a); }
  auto gc=maburgs::load_config(gf); auto dc=load_config(df); Res R; for(auto&f:fs)for(int s=1;s<=o.seeds;s++)run(f,gc,dc,o,(s+(int)o.seed0)*7919,R);
  {size_t a=0,b=0;for(double x:R.lat){a+=x>60;b+=x>100;} printf("OLD %.2f OLDER %.2f ",100*OLD_250/OLD_N,100*OLD_1000/OLD_N); printf(">60ms %.2f%% >100ms %.2f%% | ",100.0*a/R.lat.size(),100.0*b/R.lat.size());}
  if(TLN)printf("TLM >250ms %.2f%% >1s %.2f%% max %.0f | ",100*TL250/TLN,100*TL1000/TLN,TLMAX);
  printf("q max %.0f | lat p50 %.0f p95 %.0f p99 %.0f max %.0f | <15fps %.1f%% freezes/min %.2f longest %.0f ms | downs/min %.1f sw/min %.1f |",R.qmax,pct(R.lat,.5),pct(R.lat,.95),pct(R.lat,.99),pct(R.lat,1),100.0*R.slow/R.n1,R.freezes*60/R.secs,R.maxgap,R.downs*60/R.secs,R.wsw*60/R.secs);
  for(auto&[b,m]:R.mb)printf(" %d%%:%.1f/%.0f",b,pct(m,.5),pct(R.fp[b],.5)); puts("");
  if(detail){for(auto&[k,p]:R.pre)if(k>=100000)printf("  mcs%d/%d signal %d+ pre-FEC %.1f%% n%.0f\n",(k-100000)/10000,(k-100000)%10000/100,k%100,100*p[1]/p[0],p[0]);} }
