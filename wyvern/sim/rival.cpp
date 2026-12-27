// Same air, same flights as sim.cpp; two other links: APFPV+aalink (Realtek MAC repeats) and WFB-ng+alink (FEC, no repeats).
#include <algorithm>
#include <array>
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
#include "drone_config.h"
#include "mabur/profile.h"
#include "mabur/rc_proto.h"
#include "rc_agent.h"
using namespace mabur; using namespace mabur::rc;
static double FAR=0,SLOPE=0.8,NOWK=0,SEED0=0;
static double OLD_N=0,OLD_250=0,OLD_1000=0;
struct Opt{bool wfb=false;double D=0,sig=4,tau=80,brate=.02,blen=150,bdep=25;int seeds=4,retries=32,wmcs=-1;double idr=30,life=0,smult=1,mink=100;};
static double thr(int m,int bw){static const double t[8]={7,10,12,16,19,23,25,26};return t[m]+(bw==40?3:0);}
static double per(double s,int m){return 1/(1+std::exp((s-thr(m,20))/SLOPE));}
struct Res{std::vector<double> lat;double secs=0,maxgap=0;int slow=0,n1=0,freezes=0;std::map<int,std::vector<double>> mb,fp;};
struct Pk{int frame,m,tries=0;double t;int blk=-1;bool par=false;};
struct Fr{double cap;int need,got=0,lost=0;bool idr=false;double tdone=0;double by=0;};
struct Blk{int k,n,sent=0,got=0;std::vector<int> miss;bool closed=false;};
static void run(const std::string&file,const Config&dc,const Opt&o,unsigned seed,Res&R){
  std::ifstream in(file);int fps,cap;in>>fps>>cap;std::vector<std::array<double,4>>tr;std::array<double,4>x;while(in>>x[0]>>x[1]>>x[2]>>x[3])tr.push_back(x);
  if(tr.size()<10)return;const double WU=12000;for(auto&a:tr)a[0]+=WU/1000;tr.insert(tr.begin(),{0,tr[0][1],0,0});const double T=tr.back()[0]*1000;
  std::mt19937 g(seed);std::normal_distribution<double>N(0,1);std::uniform_real_distribution<double>U(0,1);
  const double rho=std::exp(-1.0/o.tau),k1=std::sqrt(1-rho*rho);double fade=0,burst_end=-1,depth=0;size_t ti=0;
  auto sigat=[&](double t){while(ti+1<tr.size()&&tr[ti+1][0]*1000<=t)ti++;size_t j=std::min(ti+1,tr.size()-1);double a=tr[ti][0]*1000,b=tr[j][0]*1000,f=b>a?(t-a)/(b-a):0;return tr[ti][1]+(tr[j][1]-tr[ti][1])*std::min(1.0,f)-(t>WU?FAR:0);};
  auto rate=[&](int m){return phy_rate_mbps(ladder_from(PhyMode::HT,m,20)[0])*dc.air_clock.efficiency_20[m];};
  std::deque<Pk>q;std::vector<Fr>F;std::deque<int>open;std::vector<Blk>B;double air=0,nf=0,last_show=0,last_idr=-1e9,want=-1;bool chain=true;std::vector<std::pair<double,double>>shown;size_t shi=0;int cw=15;
  // aalink
  static const int TH[12]={22,25,30,35,38,42,46,50,55,60,65,70};static const double PR[12]={100,600,1200,3250,6500,13000,19500,26000,39000,52000,58500,65000};
  double ef=-1,es=-1;int st=0,conf=0,conf_at=-99;double last_up=-1e9;int hw=0;double kb=1950;std::deque<std::pair<double,int>>qr;std::deque<std::pair<double,double>>qb;
  // alink txprofiles.conf: score, mcs, k, n, kbps
  static const double P[9][5]={{999,0,2,3,1000},{1000,0,2,3,2000},{1051,1,2,3,4000},{1101,2,4,6,7000},{1201,3,6,9,10000},{1301,4,6,9,13000},{1401,4,8,12,14000},{1601,4,10,15,15000},{1801,4,11,15,19000}};
  int prof=1;double sm=1000,lastv=1000,lastch=-1e9,ssum=0;int sn=0,k=2,n=3;double heard=0,fbat=-1e9;std::deque<std::pair<double,double>>gs;
  auto lose=[&](double t){if(chain){chain=false;}if(want<0)want=std::max(t+o.idr,o.wfb?last_idr+1112:0);};
  if(o.wfb){kb=2000;hw=0;}
  double capshown=0;bool force=false;
  for(double t=0;t<T;t+=1){
    fade=fade*rho+k1*N(g);if(burst_end<t&&U(g)<o.brate/1000){burst_end=t+o.blen*(-std::log(1-U(g)));depth=o.bdep*U(g);}
    const double s0=sigat(t),s=s0-o.D+o.sig*fade-(burst_end>t?depth:0);ssum+=s0-o.D+o.smult*(s-s0+o.D);sn++;
    while(!qr.empty()&&qr.front().first<=t){hw=qr.front().second;qr.pop_front();}
    while(!qb.empty()&&qb.front().first<=t){if(!NOWK&&std::min(qb.front().second,cap?(double)cap:1e9)!=std::min(kb,cap?(double)cap:1e9))force=true;kb=qb.front().second;qb.pop_front();}
    if(!o.wfb){
      if((int)t%33==0){double p=std::clamp(ssum/sn+o.D,0.0,100.0);ssum=0;sn=0;double v=std::rint(std::log1p(5*(p/100))/std::log1p(5)*100);if(ef<0)ef=es=v;ef=.4*v+.6*ef;es=.1*v+.9*es;
        double f=std::rint(ef),sl=std::rint(es),u=f<sl?std::max(0.0,f-(sl-f)*3):f;
        if(st!=conf_at){conf=0;conf_at=st;}int capm=9;bool ok=false;if(st<capm){if(u>=(int)(TH[st+1]*1.1f))conf++;else conf=0;ok=conf>=2;}
        int nu=st;while(nu>0&&u<TH[nu])nu--;if(nu==st&&st<capm&&t-last_up>=300&&ok){while(nu<capm&&u>=(int)(TH[nu+1]*1.1f))nu++;if(nu>st){last_up=t;conf=0;}}
        if(nu!=st){int h=std::max(0,nu-4),hc=std::max(0,st-4);double b=std::max(o.mink,PR[nu]*.3);if(h>hc){qr.push_back({t+30,h});qb.push_back({t+50+50,b});}else{qb.push_back({t+50,b});if(h<hc)qr.push_back({t+50,h});}st=nu;} }
    }else{
      if((int)t%100==0&&t>0){double a=ssum/sn+0;ssum=0;sn=0;bool any=U(g)>=per(a,0);if(any){double rs=std::clamp((a+o.D-100+80)/50,0.0,1.0),sr=std::clamp((a+o.D-5-12)/26,0.0,1.0);gs.push_back({t+8,1000+500*(rs+sr)});}}
      while(!gs.empty()&&gs.front().first<=t){double v=gs.front().second;gs.pop_front();if(U(g)<per(s,1))continue;heard=t;double al=v>=sm?.1:1.0;sm=al*v+(1-al)*sm;
        if(std::fabs(sm-lastv)/lastv*100>=5&&t-lastch>=200){int np=1;for(int i=1;i<9;i++)if(sm>=P[i][0])np=i;if(np!=prof&&!(np>prof&&t-lastch<=3000)&&!(prof==0&&t-fbat<1000)){
          if(np>prof){qr.push_back({t+20,(int)P[np][1]});qb.push_back({t+90,P[np][4]});}else{qb.push_back({t+60,P[np][4]});qr.push_back({t+20,(int)P[np][1]});}k=P[np][2];n=P[np][3];prof=np;lastch=t;lastv=sm;}}}
      if(t-heard>1000&&prof!=0){prof=0;fbat=t;lastch=t;qb.push_back({t+50,1000});qr.push_back({t+20,0});k=2;n=3;}
    }
    if(t>=nf){nf=std::max(nf+1000.0/fps,t);bool idr=force||(want>=0&&t>=want);force=false;if(idr){want=-1;last_idr=t;}double kk=kb;if(cap)kk=std::min(kk,(double)cap);double by=std::max(200.0,kk*1000/8/fps*std::exp(.18*N(g)));if(idr)by=std::max(4500.0,by*1.6);
      Fr f;f.cap=t;f.idr=idr;f.by=by;f.need=std::max(1,(int)std::ceil(by/1328));int id=F.size();F.push_back(f);open.push_back(id);
      for(int i=0;i<f.need;i++){Pk p{id,hw,0,t+4};if(o.wfb){if(B.empty()||B.back().closed)B.push_back({k,n});Blk&b=B.back();p.blk=B.size()-1;b.sent++;if(q.size()<1000)q.push_back(p);else{F[id].lost++;}
          if(b.sent==b.k){b.closed=true;for(int j=b.k;j<b.n;j++){Pk r{-1,hw,0,t+4};r.blk=p.blk;r.par=true;if(q.size()<1000)q.push_back(r);}}}
        else if(q.size()<1000)q.push_back(p);else F[id].lost++;}}
    while(!q.empty()&&q.front().t<=t&&air<t+1){
      if(o.wfb){Pk p=q.front();q.pop_front();double st2=std::max(air,t)+1420*8/rate(hw)/1000;air=st2;bool ok=U(g)>=per(s,hw);Blk&b=B[p.blk];if(ok)b.got++;
        if(!p.par){if(ok){Fr&f=F[p.frame];f.got++;if(f.got==f.need)f.tdone=st2+3;}else b.miss.push_back(p.frame);}
        if(b.got>=b.k&&!b.miss.empty()){for(int id:b.miss){Fr&f=F[id];f.got++;if(f.got==f.need)f.tdone=st2+3;}b.miss.clear();}
      }else{ // one aggregate at the speed of its first packet, block ack, the missing ones go again first
        int m=q.front().m,c=0;double per1=1420*8/rate(m)/1000;int maxn=std::max(1,std::min(31,(int)(5.0/per1)));std::vector<Pk>a;while(!q.empty()&&(int)a.size()<maxn&&q.front().m==m&&q.front().t<=t){a.push_back(q.front());q.pop_front();}
        double st2=std::max(air,t);bool ack=U(g)>=per(s,0);std::vector<Pk>back;for(auto&p:a){st2+=per1;bool ok=U(g)>=per(s,m);Fr&f=F[p.frame];p.tries++;if(ok){c++;if(p.tries<900){f.got++;if(f.got==f.need)f.tdone=st2+3;}}
          if(!ok||!ack){if(ok)p.tries+=900;if((p.tries%900)>o.retries||(o.life>0&&t-p.t>o.life)){if(p.tries<900)f.lost++;}else back.push_back(p);}}
        if(!c||!ack){st2+=cw*U(g)*.009;cw=std::min(1023,cw*2+1);}else cw=15;air=st2;for(int i=back.size()-1;i>=0;i--)q.push_front(back[i]);}
    }
    while(!open.empty()){Fr&f=F[open.front()];if(f.got>=f.need){if(f.tdone>t)break;if(f.idr)chain=true;if(chain){capshown=std::max(capshown,f.cap); if(t>WU)R.lat.push_back(f.tdone-f.cap);shown.push_back({t,f.by});double gap=t-last_show;if(t>WU){R.maxgap=std::max(R.maxgap,gap);if(gap>250)R.freezes++;}last_show=t;}open.pop_front();continue;}
      bool later=false;for(size_t i=1;i<open.size()&&i<3;i++)later|=F[open[i]].got>=F[open[i]].need&&F[open[i]].tdone<=t;
      if(f.lost||(o.wfb&&(later||t-f.cap>400))){lose(t);open.pop_front();continue;}break;}
    if(t>WU){OLD_N++; OLD_250+=t-capshown>250; OLD_1000+=t-capshown>1000;}
    if((int)t%1000==999){double by=0;int c=0;while(shi<shown.size()){by+=shown[shi].second;c++;shi++;}if(t<WU)continue;R.n1++;if(c<15)R.slow++;int bin=(int)(s0/6)*6;R.mb[bin].push_back(by*8/1e6);R.fp[bin].push_back(c);}
  }
  R.maxgap=std::max(R.maxgap,T-last_show);R.secs+=(T-WU)/1000;
}
static double pct(std::vector<double>v,double p){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[(size_t)(p*(v.size()-1))];}
int main(int c,char**v){Opt o;std::string df;std::vector<std::string>fs;for(int i=1;i<c;i++){std::string a=v[i];auto n=[&]{return atof(v[++i]);};if(a=="-d")df=v[++i];else if(a=="-wfb")o.wfb=true;else if(a=="-tau")o.tau=n();else if(a=="-seed0")SEED0=n();else if(a=="-far")FAR=n();else if(a=="-slope")SLOPE=n();else if(a=="-nowk")NOWK=n();else if(a=="-D")o.D=n();else if(a=="-sig")o.sig=n();else if(a=="-brate")o.brate=n();else if(a=="-blen")o.blen=n();else if(a=="-bdep")o.bdep=n();else if(a=="-seeds")o.seeds=n();else if(a=="-ret")o.retries=n();else if(a=="-mink")o.mink=n();else if(a=="-sm")o.smult=n();else if(a=="-life")o.life=n();else fs.push_back(a);}
  auto dc=load_config(df);Res R;for(auto&f:fs)for(int s=1;s<=o.seeds;s++)run(f,dc,o,(s+(int)SEED0)*7919,R);
  size_t a=0,b=0;for(double x:R.lat){a+=x>60;b+=x>100;}printf("OLD %.2f OLDER %.2f ",100*OLD_250/OLD_N,100*OLD_1000/OLD_N); printf(">60ms %.2f%% >100ms %.2f%% | lat p50 %.0f p95 %.0f p99 %.0f max %.0f | <15fps %.1f%% freezes/min %.2f gap %.0f |",100.0*a/R.lat.size(),100.0*b/R.lat.size(),pct(R.lat,.5),pct(R.lat,.95),pct(R.lat,.99),pct(R.lat,1),100.0*R.slow/R.n1,R.freezes*60/R.secs,R.maxgap);
  for(auto&[b,m]:R.mb)if(b<=36)printf(" %d%%:%.1f/%.0f",b,pct(m,.5),pct(R.fp[b],.5));puts("");}
