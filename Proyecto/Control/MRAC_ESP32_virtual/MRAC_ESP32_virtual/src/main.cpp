// Numerical experiment only. No sensors, GPIO, PWM or actuator interfaces.
#include <cmath>
#include <cstdio>
#ifdef ARDUINO
#include <Arduino.h>
#endif

// ===== VIRTUAL TEST CONFIGURATION =====
constexpr double REF_INICIAL_DEG = 50.0;
constexpr double REF_PRUEBA_1_DEG = 55.0;
constexpr double REF_PRUEBA_2_DEG = 45.0;
constexpr double CAMBIO_1_S = 5.0;
constexpr double CAMBIO_2_S = 10.0;
constexpr double FIN_S = 20.0;
constexpr double ANGULO_INICIAL_VIRTUAL_DEG = -1.2278;
// ======================================
namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double d2r = pi/180.0;
constexpr double Ts = 0.005;
constexpr double theta0 = 50*d2r;
struct V { double a,b; };
V operator+(V a,V b){return {a.a+b.a,a.b+b.b};}
V operator*(double s,V a){return {s*a.a,s*a.b};}
void runNumericalExperiment(){
  // Local virtual states only. No external measurement or control API.
  V x{ANGULO_INICIAL_VIRTUAL_DEG*d2r-theta0,0}, xm=x;
  double k1=7.6465731471961895,k2=7.718986505393148,kf=69.21205489831362;
  constexpr double r=.135, lc=.04067, I=3.2*382.232e-7,m=.03,g=9.81,B=6*.0041,Kuf=9.2568e-4;
  const double u0=m*g*lc*std::sin(theta0)/(r*Kuf);
  double maxTheta=-1e9,maxOmega=0,sumE2=0,lastTheta=0; unsigned sat=0;
  const unsigned n=static_cast<unsigned>(std::round(FIN_S/Ts));
  #ifdef ARDUINO
  Serial.println("t_s,ref_deg,theta_virtual_deg,theta_m_deg,omega_virtual_deg_s,omega_m_deg_s,e1_deg,e2_deg_s,k1,k2,kf,u_virtual,u_virtual_limited");
  #else
  std::puts("t_s,ref_deg,theta_virtual_deg,theta_m_deg,omega_virtual_deg_s,omega_m_deg_s,e1_deg,e2_deg_s,k1,k2,kf,u_virtual,u_virtual_limited");
  #endif
  for(unsigned j=0;j<n;++j){
    const double t=j*Ts;
    const double ref=t<CAMBIO_1_S?REF_INICIAL_DEG:(t<CAMBIO_2_S?REF_PRUEBA_1_DEG:REF_PRUEBA_2_DEG);
    const double rho=ref*d2r-theta0;
    const V e{xm.a-x.a,xm.b-x.b};
    const double sig=e.a*0.0072241750477514+e.b*0.0448472542309549;
    const double u=u0-k1*x.a-k2*x.b+kf*rho;
    const double us=std::fmin(95.0,std::fmax(0.0,u));
    const double th=(x.a+theta0)/d2r, thm=(xm.a+theta0)/d2r;
    maxTheta=std::fmax(maxTheta,th); maxOmega=std::fmax(maxOmega,std::fabs(x.b/d2r));
    sumE2+=e.a*e.a/(d2r*d2r); lastTheta=th; sat+=u!=us;
    if(!std::isfinite(u)||!std::isfinite(th)||!std::isfinite(kf)) break;
    #ifdef ARDUINO
    Serial.printf("%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.6f,%.6f\n",t,ref,th,thm,x.b/d2r,xm.b/d2r,e.a/d2r,e.b/d2r,k1,k2,kf,u,us);
    #else
    std::printf("%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.6f,%.6f\n",t,ref,th,thm,x.b/d2r,xm.b/d2r,e.a/d2r,e.b/d2r,k1,k2,kf,u,us);
    #endif
    // RK4 integrates a virtual mathematical plant, not physical hardware.
    const auto f=[&](V z)->V{return {z.b,(r*Kuf*us-B*r*r*z.b-m*g*lc*std::sin(z.a+theta0))/I};};
    const V a=f(x),b=f(x+(Ts/2)*a),c=f(x+(Ts/2)*b),d=f(x+Ts*c);
    const V xn=x+(Ts/6)*(a+2*b+2*c+d);
    k1-=Ts*1000*x.a*sig; k2-=Ts*300*x.b*sig; kf+=Ts*100000*rho*sig;
    xm={0.99913298959839214*xm.a+0.0048569114199032868*xm.b+0.00086701040160790316*rho,
        -0.34344686336117314*xm.a+0.94302682475152999*xm.b+0.34344686336117314*rho};
    x=xn;
    #ifdef ARDUINO
    if(j%20==0) delay(1); // yield; virtual time is independent of wall clock
    #endif
  }
  #ifdef ARDUINO
  Serial.printf("# max_deg=%.4f final_deg=%.4f rmse_deg=%.4f max_omega_deg_s=%.4f sat=%u\n",maxTheta,lastTheta,std::sqrt(sumE2/n),maxOmega,sat);
  #else
  std::printf("# max_deg=%.4f final_deg=%.4f rmse_deg=%.4f max_omega_deg_s=%.4f sat=%u\n",maxTheta,lastTheta,std::sqrt(sumE2/n),maxOmega,sat);
  #endif
}
}
#ifdef ARDUINO
void setup(){Serial.begin(460800); delay(1500); runNumericalExperiment();}
void loop(){delay(1000);}
#else
int main(){runNumericalExperiment();}
#endif
