// Building blocks for the physical layer of the pilot. Everything here is
// expressed in seconds and solved in closed form where possible, so a pose
// at 30 Hz and at 144 Hz follows the same curve.
import {MathUtils as M,Quaternion,Vector3} from 'three'

const {clamp,smoothstep}=M
const {abs,acos,cos,exp,hypot,max,min,sin,sqrt,PI}=Math

// Damped harmonic follower. The exact solution for a target held during the
// step replaces numerical integration. ratio<1 overshoots and settles.
export function makeSpring(hertz,ratio){
  const w=2*PI*hertz,k=ratio*w,wd=w*sqrt(max(1e-6,1-ratio*ratio))
  const s={x:0,v:0,
    set(x=0){s.x=x;s.v=0},
    kick(v){s.v+=v},
    to(target,dt){
      if(dt<=0)return s.x
      const a=s.x-target,b=(s.v+k*a)/wd
      const e=exp(-k*dt),c=cos(wd*dt),n=sin(wd*dt)
      s.x=target+e*(a*c+b*n)
      s.v=e*((b*wd-k*a)*c-(a*wd+k*b)*n)
      return s.x
    }}
  return s
}

// Speed needed to close a gap by a given moment. Trajectories are bent to
// arrive at the contact frame instead of blending the pose to the target.
export function warpSpeed(gap,remaining,limit){
  return clamp(gap/max(.045,remaining),0,limit)
}

// Ratio between ground speed right now and the speed the gait is authored
// for. Feet cover the true distance while cadence is still catching up.
export function strideWarp(velocity,authored,sprint=0){
  if(!(velocity>.5))return 1
  return clamp(velocity/max(.5,authored),.78,1.28)*(1+.095*sprint)
}

// Each link starts after its parent and peaks later. The fist arrives on
// `contact`, by which time the hips are already braking.
export function kineticChain(p,contact=.48){
  const link=(wind,peak,end)=>{
    const load=smoothstep(p,0,wind)*(1-smoothstep(p,wind,(wind+peak)/2))
    const fire=smoothstep(p,wind,peak)*(1-smoothstep(p,peak+.05,end))
    return fire-.45*load
  }
  return {hips:link(contact*.27,contact*.67,contact*1.55),
    chest:link(contact*.4,contact*.83,contact*1.7),
    shoulder:link(contact*.52,contact*.95,contact*1.78)}
}

// Inertialization. At a transition only the difference between the pose on
// screen and the new clip is kept, along with its rate of change. The new
// clip then owns the joint while that offset decays along a quintic.
export function makeInertia(joints){
  const track=joints.map(joint=>({joint,out:new Quaternion(),old:new Quaternion(),
    axis:new Vector3(),x:0,v:0,a:0,t:0,end:0}))
  const q=new Quaternion(),r=new Quaternion()
  let ready=0,lastDt=1/60
  function angleAbout(a,axis){
    const s=a.w<0?-1:1
    return 2*Math.atan2(s*(a.x*axis.x+a.y*axis.y+a.z*axis.z),abs(a.w))
  }
  function begin(duration,mask){
    if(ready<2)return
    for(const [i,k] of track.entries()){
      k.end=0
      if(mask&&!mask(i))continue
      q.copy(k.joint.quaternion).invert()
      r.multiplyQuaternions(k.out,q)
      if(r.w<0)r.set(-r.x,-r.y,-r.z,-r.w)
      const length=hypot(r.x,r.y,r.z),x=2*Math.atan2(length,r.w)
      if(x<.002||x>2.7)continue
      k.axis.set(r.x,r.y,r.z).divideScalar(length)
      const prior=angleAbout(r.multiplyQuaternions(k.old,q),k.axis)
      // Never let the offset grow. Shorten the blend if it is already
      // closing fast enough to overshoot the incoming clip.
      const v=clamp((x-prior)/lastDt,-40,0)
      const end=v<0?min(duration,-5*x/v):duration
      k.x=x;k.v=v;k.t=0;k.end=end
      k.a=max(0,(-8*v*end-20*x)/(end*end))
    }
  }
  function apply(dt){
    for(const k of track){
      if(k.end>0){
        k.t+=dt
        if(k.t>=k.end)k.end=0
        else k.joint.quaternion.premultiply(q.setFromAxisAngle(k.axis,offset(k)))
      }
      k.old.copy(k.out);k.out.copy(k.joint.quaternion)
    }
    if(dt>1e-5)lastDt=dt
    ready=min(2,ready+1)
  }
  return {begin,apply,reset(){ready=0;for(const k of track)k.end=0},
    get active(){return track.some(k=>k.end>0)}}
}
// x(t) with x,v,a given at t=0 and all three reaching zero at t=end.
function offset({x,v,a,t,end}){
  const e=end,e2=e*e
  const A=-(a*e2+6*v*e+12*x)/(2*e2*e2*e)
  const B=(3*a*e2+16*v*e+30*x)/(2*e2*e2)
  const C=-(3*a*e2+12*v*e+20*x)/(2*e2*e)
  return max(0,((((A*t+B)*t+C)*t+.5*a)*t+v)*t+x)
}

// Two rigid links from shoulder to wrist. The swing is measured from the
// animated arm, which keeps the elbow on the side the clip had it.
const UPPER=.325,FORE=.287
export function makeArmIK(){
  const goal=new Vector3(),link=new Vector3(),swing=new Quaternion(),turn=new Quaternion()
  const X=new Vector3(1,0,0),front=new Vector3(),frame=new Quaternion()
  // Target in the frame of the spine. Returns the distance left to cover.
  function reach(limb,target,weight){
    const {arm,elbow}=limb
    goal.copy(target).sub(arm.position)
    const want=goal.length(),length=clamp(want,.14,UPPER+FORE-.004)
    if(want<1e-4||weight<=0)return want
    const bend=acos(clamp((length*length-UPPER*UPPER-FORE*FORE)/(2*UPPER*FORE),-1,1))
    link.set(0,-UPPER-FORE*cos(bend),-FORE*sin(bend)).normalize().applyQuaternion(arm.quaternion)
    swing.setFromUnitVectors(link,goal.divideScalar(want)).multiply(arm.quaternion)
    arm.quaternion.slerp(swing,weight)
    elbow.quaternion.slerp(turn.setFromAxisAngle(X,bend),weight)
    return max(0,want-length)
  }
  // Lay the palm against a surface. `into` points at it in the spine frame.
  function press(limb,into,weight){
    frame.multiplyQuaternions(limb.arm.quaternion,limb.elbow.quaternion).invert()
    link.copy(into).applyQuaternion(frame)
    front.set(0,0,-1).applyQuaternion(limb.wrist.quaternion)
    swing.setFromUnitVectors(front,link).multiply(limb.wrist.quaternion)
    limb.wrist.quaternion.slerp(swing,weight)
  }
  return {reach,press}
}
