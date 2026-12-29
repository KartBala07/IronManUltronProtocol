import {Vector3, MathUtils} from 'three'
const TAU=2*Math.PI
const ease=u=>u*u*(3-2*u)
const sat=x=>MathUtils.clamp(x,0,1)

// Maneuvers produce a velocity, never a teleport. The same capsule sweep
// checks the entire arc and can interrupt it part-way through a turn.
export function flightMoves(sound){
 const axis=new Vector3(),right=new Vector3(),wall=new Vector3(),kick=new Vector3()
 let ceiling=false,mode='',age=0,span=0,side=0,radius=0,travel=0,normalSpeed=0
 // Contact point on the wall and the standoff the kick is authored for.
 const touch=new Vector3(),anchor=new Vector3(),surface={point:touch,normal:wall,weight:0,kick:0}
 const coil=.1,standoff=.47
 let planted=false,held=0
 let grace=0,buffer=0,delay=0,wallSide=0,angle=0
 function cancel(){planted=false;mode='';age=angle=span=side=0}
 function reset(){cancel();held=0;grace=buffer=delay=wallSide=0}
 function arm(){buffer=.19}
 function begin(key,sign,v,yaw,alt){
   ceiling=false
   if(mode||delay>0)return false
   if(alt>523){ceiling=true;return false}
   const speed=Math.hypot(v.x,v.z)
   axis.set(-Math.sin(yaw),0,-Math.cos(yaw))
   right.set(Math.cos(yaw),0,-Math.sin(yaw))
   if(key==='KeyU'){
     radius=Math.min(31,Math.max(11,speed*.371))
     if(alt+radius*2>559){ceiling=true;return false}
     span=2.44
     mode='Vertical loop'
     sound.trick('loop')
   }else if(key==='KeyV'&&sign){
     side=sign
     travel=MathUtils.clamp(speed,13,64)
     span=.984
     mode='Corkscrew'
     sound.trick('roll',side)
   }else return false
   grace=buffer=age=angle=0
   return true
 }
 function contact(n,v,lateral,incoming,point){
   if(mode)cancel()
   if(Math.abs(n.y)>.39||delay>0)return
   if(incoming>2||grace<=0){
     wall.set(n.x,0,n.z).normalize()
     wallSide=wall.dot(lateral)>.09?1:-1
     if(Math.abs(wall.dot(lateral))<.09)wallSide=v.dot(lateral)>0?1:-1
     normalSpeed=incoming
   }
   if(point)touch.copy(point)
   planted=!!point
   grace=.32
 }
 function rebound(v,sign,p){
   if(grace<=0||buffer<=0||delay>0)return false
   const warp=planted&&!!p
   cancel()
   grace=buffer=0
   delay=.56
   mode='Wall kick'
   // Motion warping. Bend the first frames so the pilot arrives at arm's
   // length from the wall, whatever the angle or drift since contact.
   const off=warp?standoff-anchor.copy(p).sub(touch).dot(wall):0
   planted=warp&&Math.abs(off)<1.7
   span=.525+(planted?coil:0)
   side=sign||wallSide
   right.set(wall.z,0,-wall.x)
   const tangent=MathUtils.clamp(v.dot(right)*.62+side*9,-34,34)
   kick.copy(wall).multiplyScalar(MathUtils.clamp(15+normalSpeed*.29,19,45)).addScaledVector(right,tangent)
   kick.y=11.4
   if(planted){
     anchor.copy(p).addScaledVector(wall,off)
     v.multiplyScalar(0)
   }else v.copy(kick)
   sound.trick('wall',side)
   return true
 }
 function update(dt,air){
   if(!air){reset();return}
   held=MathUtils.damp(held,mode==='Wall kick'&&planted?1:grace>.12&&!mode?.8:0,mode==='Wall kick'?40:24,dt)
   grace=Math.max(0,grace-dt);buffer=Math.max(0,buffer-dt);delay=Math.max(0,delay-dt)
   if(mode&&age>=span-1e-8)cancel()
 }
 function move(dt,v,dest,p){
   if(!mode||dt<1e-7)return false
   const a=age/span
   age=Math.min(span,age+dt)
   const b=age/span,extra=Math.max(0,dt-(b-a)*span)
   if(mode==='Vertical loop'){
     // Use finite differences of the circle. Integrating a sampled
     // tangent instead would miss the start height on short frames.
     const r=radius/dt
     angle=TAU*b
     v.copy(axis).multiplyScalar(r*(Math.sin(angle)-Math.sin(TAU*a))+TAU*r*extra/span)
     v.y=r*(Math.cos(TAU*a)-Math.cos(angle))
   }else if(mode==='Corkscrew'){
     const prev=TAU*ease(a)
     angle=TAU*ease(b)
     const dx=side*(11.2*(ease(b)-ease(a))+1.16*(Math.sin(angle)-Math.sin(prev)))
     v.copy(axis).multiplyScalar(travel).addScaledVector(right,dx/dt)
     v.y=2.21*(Math.cos(prev)-Math.cos(angle))/dt
   }else if(planted&&a*span<coil-1e-6&&p){
     const gap=anchor.clone().sub(p),len=gap.length()
     v.copy(gap).multiplyScalar(len>1e-5?Math.min(24,len/Math.max(dt,coil-a*span))/len:0)
   }else{
     v.copy(kick).multiplyScalar(1-.42*ease(b)).lerp(dest,MathUtils.smoothstep(b,.52,1))
   }
   return true
 }
 return {reset,cancel,begin,arm,update,contact,rebound,move,
   get ceiling(){return ceiling},get name(){return mode},get near(){return grace>0},get side(){return side},
   // What the hands and torso should respect. `kick` tilts the body off the
   // wall while the boots drive away from it.
   get surface(){
     const u=mode==='Wall kick'&&planted?age:-1
     surface.weight=u<0?held*Number(!mode):MathUtils.smoothstep(u,0,.05)*(1-MathUtils.smoothstep(u,coil+.05,.3))
     surface.kick=u<0?0:MathUtils.smoothstep(u,0,coil)*(1-MathUtils.smoothstep(u,.2,.5))
     return surface
   },
   get phase(){return span?age/span:0},
   get loop(){return mode==='Vertical loop'?angle:0},
   get cork(){return mode==='Corkscrew'?-angle*side:0},
   get kick(){return mode==='Wall kick'?side*Math.sin(Math.PI*age/span):0}}
}
