// Physical animation layer: closed-form followers, inertialization, stride
// and trajectory warping, contact IK, standing feet and the active ragdoll.
import {strict as assert} from 'node:assert'
import {PerspectiveCamera,Quaternion,Scene,Vector3 as V} from 'three'
import {kineticChain,makeInertia,makeSpring,strideWarp,warpSpeed} from '../src/body41.js'
import {createHero} from '../src/hero.js'
import {flightMoves} from '../src/stunts.js'
import {makeIncidents} from '../src/incidents.js'

const near=(a,b,e,m)=>assert(Math.abs(a-b)<=e,`${m}: ${a} vs ${b}`)

// The same impulse lands on the same curve at any refresh rate.
{
  const end=hz=>{const s=makeSpring(3,.4);s.kick(4);for(let i=0;i<hz/2;i++)s.to(.3,1/hz);return s.x}
  near(end(30),end(240),1e-9,'spring depends on frame rate')
  const s=makeSpring(3,.4);let peak=0
  for(let i=0;i<120;i++)peak=Math.max(peak,s.to(1,1/60))
  assert(peak>1.15&&Math.abs(s.x-1)<.001,'overlap should overshoot, then settle')
}
// Inertialization: no pop on the switch, velocity carried, exact finish.
{
  const joint={quaternion:new Quaternion()},X=new V(1,0,0),inertia=makeInertia([joint])
  const set=a=>joint.quaternion.setFromAxisAngle(X,a),read=()=>2*Math.atan2(joint.quaternion.x,joint.quaternion.w)
  let last=0,step=0
  for(let i=0;i<10;i++){set(i*.02);inertia.apply(1/60);last=read()}
  for(let i=0;i<20;i++){
    set(-.8);if(!i)inertia.begin(.15);inertia.apply(1/60)
    step=Math.max(step,Math.abs(read()-last));last=read()
  }
  assert(step<.25,'transition popped '+step);near(last,-.8,1e-6,'offset left behind')
  assert(!inertia.active)
}
{
  const peak=k=>{let at=0,best=-9;for(let p=0;p<=1;p+=.002){const v=kineticChain(p)[k];if(v>best+1e-6){best=v;at=p}}return at}
  assert(peak('hips')<peak('chest')&&peak('chest')<peak('shoulder')&&peak('shoulder')<=.48)
  for(const k of ['hips','chest','shoulder']){near(kineticChain(0)[k],0,1e-9,k);near(kineticChain(1)[k],0,1e-9,k)}
}
assert(strideWarp(12,9)>strideWarp(9,9)&&strideWarp(6,9)<1&&strideWarp(12,12,1)>1)
near(warpSpeed(2,.2,99),10,1e-9,'warp speed');assert.equal(warpSpeed(9,.01,15),15)

const h=createHero(new Scene()),dt=1/60,p=new V(),q=new V()
let time=0
const reset=()=>{h.root.position.set(0,0,0);h.root.rotation.y=0;h.update(dt,{time,suit:0,showcase:true})}
const step=(s={},d=dt)=>h.update(d,{suit:0,time:time+=d,grounded:true,...s})
const sole=i=>h.feet[i].getWorldPosition(new V())

// Turn on the spot. Boots hold their print, then step across one at a time.
{
  reset();for(let i=0;i<30;i++)step()
  const from=[sole(0),sole(1)]
  for(let i=0;i<12;i++){h.root.rotation.y+=.02;step()}
  assert(sole(0).distanceTo(from[0])<.004&&sole(1).distanceTo(from[1])<.004,'standing boots swivelled')
  let both=0,lifted=0
  for(let i=0;i<90;i++){
    h.root.rotation.y+=.03;step()
    const up=[0,1].filter(k=>sole(k).y>.02).length
    both+=+(up===2);lifted+=+(up===1)
  }
  assert(!both&&lifted>20,'turn should step boot by boot '+[both,lifted])
  for(let i=0;i<40;i++)step()
  assert([0,1].every(k=>sole(k).y<.015))
}
// Lean goes into the turn and out of a braking run. Constant speed is neutral.
const travel=(speed,bend,frames,extra)=>{for(let i=0;i<frames;i++){
  h.root.rotation.y+=bend*dt
  h.root.position.x-=Math.sin(h.root.rotation.y)*speed*dt;h.root.position.z-=Math.cos(h.root.rotation.y)*speed*dt
  step({speed,run:1,sprint:+(speed>8),...extra})
}}
{
  const lean=bend=>{reset();travel(12,0,90);let sum=0;for(let i=0;i<40;i++){travel(12,bend,1);sum+=h.spine.rotation.z/40}return sum}
  const [left,none,right]=[lean(1.6),lean(0),lean(-1.6)]
  assert(left>none+.1&&right<none-.1,'no lean into the bend '+[left,none,right])
}
// The ribs oppose the pelvis more at a sprint, and the visor stays level.
{
  const twist=speed=>{
    reset();travel(speed,0,90);let ribs=0,visor=0
    for(let i=0;i<60;i++){
      travel(speed,0,1);ribs=Math.max(ribs,Math.abs(h.spine.rotation.y-h.hip.rotation.y))
      p.set(0,0,-1).transformDirection(h.head.matrixWorld);visor=Math.max(visor,Math.abs(p.x))
    }
    return {ribs,visor}
  }
  const run=twist(6.9),sprint=twist(12.6)
  assert(sprint.ribs>run.ribs+.05&&sprint.visor<.1,JSON.stringify({run,sprint}))
}
// Jump: sink, stretch, tuck, reach, absorb.
{
  reset();for(let i=0;i<30;i++)step()
  const stand=h.pivot.position.y,knee=()=>-(h.limbs[0].knee.rotation.x+h.limbs[1].knee.rotation.x)/2
  for(let i=0;i<8;i++)step({jumpLoad:1,land:.33})
  const crouch=h.pivot.position.y,back=h.limbs[0].arm.rotation.x
  assert(crouch<stand-.09&&back<-.5,'no wind-up '+[stand,crouch,back])
  let y=.03,vy=12.2,top=0
  while(y>0){
    vy-=34*dt*(.4+.6*Math.min(1,Math.abs(vy)/5.5));y+=vy*dt;h.root.position.y=Math.max(0,y)
    step({grounded:false,jump:1,vy});if(Math.abs(vy)<1)top=Math.max(top,knee())
  }
  assert(top>1.1,'no tuck at the apex '+top);assert(knee()<top-.4,'boots did not reach for the ground')
  let low=9,rate=0,prior=h.pivot.position.y,high=0
  for(let i=0;i<70;i++){
    step({land:.6*Math.exp(-i*.1)});const at=h.pivot.position.y
    if(i<8)rate=Math.max(rate,prior-at);prior=at;low=Math.min(low,at);if(i>12)high=Math.max(high,at)
  }
  assert(low<stand-.1&&rate<.09,'landing should absorb over several frames '+[low,rate])
  near(prior,stand,.012,'did not recover')
}
// Hands: the near palm lies on the wall, and a fist meets its target.
{
  reset();for(let i=0;i<30;i++)step({fly:1,grounded:false})
  const surface={point:new V(.6,1.4,0),normal:new V(-1,0,0),weight:1,kick:0}
  for(let i=0;i<20;i++)step({fly:1,grounded:false,surface})
  h.palms[1].getWorldPosition(p);q.set(0,0,-1).transformDirection(h.palms[1].matrixWorld)
  near(p.x,.6,.07,'palm off the wall');assert(q.x>.97,'palm not flat '+q.x)
  assert(h.palms[0].getWorldPosition(p).x<.2,'far hand crossed the body')
  reset();for(let i=0;i<30;i++)step()
  const strikePoint=new V(.16,1.62,-.68),miss=[]
  for(let i=0;i<=12;i++)step({action:'punch',phase:.48*i/12,strikePoint})
  miss.push(h.palms[1].getWorldPosition(p).distanceTo(strikePoint))
  assert(miss[0]<.17,'fist missed '+miss)
}
// Wall kick: approach a fixed standoff, then leave along the normal.
{
  const sound={trick(){}},normal=new V(0,0,1),gaps=[]
  for(const hz of [30,60,144])for(const start of [.39,.9,1.5]){
    const m=flightMoves(sound),pos=new V(0,5,start),v=new V(0,0,-20),d=1/hz
    m.contact(normal,v,new V(1,0,0),20,new V(0,5,0));m.arm();assert(m.rebound(v,1,pos))
    let t=0,closest=9
    while(m.name){m.update(d,true);if(!m.name)break;m.move(d,v,new V(),pos);pos.addScaledVector(v,d);t+=d
      if(t<=.1+d)closest=Math.min(closest,Math.abs(pos.z-.47))}
    gaps.push(closest);assert(pos.z>3&&pos.z<16,'kick range '+pos.z)
  }
  assert(Math.max(...gaps)<.12,'warp missed the wall '+gaps)
}
// Ragdoll: links hold, nobody sinks, knockouts end flat along the hit.
{
  const random=Math.random;Math.random=()=>.468
  const pos=new V(0,.024,0)
  for(const hz of [30,120])for(const [type,amount] of [['kick',500],['punch',500],['kick',20]]){
    const w=makeIncidents({scene:new Scene(),camera:new PerspectiveCamera(),trace:()=>null,land:{ground:()=>0},sound:{},fx:{flash(){},hit(){}},hurt:()=>0})
    w.start(pos,0)
    const at=new V(...w.stats().enemies[0].pos);at.y+=1.13
    const e=w.ray(at.clone().add(new V(0,0,1.3)),new V(0,0,-1),2).enemy,dir=new V(1,0,0)
    w.damage(e,amount,dir,type,at);assert(!e.ragdoll.active||type==='kick'||!e.hp)
    let stretch=0
    for(let i=0;i<hz*2.45;i++){w.update(1/hz,pos,0,false);if(e.ragdoll.active)stretch=Math.max(stretch,e.ragdoll.error())}
    assert(stretch<.08,'joint pulled apart '+stretch)
    if(e.hp)assert(!e.ragdoll.active&&e.state!=='stun','survivor stayed limp')
    else{
      const head=e.rig.head.getWorldPosition(p),hip=e.rig.hips.getWorldPosition(q)
      assert(e.ragdoll.resting&&head.y<.4&&hip.y<.4&&head.x-hip.x>.45,'bad rest '+[hz,type,head.toArray(),hip.toArray()])
    }
    w.clear()
  }
  Math.random=random
}
console.log('Body layer OK')
