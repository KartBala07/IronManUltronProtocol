// Limp bodies outside street patrols: the pilot, deck fighters and machines.
import {strict as assert} from 'node:assert'
import {Scene,Group,Box3,Vector3 as V} from 'three'
import {createHero} from '../src/hero.js'
import {createCrime} from '../src/crime37.js'
import {deckActor,pose} from '../src/deck33-actors.js'

const at=o=>o.getWorldPosition(new V()),noop=()=>{}
for(const hz of [30,120]){
  const dt=1/hz
  for(const dir of [new V(0,0,1),new V(0,0,-1),new V(1,0,0)]){
    const h=createHero(new Scene()),world={velocity:new V(),floor:0}
    const run=(n,state)=>{for(let i=0;i<n;i++)h.update(dt,{suit:0,time:i*dt,grounded:true,hitDir:dir,hitSerial:0,hitPower:1,ragdoll:world,action:'idle',phase:0,...state})}
    run(hz,{});const height=at(h.head).y,feet=h.feet.map(at)
    // A survivor keeps both boots planted and recovers completely.
    run(1,{action:'hurt',hitSerial:1});assert(h.ragdoll.active&&!h.ragdoll.fatal)
    run(hz*.1|0,{hitSerial:1});assert(h.feet.every((f,i)=>at(f).distanceTo(feet[i])<.06),'boots left the ground')
    run(hz*2,{hitSerial:1});assert(!h.ragdoll.active&&Math.abs(at(h.head).y-height)<.02,'did not recover')
    // A knockout falls along the blow, settles, and a retry stands him up.
    for(let i=0;i<hz*3;i++){run(1,{action:'ko',phase:Math.min(1,i*dt/1.04),hitSerial:1});assert(h.ragdoll.error()<.08)}
    const head=at(h.head),hips=at(h.pivot)
    assert(h.ragdoll.resting&&head.y<.45&&hips.y<.45,'still upright '+head.y)
    assert(head.sub(hips).dot(dir)>.2,'fell against the blow')
    run(hz*2,{hitSerial:1});assert(!h.ragdoll.active&&Math.abs(at(h.head).y-height)<.03,'retry left him down')
  }
  // The deck carries whoever is lying on it.
  const deck=new Group(),r=deckActor('robot',3,deck);deck.add(r.root)
  Object.assign(r,{collapse:0,stun:0,charge:0,strike:0,brace:0,speed:0,gait:0,crouch:0,flash:0})
  pose(r,dt,0,true,false);deck.updateMatrixWorld(true)
  r.ragdoll.start({velocity:new V(),push:new V(0,.25,-1),power:4.2,fatal:true,point:new V(0,1.8,0)})
  for(let i=0;i<hz*3;i++){deck.position.x+=6*dt;r.collapse+=dt;r.ragdoll.release();pose(r,dt,1,true,false);r.ragdoll.update(dt,0)}
  assert(r.ragdoll.resting&&at(r.head).y<.6&&Math.abs(at(r.hips).x-deck.position.x)<1.2,'left behind by the deck')

  const quiet=new Proxy({},{get:()=>noop}),scene=new Scene(),pos=new V()
  const crime=createCrime({scene,land:{ground:()=>0},trace:null,fx:quiet,sound:quiet,notify:noop,alarm:noop,hurt:noop,dead:()=>false})
  for(let i=0;i<4;i++)crime.report('homicide',9)
  for(let i=0;i<hz*14;i++)crime.update(dt,pos,new V())
  assert(new Set(crime.units.map(u=>u.kind)).size===3)
  const n=crime.units.length;assert.equal(crime.strike(pos,500,1e5,new V(1,0,0)).killed,n)
  const wrecks=[...crime.wrecks];assert(wrecks.length===n)
  assert(wrecks.every(w=>w.bodies[0].node.visible&&w.joints.length))
  for(let i=0;i<hz*6;i++){crime.update(dt,pos,new V());for(const w of wrecks)for(const b of w.bodies)assert(b.p.toArray().every(Number.isFinite)&&b.p.y>-.3&&b.v.length()<60)}
  for(const w of wrecks){
    assert(w.rest,'wreck never settled')
    assert(new Box3().setFromObject(w.bodies[0].node).min.y>-.12,'hull under the street')
  }
  for(let i=0;i<hz*3;i++)crime.update(dt,pos,new V())
  assert(!crime.wrecks.some(w=>wrecks.includes(w)),'wrecks were not cleared')
  crime.reset();assert.equal(crime.wrecks.length,0)
}
console.log('Ragdolls OK')
