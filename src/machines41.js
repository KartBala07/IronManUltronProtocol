// Limp machines. A destroyed vehicle or drone has no skeleton, so its hull
// tumbles as a rigid body while wheels, fins and lamps hang from it on ball
// joints. A joint that takes too hard a knock lets go.
import {Box3,Matrix4,Quaternion,Vector3} from 'three'

const {abs,ceil,exp,max,min,hypot}=Math
const GRAVITY=24.65,LIMIT=8,LIFE=8,STEP=1/120
const V=Vector3
const corners=[];for(const x of [-1,1])for(const y of [-1,1])for(const z of [-1,1])corners.push(new V(x,y,z))
const tips=[0,1,2].flatMap(i=>[-1,1].map(s=>new V().setComponent(i,s)))

export function makeMachines({scene,ground,trace,impact}){
  const wrecks=[]
  const a=new V(),b=new V(),c=new V(),n=new V(),t=new V(),r=new V(),s=new V()
  const box=new Box3(),m=new Matrix4(),q=new Quaternion()
  const down=new V(0,-1,0)

  function solid(node,half,offset,density){
    half.max(a.setScalar(.03))
    const mass=max(.02,8*half.x*half.y*half.z*density),x=half.x**2,y=half.y**2,z=half.z**2
    const body={node,half,offset,invMass:1/mass,
      // Solid box, slightly heavier to spin so thin plates stay stable.
      invInertia:new V(3/(mass*(y+z+.02)),3/(mass*(x+z+.02)),3/(mass*(x+y+.02))),
      q:node.getWorldQuaternion(new Quaternion()),p:new V(),v:new V(),w:new V(),floor:-1e4,knock:0}
    body.p.copy(offset).applyQuaternion(body.q).add(node.getWorldPosition(a))
    return body
  }
  const spun=(body,v)=>v.applyQuaternion(q.copy(body.q).invert()).multiply(body.invInertia).applyQuaternion(body.q)
  const speedAt=(body,arm,out)=>out.crossVectors(body.w,arm).add(body.v)
  function push(body,arm,dir,j){
    body.v.addScaledVector(dir,j*body.invMass)
    body.w.add(spun(body,c.crossVectors(arm,dir).multiplyScalar(j)))
  }
  // How readily a point on a body gives way along a direction.
  function give(body,arm,dir){
    spun(body,c.crossVectors(arm,dir))
    return body.invMass+c.cross(arm).dot(dir)
  }

  function launch(group,{loose=()=>false,velocity,push:dir,power=5,point,grip=1,diamond=false}={}){
    group.updateWorldMatrix(true,true)
    const parts=group.children.filter(o=>o.isMesh&&loose(o)).slice(0,10)
    // Measure the hull in its own frame once the loose parts are off.
    for(const part of parts)scene.attach(part)
    m.copy(group.matrixWorld).invert();box.makeEmpty()
    const local=new Box3(),place=new Matrix4()
    group.traverse(o=>{
      if(!o.geometry)return
      o.geometry.boundingBox??o.geometry.computeBoundingBox()
      box.union(local.copy(o.geometry.boundingBox).applyMatrix4(place.multiplyMatrices(m,o.matrixWorld)))
    })
    if(box.isEmpty())box.set(new V(-.4,-.3,-.4),new V(.4,.3,.4))
    const hull=solid(group,box.getSize(new V()).multiplyScalar(.5),box.getCenter(new V()),1)
    const wreck={age:0,still:0,bodies:[hull],joints:[],scales:[],rest:false,struck:0}
    if(diamond)hull.shape=tips
    hull.v.copy(velocity??a.setScalar(0)).clampLength(0,45)
    for(const part of parts){
      part.geometry.boundingBox??part.geometry.computeBoundingBox()
      const half=part.geometry.boundingBox.getSize(new V()).multiplyScalar(.5).multiply(part.scale)
      half.set(abs(half.x),abs(half.y),abs(half.z))
      const body=solid(part,half,new V(),1);body.v.copy(hull.v)
      // Hang each part from the nearest point of the hull.
      a.copy(body.p).sub(hull.p).applyQuaternion(q.copy(hull.q).invert()).clamp(b.copy(hull.half).negate(),hull.half)
      const on=a.clone(),world=a.applyQuaternion(hull.q).add(hull.p)
      const at=world.clone().sub(body.p).applyQuaternion(q.copy(body.q).invert())
      wreck.bodies.push(body);wreck.joints.push({body,on,at,hold:grip*(5+Math.random()*15)})
    }
    wreck.scales=wreck.bodies.map(o=>o.node.scale.clone())
    if(dir){
      const arm=point?r.copy(point).sub(hull.p).clampLength(0,hull.half.length()*.7):r.set(0,hull.half.y*.6,0)
      hull.v.addScaledVector(dir,power)
      // The blow lands off centre, which is what sets the hull spinning.
      hull.w.add(b.crossVectors(arm,dir).multiplyScalar(power*2/(.3+hull.half.length())))
      hull.w.x+=(Math.random()-.5)*4;hull.w.z+=(Math.random()-.5)*4
      hull.w.clampLength(0,9)
    }
    wrecks.push(wreck)
    while(wrecks.length>LIMIT)drop(0)
    return wreck
  }
  function drop(i){
    for(const {node} of wrecks[i].bodies)node.removeFromParent()
    wrecks.splice(i,1)
  }
  function contacts(body,first){
    let hard=0
    for(const k of body.shape??corners){
      r.copy(k).multiply(body.half).applyQuaternion(body.q)
      const depth=body.floor-(body.p.y+r.y)
      if(depth<0)continue
      const vn=speedAt(body,r,s).y
      if(first&&vn<0)hard=max(hard,-vn)
      const bounce=first&&vn<-2?-.24*vn:0,want=max(bounce,min(2.5,max(0,depth-.01)*12))
      const jn=(want-vn)/give(body,r,n.set(0,1,0))/2
      if(jn<=0)continue
      push(body,r,n,jn)
      speedAt(body,r,s).y=0
      const slide=s.length()
      if(slide>1e-3){
        t.copy(s).divideScalar(-slide)
        push(body,r,t,min(.62*jn,slide/give(body,r,t)/2))
      }
    }
    return hard
  }
  function step(wreck,h){
    const hull=wreck.bodies[0]
    for(const body of wreck.bodies){
      body.v.y-=GRAVITY*h
      body.v.multiplyScalar(exp(-.08*h));body.w.multiplyScalar(exp(-(body===hull?.35:1.6)*h)).clampLength(0,22)
    }
    for(let pass=0;pass<5;pass++){
      for(const joint of wreck.joints){
        if(joint.broken)continue
        const body=joint.body
        a.copy(joint.on).applyQuaternion(hull.q);b.copy(joint.at).applyQuaternion(body.q)
        const armA=joint.a??=new V(),armB=joint.b??=new V();armA.copy(a);armB.copy(b)
        n.copy(armA).add(hull.p).sub(armB).sub(body.p).multiplyScalar(.22/h)
        n.add(speedAt(hull,armA,s)).sub(speedAt(body,armB,t))
        const size=n.length()
        if(size<1e-4)continue
        n.divideScalar(size)
        const j=size/(give(hull,armA,n)+give(body,armB,n))
        push(body,armB,n,j);push(hull,armA,n,-j)
      }
      for(const body of wreck.bodies){
        const hard=contacts(body,!pass)
        if(hard>body.knock)body.knock=hard
      }
    }
    for(const body of wreck.bodies){
      body.p.addScaledVector(body.v,h)
      const w=body.w,e=body.q
      q.set(w.x*h/2,w.y*h/2,w.z*h/2,0).multiply(e)
      e.set(e.x+q.x,e.y+q.y,e.z+q.z,e.w+q.w).normalize()
    }
  }
  // Walls stop the hull. The street, or a roof below it, holds everything up.
  function surroundings(wreck,dt){
    const hull=wreck.bodies[0],reach=min(hull.half.x,hull.half.y,hull.half.z)
    for(const body of wreck.bodies)body.floor=ground(body.p.x,body.p.z)
    if(!trace)return
    const speed=hull.v.length()
    if(speed>1){
      const hit=trace(hull.p,a.copy(hull.v).divideScalar(speed).clone(),speed*dt+reach,min(.5,reach))
      if(hit?.normal&&abs(hit.normal.y)<.6){
        const into=hull.v.dot(hit.normal)
        if(into<0){
          hull.v.addScaledVector(hit.normal,-1.3*into)
          hull.w.add(a.crossVectors(hit.normal,hull.v).multiplyScalar(.12)).clampLength(0,12)
          hull.knock=max(hull.knock,-into)
        }
      }
    }
    const under=trace(hull.p,down,hull.half.length()+max(0,-hull.v.y)*dt+.5,.05)
    if(under?.point&&under.normal?.y>.5)for(const body of wreck.bodies)
      if(body.p.y>under.point.y-.3&&hypot(body.p.x-hull.p.x,body.p.z-hull.p.z)<hull.half.length()+1)
        body.floor=max(body.floor,under.point.y)
  }
  function update(dt){
    if(!(dt>0))return
    for(let i=wrecks.length-1;i>=0;i--){
      const wreck=wrecks[i],hull=wreck.bodies[0]
      wreck.age+=dt
      if(wreck.age>LIFE){drop(i);continue}
      if(!wreck.rest){
        const span=min(dt,.1),count=max(1,ceil(span/STEP-.01))
        surroundings(wreck,span)
        for(let k=0;k<count;k++)step(wreck,span/count)
        for(const joint of wreck.joints)
          if(!joint.broken&&max(hull.knock,joint.body.knock)>joint.hold)joint.broken=true
        wreck.struck-=dt
        if(hull.knock>4&&wreck.struck<=0){wreck.struck=.25;impact?.(hull.p,hull.knock)}
        let motion=0
        for(const body of wreck.bodies){
          body.knock=0;motion=max(motion,body.v.length(),body.w.length()*.4)
          body.node.quaternion.copy(body.q)
          body.node.position.copy(body.p).sub(a.copy(body.offset).applyQuaternion(body.q))
        }
        wreck.still=motion<.35?wreck.still+dt:0
        wreck.rest=wreck.still>.4||wreck.age>5.5
      }
      const left=LIFE-wreck.age
      if(left<.5)for(const [k,body] of wreck.bodies.entries())body.node.scale.copy(wreck.scales[k]).multiplyScalar(max(.01,left*2))
    }
  }
  return {launch,update,clear(){while(wrecks.length)drop(0)},get wrecks(){return wrecks}}
}
